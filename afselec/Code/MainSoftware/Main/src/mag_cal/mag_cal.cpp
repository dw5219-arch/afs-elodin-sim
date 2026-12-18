/**
 * mag_cal.cpp - Magnetometer hard/soft-iron calibration (see mag_cal.h).
 */
#include "mag_cal.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"

#include "config.h"
#include "devices.h"
#include "servo.h"
#include "leds.h"
#include "mag_fit.h"

MagCal g_magCal;
static MagFitResult s_fit;                       // quality of the last calibration run (for the file)
static float s_pts[MAG_CAL_SAMPLES][3];          // samples collected while turning (18 kB, static)
static uint32_t s_tMs[MAG_CAL_SAMPLES];          // their times since the start, ms (for the samples file)

/** Every raw sample of the run (pass or fail) to cal/mag_cal_samples.csv, before the fit reorders them. */
static void saveSamples(int n)
{
    if (!(sd.isMounted() || sd.begin())) return;
    if (!sd.exists(CAL_DIR)) sd.mkdir(CAL_DIR);
    SDFile f("cal/mag_cal_samples.csv", SDFile::Mode::Write);
    if (!f) return;
    f.printf("t_ms,mag_x_G,mag_y_G,mag_z_G\n");   // sensor axes, bridge offset removed, no hard/soft iron
    for (int i = 0; i < n; i++)
        f.printf("%lu,%.5f,%.5f,%.5f\n", (unsigned long)s_tMs[i], (double)s_pts[i][0], (double)s_pts[i][1],
                 (double)s_pts[i][2]);
    f.close();
}

static bool sdReady()
{
    if (!(sd.isMounted() || sd.begin())) return false;
    if (!sd.exists(CAL_DIR)) sd.mkdir(CAL_DIR);
    return sd.isDirectory(CAL_DIR);
}

// ---------------- File ----------------

bool magCalLoad()
{
    if (!sdReady() || !sd.exists(MAG_CAL_FILE)) return false;
    SDFile f(MAG_CAL_FILE, SDFile::Mode::Read);
    if (!f) return false;

    static const char* const keys[7] = {"hard_iron_x_G", "hard_iron_y_G", "hard_iron_z_G",
                                        "soft_iron_scale_x", "soft_iron_scale_y", "soft_iron_scale_z",
                                        "field_strength_G"};
    float v[7];
    bool have[7] = {};
    char line[128];
    while (f.readLine(line, sizeof line) >= 0) {
        if (line[0] == '#' || line[0] == '\0') continue;
        char* eq = strchr(line, '=');
        if (!eq) continue;
        *eq = '\0';
        char* key = line;
        while (*key == ' ') key++;
        for (char* e = key + strlen(key); e > key && e[-1] == ' '; ) *--e = '\0';
        for (int i = 0; i < 7; i++)
            if (!strcmp(key, keys[i])) { v[i] = strtof(eq + 1, nullptr); have[i] = isfinite(v[i]); }
    }
    for (int i = 0; i < 6; i++) if (!have[i]) return false;
    for (int i = 3; i < 6; i++) if (!(v[i] > 0.2f && v[i] < 5.0f)) return false;   // nonsense scale

    for (int i = 0; i < 3; i++) { g_magCal.hard[i] = v[i]; g_magCal.soft[i] = v[3 + i]; }
    g_magCal.strength = have[6] ? v[6] : 0.0f;
    g_magCal.loaded = true;
    mag.setHardIron(v[0], v[1], v[2]);
    mag.setSoftIronScale(v[3], v[4], v[5]);
    return true;
}

static bool magCalSave()
{
    if (!sdReady()) return false;
    if (sd.exists(MAG_CAL_FILE)) {   // keep the previous one
        static constexpr const char* prev = "cal/mag_cal_prev.txt";
        if (sd.exists(prev)) sd.remove(prev);
        sd.rename(MAG_CAL_FILE, prev);
    }
    SDFile f(MAG_CAL_FILE, SDFile::Mode::Write);
    if (!f) return false;
    f.printf("# AFS magnetometer hard/soft-iron calibration (MMC5983MA sensor axes, gauss)\n");
    f.printf("# Written by the RUN_MAG_CAL boot routine: least-squares %s fit of %d samples from %lu s\n",
             s_fit.ellipsoid ? "ellipsoid" : "sphere", s_fit.n, (unsigned long)(MAG_CAL_MS / 1000));
    f.printf("# of turning the rocket.\n");
    f.printf("# Loaded at every boot when MAG_CAL_LOAD is on. Correction applied to each reading:\n");
    f.printf("#   corrected = (raw - bridge_offset - hard_iron) * soft_iron_scale\n");
    f.printf("hard_iron_x_G = %.5f\nhard_iron_y_G = %.5f\nhard_iron_z_G = %.5f\n",
             (double)g_magCal.hard[0], (double)g_magCal.hard[1], (double)g_magCal.hard[2]);
    f.printf("soft_iron_scale_x = %.5f\nsoft_iron_scale_y = %.5f\nsoft_iron_scale_z = %.5f\n",
             (double)g_magCal.soft[0], (double)g_magCal.soft[1], (double)g_magCal.soft[2]);
    f.printf("field_strength_G = %.5f\n", (double)g_magCal.strength);
    f.printf("hard_iron_magnitude_G = %.5f\n",
             (double)sqrtf(g_magCal.hard[0] * g_magCal.hard[0] + g_magCal.hard[1] * g_magCal.hard[1] +
                           g_magCal.hard[2] * g_magCal.hard[2]));
    f.printf("# Quality\n");
    f.printf("fit_method = %s\n", s_fit.ellipsoid ? "ellipsoid (hard + soft iron)" : "sphere (hard iron only)");
    f.printf("samples = %d\n", s_fit.n);
    f.printf("outliers_rejected = %d   # of %d (a passing magnet / steel / current)\n", s_fit.total - s_fit.n, s_fit.total);
    f.printf("coverage_pct = %.0f   # of 26 directions reached within 30 deg\n", (double)s_fit.coveragePct);
    f.printf("axis_coverage_cos = %.2f %.2f %.2f %.2f %.2f %.2f   # closest to +x -x +y -y +z -z (1 = exactly)\n",
             (double)s_fit.axisCos[0], (double)s_fit.axisCos[1], (double)s_fit.axisCos[2],
             (double)s_fit.axisCos[3], (double)s_fit.axisCos[4], (double)s_fit.axisCos[5]);
    f.printf("strength_spread_pct = %.2f   # 1-sigma of the corrected field strength (good: < 3)\n", (double)s_fit.spreadPct);
    f.printf("strength_max_dev_pct = %.2f\n", (double)s_fit.maxDevPct);
    return f.close();
}

// ---------------- Routine ----------------

static void tabs(float deg)
{
    for (int s : ROLL_TEST_SERVOS) servoWriteDeg(s, deg);
}

/** `cycles` x (left STEP, right STEP), then center. */
static void flap(int cycles)
{
    for (int i = 0; i < cycles; i++) {
        tabs(-SERVO_INDICATE_DEG); sleep_ms(SERVO_INDICATE_STEP_MS);
        tabs(SERVO_INDICATE_DEG);  sleep_ms(SERVO_INDICATE_STEP_MS);
    }
    tabs(0.0f);
    sleep_ms(SERVO_INDICATE_GAP_MS);
}

static void restartContinuous()
{
    mag.setBandwidth(MMC5983MA::Bandwidth::Hz800);   // as startSensorsMaxRate()
    mag.startContinuous(MMC5983MA::ContinuousRate::Hz1000);
}

bool magCalRun()
{
    servoInit();
    printf("\n=== Magnetometer calibration ===\n"
           "Rocket fully assembled? When the tabs flap left-right, slowly turn it through EVERY\n"
           "orientation (nose up, down, sideways, rolled; figure-eights) for %lu s.\n",
           (unsigned long)(MAG_CAL_MS / 1000));

    mag.stopContinuous();                // the calibration takes one-shot readings
    mag.calibrateOffset();               // fresh bridge offset first
    MagCal before = g_magCal;

    flap(1);                             // start signal
    // Servos off while measuring: their holding current changes with the load as the rocket turns,
    // and its field (tenths of a gauss next to the board) would look like a changing hard iron
    servoReleaseAll();
    printf("Starting in %lu s... (servos released while measuring)\n", (unsigned long)(MAG_CAL_COUNTDOWN_MS / 1000));
    sleep_ms(MAG_CAL_COUNTDOWN_MS);
    ledSet(LED_YELLOW, true);
    printf("TURN THE ROCKET NOW (%lu s)\n", (unsigned long)(MAG_CAL_MS / 1000));

    // Collect uncorrected readings (bridge offset removed), spread evenly over MAG_CAL_MS
    mag.setHardIron(0, 0, 0);
    mag.setSoftIronScale(1, 1, 1);
    MagFitLimits lim;
    lim.minCoveragePct = MAG_CAL_MIN_COVERAGE;
    lim.maxSpreadPct = MAG_CAL_MAX_SPREAD_PCT;
    const uint32_t everyUs = (uint32_t)((uint64_t)MAG_CAL_MS * 1000 / MAG_CAL_SAMPLES);
    const uint64_t t0 = time_us_64();
    uint64_t nextSample = t0, nextReport = t0 + 5'000'000;
    int n = 0;
    while (time_us_64() - t0 < (uint64_t)MAG_CAL_MS * 1000) {
        MMC5983MA::Data d;
        if (!mag.readSingle(d)) continue;
        const uint64_t now = time_us_64();
        if (now >= nextSample && n < (int)MAG_CAL_SAMPLES) {
            s_pts[n][0] = d.x; s_pts[n][1] = d.y; s_pts[n][2] = d.z;
            s_tMs[n] = (uint32_t)((now - t0) / 1000);
            n++;
            nextSample += everyUs;
        }
        if (now >= nextReport && n >= 50) {   // live feedback: coverage so far and what's missing
            nextReport += 5'000'000;
            const MagFitResult r = magFitPreview(s_pts, n, lim);
            // Sensor axes on this board: +x toward the tail, +y board right, +z out of the board
            static const char* const axisName[6] = {"tail", "nose", "board-right edge", "board-left edge",
                                                    "board face", "board back"};
            // Earth's field points north and steeply down: "point X north-and-down" = along the field
            printf("  %2lu s: coverage %.0f%%, field %.3f G. Still to point north-and-down:",
                   (unsigned long)((now - t0) / 1'000'000), (double)r.coveragePct, (double)r.strength);
            bool any = false;
            for (int a = 0; a < 6; a++)
                if (r.axisCos[a] < lim.minAxisCos) { printf(" %s", axisName[a]); any = true; }
            printf("%s\n", any ? "" : " nothing, all axes covered");
        }
    }
    ledSet(LED_YELLOW, false);

    saveSamples(n);                      // cal/mag_cal_samples.csv, for checking afterwards
    s_fit = magFit(s_pts, n, lim);
    bool ok = s_fit.ok;
    const char* why = ok ? nullptr : s_fit.why;
    if (ok) {
        for (int i = 0; i < 3; i++) { g_magCal.hard[i] = s_fit.hard[i]; g_magCal.soft[i] = s_fit.soft[i]; }
        g_magCal.strength = s_fit.strength;
        mag.setHardIron(g_magCal.hard[0], g_magCal.hard[1], g_magCal.hard[2]);
        mag.setSoftIronScale(g_magCal.soft[0], g_magCal.soft[1], g_magCal.soft[2]);
    }
    printf("Fit: %s, %d of %d samples kept (%d outliers rejected), coverage %.0f%%, field %.3f G, "
           "strength spread %.2f%% (max %.1f%%)\n",
           s_fit.ellipsoid ? "ellipsoid (hard + soft iron)" : "sphere (hard iron only)", s_fit.n, s_fit.total,
           s_fit.total - s_fit.n, (double)s_fit.coveragePct, (double)s_fit.strength, (double)s_fit.spreadPct,
           (double)s_fit.maxDevPct);
    printf("Raw samples saved to cal/mag_cal_samples.csv\n");
    if (ok) {
        g_magCal.loaded = true;
        if (!magCalSave()) { why = "could not write the SD card"; ok = false; }
    }
    if (!ok) {   // keep what was there before
        g_magCal = before;
        mag.setHardIron(before.hard[0], before.hard[1], before.hard[2]);
        mag.setSoftIronScale(before.soft[0], before.soft[1], before.soft[2]);
    }
    restartContinuous();

    if (ok) {
        printf("Magnetometer calibration SAVED to %s: hard iron (%.4f %.4f %.4f) G, scale (%.3f %.3f %.3f), field %.3f G\n",
               MAG_CAL_FILE, (double)g_magCal.hard[0], (double)g_magCal.hard[1], (double)g_magCal.hard[2],
               (double)g_magCal.soft[0], (double)g_magCal.soft[1], (double)g_magCal.soft[2], (double)g_magCal.strength);
        flap(2);                         // success
    } else {
        printf("Magnetometer calibration FAILED: %s. %s\n", why,
               before.loaded ? "Keeping the previous calibration." : "No calibration in use.");
        ledSet(LED_RED, true);
        tabs(-SERVO_INDICATE_DEG);       // failure: held left
        sleep_ms(2000);
        tabs(0.0f);
        sleep_ms(SERVO_INDICATE_GAP_MS);
        ledSet(LED_RED, false);
    }
    servoReleaseAll();                   // navigation centers them again when it starts
    return ok;
}
