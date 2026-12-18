/**
 * nav_logger.cpp - Navigation logger (core 1, forever): see nav_logger.h.
 */
#include "nav_logger.h"
#include <stdio.h>
#include <math.h>
#include <strings.h>
#include "pico/stdlib.h"
#include "config.h"
#include "devices.h"
#include "shared.h"
#include "boot.h"
#include "NavEKF.h"
#include "flight_state.h"
#include "roll_test.h"
#include "roll_control.h"
#include "mag_cal.h"
#include "leds.h"
#include "serial_in.h"
#include "telemetry.h"
#include "aux_sensors.h"
#include "loop.h"

static bool navFileOk = false;
static char navLogFile[48];

static void writeNavHeader()
{
    logFile.writeHeader({
        "t_us", "seq", "phase", "in_flight", "flight_state", "mach", "baro_locked", "high_g", "high_g_accel_g",
        "p_dps", "q_dps", "r_dps", "roll_rate_dps", "ax_mps2", "ay_mps2", "az_mps2",
        "mag_x_G", "mag_y_G", "mag_z_G",
        "speed_mps", "pressure_mbar", "qbar_pa", "tab_deg", "tab_us", "roll_test", "doublet",
        "roll_ctrl", "roll_angle_deg", "roll_cmd_deg",
        "qw", "qx", "qy", "qz", "roll_deg", "pitch_deg", "yaw_deg", "tilt_deg", "tilt_az_deg",
        "north_m", "east_m", "alt_m", "vn_mps", "ve_mps", "vd_mps", "baro_alt_m",
        "tilt_std_deg", "heading_std_deg", "alt_std_m", "horiz_std_m",
        "ba_x_mps2", "ba_y_mps2", "ba_z_mps2", "bg_x_dps", "bg_y_dps", "bg_z_dps",
        "ekf_load_pct", "ekf_max_us", "imu_n", "baro_n", "mag_n", "dropped",
        "imu_temp_c", "baro_temp_c", "board_temp_c", "bus_v", "current_ma", "power_mw",
    });
}

bool navLogOpen()
{
    navFileOk = createLogFile(NAV_LOG_PREFIX, navLogFile, sizeof navLogFile);
    if (navFileOk) writeNavHeader();
    return navFileOk;
}

const char* navLogName() { return navFileOk ? navLogFile : nullptr; }

// ============================================================================
// Navigation logger (the calling task, core 1), forever
// ============================================================================
// TMP117 board temperature and INA219 power, read by the logger (core 1) at NAV_TEMP_HZ / NAV_POWER_HZ
static AuxReadings navAux;
static AuxPoller navAuxPoller;

static void pollAux()
{
    navAuxPoller.poll(navAux);
}

static void writeNavRow(const NavRow& r)
{
    logFile.add(r.tUs).add(r.seq).add((uint32_t)r.phase).add((uint32_t)r.inFlight)
           .add((uint32_t)r.flightState).add(r.mach, 3).add((uint32_t)r.baroLocked)
           .add((uint32_t)r.highG).add(r.highGAccel, 2)
           .add(r.p, 2).add(r.q, 2).add(r.r, 2).add(r.rollRate, 2)
           .add(r.ax, 3).add(r.ay, 3).add(r.az, 3)
           .add(r.magX, 5).add(r.magY, 5).add(r.magZ, 5)
           .add(r.speed, 2).add(r.pressure, 3).add(r.qbar, 1)
           .add(r.tabDeg, 2).add((uint32_t)r.tabUs).add((uint32_t)r.rollTestStatus).add((uint32_t)r.rollTestDoublet)
           .add((uint32_t)r.rollCtrlStatus).add(r.rollAngle, 2).add(r.rollCmd, 2)
           .add(r.qw, 6).add(r.qx, 6).add(r.qy, 6).add(r.qz, 6)
           .add(r.roll, 2).add(r.pitch, 2).add(r.yaw, 2).add(r.tilt, 2).add(r.tiltAz, 1)
           .add(r.north, 3).add(r.east, 3).add(r.alt, 3).add(r.vn, 3).add(r.ve, 3).add(r.vd, 3)
           .add(r.baroAlt, 2)
           .add(r.tiltStd, 3).add(r.headingStd, 3).add(r.altStd, 3).add(r.horizStd, 3)
           .add(r.bax, 4).add(r.bay, 4).add(r.baz, 4).add(r.bgx, 4).add(r.bgy, 4).add(r.bgz, 4)
           .add(r.ekfLoad, 1).add(r.ekfMaxUs).add(r.imuN).add(r.baroN).add(r.magN).add(r.dropped)
           .add(r.imuTemp, 2).add(r.baroTemp, 2).add(navAux.boardTemp, 3)
           .add(navAux.busV, 3).add(navAux.currentMa, 1).add(navAux.powerMw, 1)
           .endRow();
}

/** Appends one navigation calibration block to NAV_CAL_FILE ("key = value", one per line). */
static void writeNavCal(const NavCalRecord& c)
{
    if (!(sd.isMounted() || sd.begin())) return;
    if (!sd.exists(CAL_DIR)) sd.mkdir(CAL_DIR);
    SDFile f(NAV_CAL_FILE, SDFile::Mode::Append);
    if (!f) {
        printf("[nav] could not write %s\n", NAV_CAL_FILE);
        return;
    }
    auto norm3 = [](const float* v) { return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); };
    f.printf("\n==== navigation calibration: %s ====\n", c.kind == 0 ? "power-up alignment" : "pad re-calibration");
    f.printf("nav_log = %s\n", navFileOk ? navLogFile : "(none)");
    f.printf("time_s = %.3f   # since navigation started\n", (double)(c.tUs * 1e-6));
    f.printf("still_time_s = %.1f\n", (double)(c.stillMs / 1e3f));
    f.printf("# Biases (IMU axes: +x board right, +y nose, +z out of the board)\n");
    f.printf("gyro_bias_x_dps = %.4f\ngyro_bias_y_dps = %.4f\ngyro_bias_z_dps = %.4f\n",
             (double)c.gyroBiasDps[0], (double)c.gyroBiasDps[1], (double)c.gyroBiasDps[2]);
    f.printf("accel_bias_x_mps2 = %.4f\naccel_bias_y_mps2 = %.4f\naccel_bias_z_mps2 = %.4f\n",
             (double)c.accelBias[0], (double)c.accelBias[1], (double)c.accelBias[2]);
    f.printf("# Attitude (rocket angles as logged; yaw = lean toward north, pitch = toward east)\n");
    f.printf("roll_deg = %.2f\npitch_deg = %.2f\nyaw_deg = %.2f\ntilt_deg = %.2f\ntilt_azimuth_deg = %.1f\n",
             (double)c.roll, (double)c.pitch, (double)c.yaw, (double)c.tilt, (double)c.tiltAz);
    f.printf("tilt_std_deg = %.3f\nheading_std_deg = %.3f\n", (double)c.tiltStd, (double)c.headingStd);
    f.printf("pad_tilt_source = %s\n", !PAD_HOLD_TILT ? "none" : PAD_HOLD_TILT_FROM_GRAVITY ? "gravity" : "config.h pitch/yaw");
    f.printf("# Barometer\n");
    f.printf("pad_pressure_mbar = %.3f\npad_temp_c = %.2f\n", (double)c.padPressure, (double)c.padTempC);
    f.printf("# Raw sensor averages over the last ~2 s (IMU axes)\n");
    f.printf("accel_avg_x_mps2 = %.4f\naccel_avg_y_mps2 = %.4f\naccel_avg_z_mps2 = %.4f\naccel_avg_g = %.5f\n",
             (double)c.accelAvg[0], (double)c.accelAvg[1], (double)c.accelAvg[2], (double)(norm3(c.accelAvg) / NavEKF::G));
    f.printf("mag_avg_x_G = %.5f\nmag_avg_y_G = %.5f\nmag_avg_z_G = %.5f\nmag_avg_G = %.5f\n",
             (double)c.magAvg[0], (double)c.magAvg[1], (double)c.magAvg[2], (double)norm3(c.magAvg));
    f.printf("# Magnetometer\n");
    f.printf("mag_in_use = %s\nmag_ref_strength_G = %.5f\nmag_flight_mode = %s\n", c.magEnabled ? "yes" : "no",
             (double)c.magRefStrength, MAG_FLIGHT_HEADING_ONLY ? "heading only" : "3D direction");
    f.printf("mag_cal = %s\n", g_magCal.loaded ? MAG_CAL_FILE : "none (uncalibrated)");
    f.printf("mag_hard_iron_x_G = %.5f\nmag_hard_iron_y_G = %.5f\nmag_hard_iron_z_G = %.5f   # sensor axes\n",
             (double)g_magCal.hard[0], (double)g_magCal.hard[1], (double)g_magCal.hard[2]);
    f.printf("mag_soft_iron_scale_x = %.4f\nmag_soft_iron_scale_y = %.4f\nmag_soft_iron_scale_z = %.4f\n",
             (double)g_magCal.soft[0], (double)g_magCal.soft[1], (double)g_magCal.soft[2]);
    f.printf("# High-g accelerometer (KX134)\n");
    f.printf("highg_takeover = %s\nhighg_offset_x_mps2 = %.4f\nhighg_offset_y_mps2 = %.4f\nhighg_offset_z_mps2 = %.4f\n",
             c.highGOk ? "enabled" : "disabled", (double)c.highGOffset[0], (double)c.highGOffset[1], (double)c.highGOffset[2]);
    f.printf("# Settings\nfreeze_biases_in_flight = %s\nstill_limits = %.1f deg/s, %.3f g\n",
             FREEZE_BIASES_IN_FLIGHT ? "yes" : "no", (double)PAD_STILL_GYRO_DPS, (double)PAD_STILL_ACCEL_G);
    f.close();
    printf("[nav] %s saved to %s\n", c.kind == 0 ? "alignment" : "pad re-calibration", NAV_CAL_FILE);
}

/**
 * Total nav rows that never made it to the SD card so far: rows dropped because the logger fell
 * behind (queue full) plus failed SD writes.
 */
static unsigned long navDroppedTotal(const NavRow& r)
{
    return (unsigned long)r.dropped + (navFileOk ? (unsigned long)logFile.errorCount() : 0ul);
}

/** One status line: flight state, altitude, attitude, IMU rate and average EKF load since the previous status. */
static void printNavStatus(const NavRow& r, const NavRow& prev, float avgLoad)
{
    const double dt = (r.tUs - prev.tUs) * 1e-6;
    const double imuHz = dt > 0 ? (r.imuN - prev.imuN) / dt : 0.0;
    printf("[nav %7.1f s] %s | alt %7.2f m (1-sigma %.2f) vs %6.1f m/s M %.2f%s | roll %6.1f pitch %6.1f yaw %5.1f"
           " tilt %5.1f deg | IMU %.0f Hz, EKF %.0f%% of core 0 | SD rows dropped %lu (queue %lu, write errors %lu)"
           " | radio %lu sent\n",
           r.tUs * 1e-6, flightStateName((FlightState)r.flightState), r.alt, r.altStd, -r.vd, r.mach,
           r.baroLocked ? " (baro off)" : r.highG ? " (high-g)" : "", r.roll, r.pitch, r.yaw, r.tilt, imuHz,
           avgLoad, navDroppedTotal(r), (unsigned long)r.dropped,
           navFileOk ? (unsigned long)logFile.errorCount() : 0ul, (unsigned long)telemetrySent());
}

/** One serial-plotter line: altitude (z up, m), orientation (deg) and total SD rows dropped. */
static void printNavPlot(const NavRow& r)
{
    if constexpr (NAV_PLOT_TELEPLOT) {
        printf(">z:%.3f\n>roll:%.2f\n>pitch:%.2f\n>yaw:%.2f\n>dropped:%lu\n", r.alt, r.roll, r.pitch, r.yaw,
               navDroppedTotal(r));
    } else {
        printf("z:%.3f,roll:%.2f,pitch:%.2f,yaw:%.2f,dropped:%lu\n", r.alt, r.roll, r.pitch, r.yaw,
               navDroppedTotal(r));
    }
}

void navLoggerLoop()
{
    constexpr bool plotting = NAV_PLOT_HZ > 0;
    constexpr uint64_t plotPeriodUs = plotting ? 1'000'000ull / NAV_PLOT_HZ : 0;
    constexpr bool statusOn = NAV_STATUS_PERIOD_MS > 0 && !plotting;   // text lines would confuse the plotter

    NavRow r, prevStatus{};
    uint8_t lastFlightState = (uint8_t)FlightState::Launchpad;
    uint8_t lastRollTest = (uint8_t)RollTest::Status::Waiting;
    uint8_t lastRollCtrl = (uint8_t)RollControl::Status::Waiting;
    float loadSum = 0.0f;
    uint32_t loadN = 0;
    bool havePrev = false;
    uint64_t nextStatusUs = (uint64_t)NAV_STATUS_PERIOD_MS * 1000;
    uint64_t nextPlotUs = 0;

    while (true) {
        pollAux();   // TMP117 + INA219 on I2C: only this task uses them during navigation
        NavCalRecord cal;
        while (g_navCal && g_navCal->receive(cal, 0)) writeNavCal(cal);   // calibration snapshots -> cal/
        // Wait no longer than the faster I2C poll period, so they keep their rates on the pad too
        // (rows only every 1/NAV_LOG_IDLE_HZ there)
        constexpr uint32_t auxHz = NAV_POWER_HZ > NAV_TEMP_HZ ? NAV_POWER_HZ : NAV_TEMP_HZ;
        constexpr uint32_t waitMs = auxHz >= 1000 ? 1 : 1000 / auxHz;
        if (!g_navRows->receive(r, waitMs)) {
            if (g_navFailed && navFileOk) {   // nothing will ever arrive: close the empty log
                logFile.close();
                navFileOk = false;
            }
            continue;
        }
        if (navFileOk) writeNavRow(r);   // CSVWriter syncs to the card every second
        telemetryUpdate(r, navFileOk && logFile.errorCount() == 0);   // the radio sends the newest row

        // "state" serial command (bench testing): ask the nav task for the next flight state
        if constexpr (NAV_SERIAL_STATE_CMD) {
            static SerialLineReader cmd(300, /*echo*/ false);
            char line[32];
            if (cmd.poll(line, sizeof line)) {
                if (strcasecmp(line, "state") != 0) {
                    printf("[nav] unknown command \"%s\" (send \"state\")\n", line);
                } else if (r.phase != (uint8_t)NavPhase::Navigating) {
                    printf("[nav] \"state\" ignored: still aligning\n");
                } else if (r.flightState == (uint8_t)FlightState::Landed) {
                    printf("[nav] \"state\" ignored: already LANDED\n");
                } else {
                    navRequestStateStep();
                    printf("[nav] \"state\" received: advancing from %s\n", flightStateName((FlightState)r.flightState));
                }
            }
        }

        if (r.flightState != lastFlightState) {
            lastFlightState = r.flightState;
            printf("[nav %7.1f s] STATE -> %s (alt %.1f m, vs %.1f m/s, M %.2f)\n", r.tUs * 1e-6,
                   flightStateName((FlightState)r.flightState), r.alt, -r.vd, r.mach);
        }
        if (r.rollTestStatus != lastRollTest) {
            lastRollTest = r.rollTestStatus;
            printf("[nav %7.1f s] ROLL TEST -> %s (doublet %u, speed %.1f m/s, qbar %.0f Pa, roll rate %.0f deg/s)\n",
                   r.tUs * 1e-6, rollTestStatusName((RollTest::Status)r.rollTestStatus), r.rollTestDoublet,
                   r.speed, r.qbar, r.rollRate);
        }
        if (r.rollCtrlStatus != lastRollCtrl) {
            lastRollCtrl = r.rollCtrlStatus;
            printf("[nav %7.1f s] ROLL CTRL -> %s (roll %.0f deg, cmd %.0f deg, speed %.1f m/s, qbar %.0f Pa, roll rate %.0f deg/s)\n",
                   r.tUs * 1e-6, rollControlStatusName((RollControl::Status)r.rollCtrlStatus), r.rollAngle, r.rollCmd,
                   r.speed, r.qbar, r.rollRate);
        }

        // Blue LED = nav lock: aligned and navigating, with pitch and yaw both within NAV_LOCK_DEG
        ledSet(LED_BLUE, r.phase == (uint8_t)NavPhase::Navigating &&
                         fabsf(r.pitch) < NAV_LOCK_DEG && fabsf(r.yaw) < NAV_LOCK_DEG);

        loadSum += r.ekfLoad;
        loadN++;
        if (!havePrev) { prevStatus = r; havePrev = true; }
        if (plotting && r.phase == (uint8_t)NavPhase::Navigating && r.tUs >= nextPlotUs) {
            // Skip ahead rather than catching up if rows arrive late
            nextPlotUs = (nextPlotUs + plotPeriodUs > r.tUs) ? nextPlotUs + plotPeriodUs : r.tUs + plotPeriodUs;
            printNavPlot(r);
        }

        if (statusOn && r.tUs >= nextStatusUs) {
            nextStatusUs += (uint64_t)NAV_STATUS_PERIOD_MS * 1000;
            printNavStatus(r, prevStatus, loadN ? loadSum / loadN : 0.0f);
            prevStatus = r;
            loadSum = 0.0f;
            loadN = 0;
        }
    }
}
