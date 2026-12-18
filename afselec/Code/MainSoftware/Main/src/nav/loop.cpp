/**
 * loop.cpp - The flight loop: NavEKF at full sensor speed on core 0, forever (see loop.h).
 *
 * The rows it publishes are written to the SD card by nav_logger.cpp (core 1).
 * sim/sim.cpp and speed_test/speed_test_nav.cpp mirror navTask(): keep them in sync.
 */
#include "loop.h"
#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "rtos.h"
#include "config.h"
#include "devices.h"
#include "shared.h"
#include "NavEKF.h"
#include "flight_state.h"
#include "roll_test.h"
#include "roll_control.h"
#include "pad_indicator.h"
#include "servo.h"
#include "nav_logger.h"

static_assert(!(ROLL_TEST_ENABLE && ROLL_CTRL_ENABLE), "ROLL_TEST_ENABLE and ROLL_CTRL_ENABLE both drive the fin tabs: turn one off");
static_assert(!ROLL_CTRL_ENABLE || ROLL_FIT_MEASURED || ROLL_CTRL_ALLOW_PRIOR,
              "ROLL_CTRL_ENABLE needs a measured roll_params.h (fly the roll test, then run afs_fit_roll_test.m). "
              "The prior doesn't know which way the tabs roll the rocket. Bench only: ROLL_CTRL_ALLOW_PRIOR");

// ============================================================================
// Navigation: NavEKF at full sensor speed (core 0), forever
// ============================================================================
static NavEKF nav;                 // ~2.5 kB: static, not on the task stack
static float  navLastPressure = NAN;
static FlightStateMachine flight;
static float  navPadTempK = 288.15f;
static float  navMach = 0.0f;
static bool   navBaroLocked = false;   // transonic: barometer not fed to the EKF
static bool   navImuNew = false;       // navFeed() got a new IMU sample
static ekf::Vec3 navAccel = ekf::Vec3::zeros(), navGyro = ekf::Vec3::zeros();   // latest IMU sample fed to the EKF
static bool   navMagNew = false;       // navFeed() got a new magnetometer sample
static ekf::Vec3 navMag = ekf::vec3(NAN, NAN, NAN);   // latest magnetometer reading fed to the EKF (IMU axes, gauss)
// High-g blend: the KX134 takes over from the ICM45686 accelerometer between HIGHG_RETURN_G and HIGHG_SWITCH_G
static bool   navHighGOk = false;                          // KX134 passed the pad cross-check
static bool   navUsingHighG = false;                       // the KX134 is more than half of the accelerometer now
static float  navHighGMag = 0.0f;                          // latest KX134 |accel|, g
static ekf::Vec3 navHighGOffset = ekf::Vec3::zeros();      // KX134 -> ICM45686 offset from the pad, m/s^2
// Roll test / roll control, and the rate/accel averages logged with every row
static RollTest  rollTest;
static RollControl rollCtrl;
static ekf::Vec3 navRateSum = ekf::Vec3::zeros(), navAccSum = ekf::Vec3::zeros();   // bias-corrected, since the last row
static float     navRollRateSum = 0.0f;
static uint32_t  navAvgN = 0;
// "state" serial command: the logger (core 1) counts requests, the nav task (core 0) applies them
static volatile uint32_t navStateRequests = 0;
static float  navImuTemp = NAN, navBaroTemp = NAN;   // latest die temperatures, deg C

void navRequestStateStep() { navStateRequests = navStateRequests + 1; }

// Sensor reads in the filter's (IMU) axes and units; each returns true only for a new sample
static bool navReadImu(ekf::Vec3& accel, ekf::Vec3& gyro)
{
    ICM45686::Data d;
    if (!imu.dataReady() || !imu.read(d)) return false;
    accel = ekf::vec3(d.ax, d.ay, d.az) * NavEKF::G;          // g -> m/s^2
    gyro = ekf::vec3(d.gx, d.gy, d.gz) * NavEKF::DEG2RAD;     // deg/s -> rad/s
    navImuTemp = d.temperature;
    return true;
}

/** Latest KX134 reading in IMU axes, m/s^2, without the pad offset (no data-ready wait: newest sample). */
static bool navReadHighG(ekf::Vec3& accel)
{
    KX134::Data d;
    if (!acc.read(d)) return false;
    const float m[3] = {d.x, d.y, d.z};
    for (int i = 0; i < 3; i++) accel[i] = HIGHG_SIGN[i] * m[HIGHG_AXIS[i]] * NavEKF::G;   // KX134 -> IMU axes
    return true;
}

static bool navReadMag(ekf::Vec3& field)
{
    MMC5983MA::Data d;
    if (!mag.dataReady() || !mag.read(d)) return false;
    const float m[3] = {d.x, d.y, d.z};
    for (int i = 0; i < 3; i++) field[i] = MAG_SIGN[i] * m[MAG_AXIS[i]];   // magnetometer -> IMU axes
    return true;
}

static bool navReadBaro(float& mbar)
{
    if (!baro.update(BARO_TEMP_EVERY)) return false;
    mbar = baro.getPressure();
    navBaroTemp = baro.getTemperature();
    return true;
}

/** Time spent inside the EKF, accumulated between log rows. */
struct EkfTimer {
    uint32_t busyUs = 0, maxUs = 0;
    void add(uint32_t t0) {
        const uint32_t us = time_us_32() - t0;
        busyUs += us;
        if (us > maxUs) maxUs = us;
    }
};

struct NavCounts { uint32_t imu = 0, baro = 0, mag = 0, rows = 0, dropped = 0; };

/** Feeds every sensor that has new data to the filter. */
static void navFeed(EkfTimer& timer, NavCounts& n)
{
    const SensorStatus& on = g_status;
    ekf::Vec3 a, g, m;
    float p;
    navImuNew = false;
    navMagNew = false;
    if (on.imu && navReadImu(a, g)) {
        // High-g blend: the ICM45686 accelerometer (+-16 g) nears clipping at high g, so the KX134
        // takes over gradually: ICM45686 alone below HIGHG_RETURN_G, KX134 alone above HIGHG_SWITCH_G,
        // mixed linearly in between (no step when the source changes). The gyro is always the ICM45686.
        ekf::Vec3 h;
        if (navHighGOk && navReadHighG(h)) {
            h = h + navHighGOffset;
            navHighGMag = ekf::norm(h) / NavEKF::G;
            float w = (navHighGMag - HIGHG_RETURN_G) / (HIGHG_SWITCH_G - HIGHG_RETURN_G);
            w = w < 0.0f ? 0.0f : (w > 1.0f ? 1.0f : w);
            navUsingHighG = w >= 0.5f;   // logged high_g: mostly the KX134
            if (w > 0.0f) a = a * (1.0f - w) + h * w;
        } else {
            navUsingHighG = false;
        }
        const uint32_t t0 = time_us_32();
        nav.imu(time_us_64(), a, g);
        timer.add(t0);
        n.imu++;
        navAccel = a;
        navGyro = g;
        navImuNew = true;
    }
    if (on.mag && navReadMag(m)) {
        const uint32_t t0 = time_us_32();
        nav.magnetometer(time_us_64(), m);
        timer.add(t0);
        n.mag++;
        navMag = m;
        navMagNew = true;
    }
    if (on.baro && navReadBaro(p)) {
        navLastPressure = p;   // still logged (baro_alt_m) while locked out, for comparison
        if (!navBaroLocked) {
            const uint32_t t0 = time_us_32();
            nav.baroPressure(time_us_64(), p);
            timer.add(t0);
            n.baro++;
        }
    }
}

/**
 * Hands a snapshot of the navigation calibration to the logger, which appends it to NAV_CAL_FILE.
 * accAvg / magAvg: raw accelerometer and magnetometer averages over the recent still period.
 */
static void navSendCal(uint8_t kind, uint64_t tUs, const ekf::Vec3& accAvg, const ekf::Vec3& magAvg, uint32_t stillMs)
{
    if (!g_navCal) return;
    NavCalRecord c{};
    c.kind = kind;
    c.tUs = tUs;
    const ekf::Vec3& bg = nav.gyroBias();
    const ekf::Vec3& ba = nav.accelBias();
    for (int i = 0; i < 3; i++) {
        c.gyroBiasDps[i] = bg[i] * NavEKF::RAD2DEG;
        c.accelBias[i] = ba[i];
        c.accelAvg[i] = accAvg[i];
        c.magAvg[i] = magAvg[i];
        c.highGOffset[i] = navHighGOffset[i];
    }
    const NavEKF::RocketAngles ang = nav.rocketAngles();
    c.roll = ang.roll; c.pitch = ang.pitch; c.yaw = ang.yaw;
    c.tilt = nav.tilt(); c.tiltAz = nav.tiltAzimuth();
    c.tiltStd = nav.tiltStd(); c.headingStd = nav.headingStd();
    c.padPressure = nav.padPressure();
    c.padTempC = navPadTempK - 273.15f;
    c.magRefStrength = nav.magStrength();
    c.magEnabled = nav.magStrength() > 0.0f;
    c.highGOk = navHighGOk;
    c.stillMs = stillMs;
    g_navCal->send(c, 0);   // never block the filter
}

/** Dynamic pressure 1/2 rho V^2, Pa: rho from the barometer and the ISA temperature at this altitude. */
static float navQbar()
{
    const float tK = navPadTempK - 0.0065f * (nav.altitude() > 0.0f ? nav.altitude() : 0.0f);
    const float rho = isfinite(navLastPressure) ? navLastPressure * 100.0f / (287.05f * tK) : NAN;
    const float v = nav.speed();
    return 0.5f * rho * v * v;
}

static void navPublish(uint64_t tUs, uint64_t periodUs, NavPhase phase, EkfTimer& timer, NavCounts& n)
{
    NavRow r{};
    r.tUs = tUs;
    r.seq = n.rows++;
    r.phase = (uint8_t)phase;
    r.inFlight = nav.inFlight();
    r.flightState = (uint8_t)flight.state();
    r.baroLocked = navBaroLocked;
    r.mach = navMach;
    r.highG = navUsingHighG;
    r.highGAccel = navHighGMag;

    // Body rates and specific force, averaged over the IMU samples since the previous row
    const float inv = navAvgN ? 1.0f / navAvgN : 0.0f;
    r.p = navRateSum[0] * inv * NavEKF::RAD2DEG;
    r.q = navRateSum[1] * inv * NavEKF::RAD2DEG;
    r.r = navRateSum[2] * inv * NavEKF::RAD2DEG;
    r.rollRate = navRollRateSum * inv;
    r.ax = navAccSum[0] * inv; r.ay = navAccSum[1] * inv; r.az = navAccSum[2] * inv;
    r.magX = navMag[0]; r.magY = navMag[1]; r.magZ = navMag[2];   // latest reading (NaN until the first)
    navRateSum = navAccSum = ekf::Vec3::zeros();
    navRollRateSum = 0.0f;
    navAvgN = 0;

    r.speed = nav.speed();
    r.pressure = navLastPressure;
    r.qbar = navQbar();

    r.tabDeg = ROLL_CTRL_ENABLE ? rollCtrl.deflection() : rollTest.deflection();
    r.tabUs = (uint16_t)servoPulseUs(ROLL_TEST_SERVOS[0]);   // first tab (the others differ only by their centers)
    r.rollTestStatus = (uint8_t)rollTest.status();
    r.rollTestDoublet = rollTest.doublet();
    r.rollCtrlStatus = (uint8_t)rollCtrl.status();
    r.rollAngle = ROLL_CTRL_ENABLE ? rollCtrl.rollDeg() : NAN;
    r.rollCmd = ROLL_CTRL_ENABLE ? rollCtrl.rollCmdDeg() : NAN;
    const ekf::Quat& q = nav.quaternion();
    r.qw = q.w; r.qx = q.x; r.qy = q.y; r.qz = q.z;
    const NavEKF::RocketAngles ang = nav.rocketAngles();
    r.roll = ang.roll; r.pitch = ang.pitch; r.yaw = ang.yaw;
    r.tilt = nav.tilt(); r.tiltAz = nav.tiltAzimuth();
    r.north = nav.north(); r.east = nav.east(); r.alt = nav.altitude();
    const ekf::Vec3& v = nav.velocityNED();
    r.vn = v[0]; r.ve = v[1]; r.vd = v[2];
    r.baroAlt = isfinite(navLastPressure) ? nav.altitudeAt(navLastPressure) : NAN;
    r.tiltStd = nav.tiltStd(); r.headingStd = nav.headingStd();
    r.altStd = nav.altitudeStd(); r.horizStd = nav.horizontalStd();
    const ekf::Vec3& ba = nav.accelBias();
    const ekf::Vec3& bg = nav.gyroBias();
    r.bax = ba[0]; r.bay = ba[1]; r.baz = ba[2];
    r.bgx = bg[0] * NavEKF::RAD2DEG; r.bgy = bg[1] * NavEKF::RAD2DEG; r.bgz = bg[2] * NavEKF::RAD2DEG;
    r.ekfLoad = periodUs ? 100.0f * timer.busyUs / (float)periodUs : 0.0f;
    r.ekfMaxUs = timer.maxUs;
    r.imuN = n.imu; r.baroN = n.baro; r.magN = n.mag;
    r.dropped = n.dropped;
    r.imuTemp = navImuTemp;
    r.baroTemp = navBaroTemp;
    timer = EkfTimer{};

    if (!g_navRows->send(r, 0)) n.dropped++;   // never block the filter
}

static void navTask(void*)
{
    const SensorStatus& on = g_status;
    const uint64_t start = time_us_64();

    // ---- 1. Average the sensors at rest, then start the filter ----
    ekf::Vec3 accSum = ekf::Vec3::zeros(), magSum = ekf::Vec3::zeros();
    ekf::Vec3 hgDiffSum = ekf::Vec3::zeros();   // ICM45686 - KX134, sampled together
    double pSum = 0.0, tSum = 0.0;
    uint32_t accN = 0, magN = 0, pN = 0, hgN = 0;
    uint64_t now = start;
    while ((now - start < (uint64_t)NAV_ALIGN_AVG_MS * 1000 || accN == 0) && now - start < 5'000'000) {
        ekf::Vec3 a, g, m, h;
        float p;
        if (on.imu && navReadImu(a, g)) {
            accSum = accSum + a;
            accN++;
            if (HIGHG_ENABLE && on.acc && navReadHighG(h)) { hgDiffSum = hgDiffSum + (a - h); hgN++; }
        }
        if (on.mag && navReadMag(m)) { magSum = magSum + m; magN++; }
        if (on.baro && navReadBaro(p)) { pSum += p; tSum += baro.getTemperature(); pN++; navLastPressure = p; }
        now = time_us_64();
    }

    NavEKF::Config cfg;
    cfg.padTemperatureK = pN ? 273.15f + (float)(tSum / pN) : 288.15f;
    cfg.magDeclinationDeg = MAG_DECLINATION_DEG;
    for (int i = 0; i < 3; i++) {
        cfg.rocketAxis[i] = ROCKET_AXIS[i];
        cfg.rocketRollRefAxis[i] = ROCKET_ROLL_REF_AXIS[i];
    }
    cfg.magFlightHeadingOnly = MAG_FLIGHT_HEADING_ONLY;
    const ekf::Vec3 accAvg = accN ? accSum * (1.0f / accN) : ekf::Vec3::zeros();

    // High-g cross-check: at rest both accelerometers measure the same 1 g, so a large difference
    // means HIGHG_AXIS / HIGHG_SIGN are wrong (or a sensor is bad): then the ICM45686 is used alone.
    if (HIGHG_ENABLE && hgN > 0) {
        const ekf::Vec3 diff = hgDiffSum * (1.0f / hgN);
        const float diffG = ekf::norm(diff) / NavEKF::G;
        navHighGOk = diffG < HIGHG_PAD_MAX_DIFF_G;
        if (navHighGOk) navHighGOffset = diff;
        printf("High-g KX134 vs ICM45686 on the pad: diff (%.3f %.3f %.3f) g -> %s\n",
               diff[0] / NavEKF::G, diff[1] / NavEKF::G, diff[2] / NavEKF::G,
               navHighGOk ? "OK, high-g takeover enabled"
                          : "TOO LARGE: check HIGHG_AXIS/HIGHG_SIGN in config.h; high-g takeover disabled");
    } else if (HIGHG_ENABLE) {
        printf("High-g KX134 not available: ICM45686 accelerometer used alone\n");
    }
    const ekf::Vec3 magAvg = magN ? magSum * (1.0f / magN) : ekf::Vec3::zeros();   // zeros = no magnetometer
    const float padP = pN ? (float)(pSum / pN) : 1013.25f;
    navPadTempK = cfg.padTemperatureK;

    if (accN == 0 || !nav.begin(padP, accAvg, magAvg, time_us_64(), cfg)) {
        printf("NavEKF did not start: %s\n", on.imu ? "no usable accelerometer reading" : "IMU not available");
        g_navFailed = true;
        vTaskDelete(nullptr);
    }

    // ---- 2. Align while still, then 3. navigate forever ----
    uint64_t alignEnd = start + (uint64_t)NAV_ALIGN_MS * 1000;   // pushed back if the board moves
    uint64_t alignMovedMsgUs = 0;
    const uint64_t idleLogPeriod = 1'000'000 / NAV_LOG_IDLE_HZ;
    const uint64_t flightLogPeriod = 1'000'000 / NAV_LOG_FLIGHT_HZ;
    const uint64_t stationaryPeriod = 1'000'000 / NAV_STATIONARY_HZ;
    const float stationaryDt = 1.0f / NAV_STATIONARY_HZ;
    uint64_t nextLog = time_us_64(), nextStationary = nextLog, lastLog = nextLog;
    NavPhase phase = NavPhase::Aligning;
    EkfTimer timer;
    NavCounts counts;
    float padPressure = padP;                    // pad hold: slowly follows the measured pressure
    float maxGyroDps = 0.0f, maxAccelDevG = 0.0f;   // pad hold / leveling: motion since the last tick
    ekf::Vec3 stillGyroRef = ekf::Vec3::zeros(), stillAccRef = ekf::Vec3::zeros();   // recent raw averages
    bool stillRefInit = false;
    uint64_t lastImuUs = 0;
    ekf::Vec3 levelAccSum = ekf::Vec3::zeros();     // leveling: accelerometer sum since the last tick
    uint32_t levelN = 0;
    float levelGyroPeak = 0.0f, levelAccPeak = 0.0f;   // leveling: recent motion, fading over LEVEL_MOTION_TAU_S
    const float levelDecay = expf(-1.0f / (NAV_STATIONARY_HZ * LEVEL_MOTION_TAU_S));
    uint32_t stateRequestsDone = 0;                 // "state" commands applied
    bool servosHeld = true;                         // servos centered by startNavigation() just before this task
    const uint64_t servosHeldSinceUs = start;
    PadIndicator padIndicator;                      // ready signal on the tabs (nav lock, pad hold)
    float indicateDeg = 0.0f;
    uint32_t padHoldStreak = 0;                     // pad hold ticks applied in a row (rocket still)
    ekf::Vec3 padAccSum = ekf::Vec3::zeros();       // pad hold tilt: accelerometer sum since the last tick
    uint32_t padAccN = 0;
    ekf::Vec3 stillMagRef = ekf::vec3(NAN, NAN, NAN);   // recent raw magnetometer average (calibration record)
    uint64_t lastMagUs = 0;
    // Pad re-calibration (PAD_RECAL_ENABLE): after the pad hold signal
    enum class Recal : uint8_t { Idle, Averaging, Settling, Done };
    Recal recal = Recal::Idle;
    uint64_t recalSinceUs = 0;                      // start of the current still averaging window
    ekf::Vec3 recalAccSum = ekf::Vec3::zeros(), recalMagSum = ekf::Vec3::zeros();
    double recalPSum = 0.0;
    uint32_t recalAccN = 0, recalMagN = 0, recalPN = 0;

    while (true) {
        now = time_us_64();
        navFeed(timer, counts);

        // Transonic barometer lockout, from the EKF's own speed
        navMach = machNumber(nav.speed(), nav.altitude(), navPadTempK);
        navBaroLocked = navMach >= BARO_LOCKOUT_MACH_MIN && navMach <= BARO_LOCKOUT_MACH_MAX;

        bool stateChanged = false;
        if (navImuNew) {
            const ekf::Vec3 a = navAccel - nav.accelBias();
            const ekf::Vec3 w = navGyro - nav.gyroBias();
            FlightInputs in;
            in.accelG = ekf::norm(a) / NavEKF::G;
            in.axialG = (a[0] * ROCKET_AXIS[0] + a[1] * ROCKET_AXIS[1] + a[2] * ROCKET_AXIS[2]) / NavEKF::G;
            in.gyroDps = ekf::norm(w) * NavEKF::RAD2DEG;
            in.altM = nav.altitude();
            in.vertSpeed = nav.verticalSpeed();

            // Motion, from the raw readings only (no bias estimates): how far this sample is from the
            // recent average. A wrong gyro/accel bias estimate can't make a still rocket look moving.
            if (!stillRefInit) {
                stillGyroRef = navGyro;
                stillAccRef = navAccel;
                stillRefInit = true;
            } else {
                const float motionDps = ekf::norm(navGyro - stillGyroRef) * NavEKF::RAD2DEG;
                const float motionG = ekf::norm(navAccel - stillAccRef) / NavEKF::G;
                if (motionDps > maxGyroDps) maxGyroDps = motionDps;
                if (motionG > maxAccelDevG) maxAccelDevG = motionG;
                float k = (float)(now - lastImuUs) * 1e-6f / STILL_REF_TAU_S;
                k = k > 1.0f ? 1.0f : k;
                stillGyroRef = stillGyroRef + (navGyro - stillGyroRef) * k;
                stillAccRef = stillAccRef + (navAccel - stillAccRef) * k;
            }
            lastImuUs = now;
            if (recal == Recal::Averaging) {   // pad re-calibration: raw averages over the still window
                recalAccSum = recalAccSum + navAccel;
                recalAccN++;
                if (isfinite(navLastPressure)) { recalPSum += navLastPressure; recalPN++; }
            }

            // Rates and accel for the log, averaged between rows
            const float rollRateDps = (w[0] * ROCKET_AXIS[0] + w[1] * ROCKET_AXIS[1] + w[2] * ROCKET_AXIS[2]) * NavEKF::RAD2DEG;
            navRateSum = navRateSum + w;
            navAccSum = navAccSum + a;
            navRollRateSum += rollRateDps;
            navAvgN++;
            levelAccSum = levelAccSum + navAccel;
            levelN++;
            if (flight.state() == FlightState::Launchpad) {   // pad hold tilt: averaged between ticks
                padAccSum = padAccSum + navAccel;
                padAccN++;
            }

            // Flight state machine, once per IMU sample after alignment
            if (phase == NavPhase::Navigating) {
                // "state" serial command (bench testing): one step per request
                if (NAV_SERIAL_STATE_CMD && navStateRequests != stateRequestsDone) {
                    stateRequestsDone++;
                    stateChanged |= flight.advance(now);
                }
                if (!(NAV_SERIAL_STATE_CMD && NAV_SERIAL_STATE_MANUAL))   // manual mode: detectors paused
                    stateChanged |= flight.update(now, in);   // the logger prints state changes (no UART time here)
                if (flight.state() != FlightState::Launchpad && !nav.inFlight()) nav.setInFlight(true);

                // Roll test: every fin tab gets the same doublet angle during coast (register writes
                // on each change, so the command lines up with this IMU sample in the log)
                if (ROLL_TEST_ENABLE) {
                    const float before = rollTest.deflection();
                    const float deg = rollTest.update(now, flight.state(), flight.stateSinceUs(), in.vertSpeed,
                                                      nav.speed(), rollRateDps);
                    if (deg != before)
                        for (int s : ROLL_TEST_SERVOS) servoWriteDeg(s, deg);
                }
                // Roll control: same tabs, same angle on each; integrates the roll angle on every sample
                if (ROLL_CTRL_ENABLE) {
                    const float before = rollCtrl.deflection();
                    const float deg = rollCtrl.update(now, flight.state(), rollRateDps, nav.speed(), navQbar());
                    if (deg != before)
                        for (int s : ROLL_TEST_SERVOS) servoWriteDeg(s, deg);
                }
            }
        }
        if (navMagNew) {   // recent raw magnetometer average (for the calibration record), ~0.5 s
            if (!isfinite(stillMagRef[0])) {
                stillMagRef = navMag;
            } else {
                float k = (float)(now - lastMagUs) * 1e-6f / 0.5f;
                k = k > 1.0f ? 1.0f : k;
                stillMagRef = stillMagRef + (navMag - stillMagRef) * k;
            }
            lastMagUs = now;
            if (recal == Recal::Averaging) { recalMagSum = recalMagSum + navMag; recalMagN++; }
        }

        // Biases frozen in flight (launch .. landed): they keep the values learned on the pad
        {
            const FlightState fs = flight.state();
            nav.setFreezeBiases(FREEZE_BIASES_IN_FLIGHT && fs != FlightState::Launchpad && fs != FlightState::Landed);
        }

        // Ready signals on the fin tabs: left-right = nav lock; a second left-right (as soon as pad
        // hold is holding) = pad hold too; a double left-right = pad re-calibration done
        bool indicating = false;
        if (SERVO_INDICATE_ENABLE && !padIndicator.done()) {
            const bool eligible = phase == NavPhase::Navigating && flight.state() == FlightState::Launchpad;
            bool lock = false;
            if (eligible) {
                const NavEKF::RocketAngles ang = nav.rocketAngles();
                lock = fabsf(ang.pitch) < NAV_LOCK_DEG && fabsf(ang.yaw) < NAV_LOCK_DEG;   // = the blue LED
            }
            const bool padHoldOk = PAD_HOLD && padHoldStreak >= NAV_STATIONARY_HZ / 2;   // held for the last 0.5 s
            const PadIndicator::Stage before = padIndicator.stage();
            const bool wasRunning = padIndicator.playing();
            float deg;
            indicating = padIndicator.update(now, eligible, lock, padHoldOk, recal == Recal::Done, deg);
            if (indicating) {
                const PadIndicator::Stage stage = padIndicator.stage();
                if (stage != before)   // one-off message (~5 ms of UART time; the filter catches up from the timestamps)
                    printf(stage == PadIndicator::Stage::LockSignal    ? "Pad signal: nav lock OK\n" :
                           stage == PadIndicator::Stage::PadHoldSignal ? "Pad signal: pad hold ON\n"
                                                                       : "Pad signal: re-calibration done\n");
                if (!wasRunning || deg != indicateDeg)
                    for (int s : ROLL_TEST_SERVOS) servoWriteDeg(s, deg);
                indicateDeg = deg;
                servosHeld = true;
            } else if (wasRunning) {   // finished (or launched mid-signal)
                if (SERVO_RELEASE_ON_PAD && flight.state() == FlightState::Launchpad) {
                    servoReleaseAll();
                    servosHeld = false;
                } else {
                    servoCenterAll();
                    servosHeld = true;
                }
            }
        }

        // Servo power: on the ground (alignment, pad, and after landing if enabled) the servos are
        // released once they've had SERVO_PAD_CENTER_MS to reach center; from launch on they are
        // driven to center and held for the flight.
        if (SERVO_RELEASE_ON_PAD && !indicating) {
            const FlightState fs = flight.state();
            const bool onGround = phase == NavPhase::Aligning || fs == FlightState::Launchpad ||
                                  (SERVO_RELEASE_AFTER_LANDING && fs == FlightState::Landed);
            if (onGround) {
                if (servosHeld && now - servosHeldSinceUs >= (uint64_t)SERVO_PAD_CENTER_MS * 1000) {
                    servoReleaseAll();
                    servosHeld = false;
                }
            } else if (!servosHeld) {
                servoCenterAll();   // launch: hold center actively for the flight
                servosHeld = true;
            }
        }

        // Pad hold: still on the pad -> zero velocity/rotation, horizontal position 0, altitude zero
        // follows the weather. Skipped (and the gyro window dropped) if the IMU moved.
        if (PAD_HOLD && phase == NavPhase::Navigating && flight.state() == FlightState::Launchpad &&
            now >= nextStationary) {
            nextStationary += stationaryPeriod;
            if (nextStationary < now) nextStationary = now + stationaryPeriod;
            const uint32_t t0 = time_us_32();
            if (maxGyroDps < PAD_STILL_GYRO_DPS && maxAccelDevG < PAD_STILL_ACCEL_G) {
                nav.stationary(now);
                nav.horizontalPosition(now, 0.0f, 0.0f, PAD_HOLD_POS_STD_M);
                if (PAD_HOLD_TILT) {
                    if (PAD_HOLD_TILT_FROM_GRAVITY) {   // tilt measured: the accelerometer points straight up
                        if (padAccN > 0) nav.gravityDirection(now, padAccSum * (1.0f / padAccN), PAD_HOLD_TILT_STD_DEG, true, true);
                    } else {                            // tilt given in config.h
                        nav.noseDirection(now, PAD_HOLD_PITCH_DEG, PAD_HOLD_YAW_DEG, PAD_HOLD_TILT_STD_DEG);
                    }
                }
                if (isfinite(navLastPressure)) {
                    padPressure += (navLastPressure - padPressure) * (stationaryDt / PAD_PRESSURE_TAU_S);
                    nav.setPadPressure(padPressure);
                }
                padHoldStreak++;
            } else {
                nav.clearStationaryWindow();
                padHoldStreak = 0;
            }
            timer.add(t0);
            maxGyroDps = maxAccelDevG = 0.0f;
            padAccSum = ekf::Vec3::zeros();   // next averaging window
            padAccN = 0;
        }

        // Pad re-calibration, after the pad hold signal: the power-up calibration again, on the rail.
        //   Averaging: NAV_ALIGN_AVG_MS of stillness (any movement starts the window over), then the
        //              filter is restarted from those averages (tilt, heading, altitude zero)
        //   Settling:  NAV_ALIGN_MS of continuous pad hold while it learns the biases, then done
        // Dropped if it launches first (only runs on the LAUNCHPAD).
        if (PAD_RECAL_ENABLE && phase == NavPhase::Navigating && flight.state() == FlightState::Launchpad) {
            switch (recal) {
                case Recal::Idle:
                    if (padIndicator.stage() == PadIndicator::Stage::Recalibrating) {
                        recal = Recal::Averaging;
                        recalSinceUs = now;
                        recalAccSum = recalMagSum = ekf::Vec3::zeros();
                        recalPSum = 0.0;
                        recalAccN = recalMagN = recalPN = 0;
                        printf("Pad re-calibration: keep the rocket still\n");
                    }
                    break;
                case Recal::Averaging:
                    if (padHoldStreak == 0) {   // moved (or not yet still): start the window over
                        recalSinceUs = now;
                        recalAccSum = recalMagSum = ekf::Vec3::zeros();
                        recalPSum = 0.0;
                        recalAccN = recalMagN = recalPN = 0;
                    } else if (now - recalSinceUs >= (uint64_t)NAV_ALIGN_AVG_MS * 1000 && recalAccN > 0) {
                        const ekf::Vec3 a = recalAccSum * (1.0f / recalAccN);
                        const ekf::Vec3 m = recalMagN ? recalMagSum * (1.0f / recalMagN) : ekf::Vec3::zeros();
                        const float p = recalPN ? (float)(recalPSum / recalPN) : padPressure;
                        if (nav.begin(p, a, m, now, cfg)) {   // restart the filter from the still averages
                            padPressure = p;
                            padHoldStreak = 0;
                            recal = Recal::Settling;
                            printf("Pad re-calibration: filter restarted, learning the biases (%.1f s still)\n",
                                   NAV_ALIGN_MS / 1e3);
                        } else {
                            recalSinceUs = now;
                        }
                    }
                    break;
                case Recal::Settling:
                    if (padHoldStreak >= (uint32_t)((uint64_t)NAV_ALIGN_MS * NAV_STATIONARY_HZ / 1000)) {
                        recal = Recal::Done;   // the indicator plays signal 3
                        navSendCal(1, now - start, stillAccRef, stillMagRef, NAV_ALIGN_MS);
                        printf("Pad re-calibration done: gyro bias (%.3f %.3f %.3f) deg/s, tilt %.2f deg\n",
                               nav.gyroBias()[0] * NavEKF::RAD2DEG, nav.gyroBias()[1] * NavEKF::RAD2DEG,
                               nav.gyroBias()[2] * NavEKF::RAD2DEG, nav.tilt());
                    }
                    break;
                case Recal::Done:
                    break;
            }
        }

        // After apogee: leveling when still, and a weak "horizontal velocity ~ 0", so a tilt error
        // can't make the horizontal velocity grow without limit (nothing else measures it)
        const bool afterApogee = phase == NavPhase::Navigating &&
                                 (flight.state() == FlightState::Descent || flight.state() == FlightState::Landed);
        if (afterApogee && now >= nextStationary) {
            nextStationary += stationaryPeriod;
            if (nextStationary < now) nextStationary = now + stationaryPeriod;
            const uint32_t t0 = time_us_32();
            // Graded, never all-or-nothing: full trust when still, less and less the more it moves.
            // m = how far past the stillness limits it moved; std grows as 1 + m^2 (m = 1 -> 1/4 weight)
            // The motion is a peak that fades over LEVEL_MOTION_TAU_S, so a swing under the parachute
            // (which briefly stops rotating at each end, where it's most tilted) keeps the weight low
            // for the whole swing
            levelGyroPeak = fmaxf(maxGyroDps, levelGyroPeak * levelDecay);
            levelAccPeak = fmaxf(maxAccelDevG, levelAccPeak * levelDecay);
            if (LEVEL_WHEN_STILL && levelN > 0) {
                const float m = fmaxf(levelGyroPeak / LEVEL_STILL_GYRO_DPS, levelAccPeak / LEVEL_STILL_ACCEL_G);
                // After landing (with the landed hold) only the attitude may change, so position stays put
                nav.gravityDirection(now, levelAccSum * (1.0f / levelN), LEVEL_STD_DEG * (1.0f + m * m),
                                     LANDED_HOLD && flight.state() == FlightState::Landed);
            }
            const bool landed = flight.state() == FlightState::Landed;
            if (landed && LANDED_HOLD) {
                // Landed hold: not moving and not rotating. Velocity firmly 0; the rotation part
                // (which also re-learns the gyro bias) is graded by recent motion like leveling, so
                // tumbling or bouncing right after touchdown isn't absorbed as gyro bias.
                const float m = levelGyroPeak / LEVEL_STILL_GYRO_DPS;
                // Only velocity and biases are corrected: position stays where it landed and attitude
                // isn't jolted by old flight errors (leveling still corrects the tilt gradually)
                nav.stationary(now, LANDED_HOLD_VEL_STD_MPS,
                               LANDED_HOLD_RATE_STD_DPS * NavEKF::DEG2RAD * (1.0f + m * m), true);
            } else {
                nav.clearStationaryWindow();   // the landed hold's gyro average starts at touchdown
                // Spread over every tick (same information as one HVEL_PRIOR_HZ update), so it's smooth
                if (HVEL_PRIOR) {
                    const float std = landed ? HVEL_LANDED_STD_MPS : HVEL_DESCENT_STD_MPS;
                    nav.horizontalVelocity(now, 0.0f, 0.0f, std * sqrtf((float)NAV_STATIONARY_HZ / HVEL_PRIOR_HZ));
                }
            }
            timer.add(t0);
            maxGyroDps = maxAccelDevG = 0.0f;
            levelAccSum = ekf::Vec3::zeros();   // next averaging window
            levelN = 0;
        } else if (!afterApogee) {
            levelAccSum = ekf::Vec3::zeros();   // only collect after apogee
            levelN = 0;
        }

        if (phase == NavPhase::Aligning) {
            if (now >= alignEnd) {
                phase = NavPhase::Navigating;
                if (NAV_FLIGHT_MODE_AFTER_ALIGN) nav.setInFlight(true);
                // One-off message (~10 ms of UART time; the filter catches up from the timestamps)
                printf("Aligned: roll %.1f pitch %.1f yaw %.1f deg, gyro bias (%.3f %.3f %.3f) deg/s. Navigating.\n",
                       nav.rocketAngles().roll, nav.rocketAngles().pitch, nav.rocketAngles().yaw, nav.gyroBias()[0] * NavEKF::RAD2DEG,
                       nav.gyroBias()[1] * NavEKF::RAD2DEG, nav.gyroBias()[2] * NavEKF::RAD2DEG);
                navSendCal(0, now - start, stillAccRef, stillMagRef, NAV_ALIGN_MS);   // -> cal/nav_cal.txt
            } else if (now >= nextStationary) {
                nextStationary += stationaryPeriod;
                const uint32_t t0 = time_us_32();
                if (maxGyroDps < PAD_STILL_GYRO_DPS && maxAccelDevG < PAD_STILL_ACCEL_G) {
                    nav.stationary(now);   // still: learn the gyro bias
                } else {
                    // Moved: don't learn the motion as gyro bias, and start the alignment time over
                    nav.clearStationaryWindow();
                    alignEnd = now + (uint64_t)NAV_ALIGN_MS * 1000;
                    if (now - alignMovedMsgUs >= 2'000'000) {   // one line every 2 s at most (UART time)
                        alignMovedMsgUs = now;
                        printf("Alignment: board moved (%.1f deg/s, %.2f g), restarting %.1f s - keep it still\n",
                               maxGyroDps, maxAccelDevG, NAV_ALIGN_MS / 1e3);
                    }
                }
                timer.add(t0);
                maxGyroDps = maxAccelDevG = 0.0f;
            }
        }

        // Log fast in flight, slowly on the pad / landed; a state change is logged immediately
        const FlightState fs = flight.state();
        const bool flying = phase == NavPhase::Navigating && fs != FlightState::Launchpad && fs != FlightState::Landed;
        const uint64_t logPeriod = flying ? flightLogPeriod : idleLogPeriod;
        if (stateChanged) nextLog = now;
        if (now >= nextLog) {
            nextLog += logPeriod;
            if (nextLog < now) nextLog = now + logPeriod;   // after a slow period or a state change
            navPublish(now - start, now - lastLog, phase, timer, counts);
            lastLog = now;
        }
    }
}

bool startNavigation()
{
    // Created here, after the speed test's tasks are gone, so their stacks are back in the heap
    if (!g_navRows) g_navRows = new rtos::Queue<NavRow>(NAV_QUEUE_LEN);
    if (!g_navCal) g_navCal = new rtos::Queue<NavCalRecord>(4);
    if (!g_navRows->valid()) panic("not enough FreeRTOS heap for the navigation queue");

    const bool fileOk = navLogOpen();

    servoInit();  // every servo to its center (the roll test moves ROLL_TEST_SERVOS during coast)
    printf("\nNavigation: keep the board still for %.1f s to align\n", NAV_ALIGN_MS / 1e3);
    if (NAV_SERIAL_STATE_CMD)
        printf("Serial command on: send \"state\" to step the flight state%s\n",
               NAV_SERIAL_STATE_MANUAL ? " (automatic detection paused)" : "");
    if (fileOk) printf("Starting write: %s\n", navLogName());
    rtos::spawn(navTask, "nav", NAV_STACK_WORDS, NAV_PRIORITY, nullptr, NAV_CORE);
    return fileOk;
}
