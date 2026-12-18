/**
 * speed_test_nav.cpp - Speed test with navigation (RUN_SPEED_TEST_NAV): the nav task's calculations
 * on every snapshot, with its own filter / state machine / roll controller (the real ones start
 * fresh afterwards). Nothing is moved: the roll control output is computed and thrown away.
 *
 * Mirrors navFeed() and navTask() in nav/loop.cpp: if you change that loop, make the same change here.
 */
#include "speed_test_nav.h"
#include <math.h>
#include "pico/stdlib.h"
#include "config.h"
#include "shared.h"
#include "NavEKF.h"
#include "flight_state.h"
#include "roll_control.h"

static RollControl::Params speedNavRollParams()
{
    RollControl::Params p = RollControl::Params::defaults();
    p.bench = true;                       // fixed speed, no dynamic pressure check
    p.startMs = 0;
    p.abortDps = p.abortErrDeg = 1e9f;    // never stops, so the control law runs for the whole test
    return p;
}

struct SpeedNav {
    NavEKF ekf;
    FlightStateMachine flight;
    RollControl roll{speedNavRollParams()};
    bool rollLaunched = false;
    NavEKF::Config cfg;
    bool started = false;
    uint64_t avgStartUs = 0;
    ekf::Vec3 accSum = ekf::Vec3::zeros(), magSum = ekf::Vec3::zeros();
    double pSum = 0.0, tSum = 0.0;
    uint32_t accN = 0, magN = 0, pN = 0;
    float pressure = NAN, padPressure = 1013.25f, padTempK = 288.15f;
    ekf::Vec3 stillGyroRef = ekf::Vec3::zeros(), stillAccRef = ekf::Vec3::zeros();
    bool stillInit = false;
    uint64_t lastImuUs = 0;
    float maxGyroDps = 0.0f, maxAccelDevG = 0.0f;   // raw motion (computed every sample, as in flight)
    ekf::Vec3 rateSum = ekf::Vec3::zeros(), accAvgSum = ekf::Vec3::zeros();
    uint32_t avgN = 0;
    uint64_t nextRow = 0;
    NavRow row{};
};
static SpeedNav speedNav;   // ~3 kB: static, not on the task stack

static void speedNavEkf(uint32_t t0)
{
    const uint32_t us = time_us_32() - t0;
    g_stats.ekfUs += us;
    if (us > g_stats.ekfMaxUs) g_stats.ekfMaxUs = us;
}

void speedNavStep(const Sample& s, uint8_t fresh, uint64_t now)
{
    SpeedNav& n = speedNav;
    RunStats& st = g_stats;
    const bool imuNew = fresh & FRESH_IMU, magNew = fresh & FRESH_MAG, baroNew = fresh & FRESH_BARO;

    // Sensor values in the filter's (IMU) axes and units, as navReadImu() / navReadMag() give them
    ekf::Vec3 a = ekf::Vec3::zeros(), g = ekf::Vec3::zeros(), m = ekf::Vec3::zeros();
    if (imuNew) {
        a = ekf::vec3(s.imuAx, s.imuAy, s.imuAz) * NavEKF::G;
        g = ekf::vec3(s.imuGx, s.imuGy, s.imuGz) * NavEKF::DEG2RAD;
    }
    if (magNew) {
        const float raw[3] = {s.magX, s.magY, s.magZ};
        for (int i = 0; i < 3; i++) m[i] = MAG_SIGN[i] * raw[MAG_AXIS[i]];
    }
    if (baroNew) n.pressure = s.pressure;

    // ---- Start-up: average NAV_ALIGN_AVG_MS, then start the filter (like the nav task) ----
    if (!n.started) {
        if (n.avgStartUs == 0) n.avgStartUs = now;
        if (imuNew) { n.accSum = n.accSum + a; n.accN++; }
        if (magNew) { n.magSum = n.magSum + m; n.magN++; }
        if (baroNew) { n.pSum += s.pressure; n.tSum += s.baroTemp; n.pN++; }
        if (now - n.avgStartUs < (uint64_t)NAV_ALIGN_AVG_MS * 1000 || n.accN == 0) return;
        n.cfg.padTemperatureK = n.pN ? 273.15f + (float)(n.tSum / n.pN) : 288.15f;
        n.cfg.magDeclinationDeg = MAG_DECLINATION_DEG;
        for (int i = 0; i < 3; i++) {
            n.cfg.rocketAxis[i] = ROCKET_AXIS[i];
            n.cfg.rocketRollRefAxis[i] = ROCKET_ROLL_REF_AXIS[i];
        }
        n.cfg.magFlightHeadingOnly = MAG_FLIGHT_HEADING_ONLY;
        n.padTempK = n.cfg.padTemperatureK;
        n.padPressure = n.pN ? (float)(n.pSum / n.pN) : 1013.25f;
        const ekf::Vec3 magAvg = n.magN ? n.magSum * (1.0f / n.magN) : ekf::Vec3::zeros();
        const uint32_t t0 = time_us_32();
        n.started = n.ekf.begin(n.padPressure, n.accSum * (1.0f / n.accN), magAvg, now, n.cfg);
        speedNavEkf(t0);
        st.navStarted = n.started;
        if (n.started) n.ekf.setInFlight(true);   // flight mode: flight process noise, flight magnetometer path
        if (!n.started) {   // try again with a new average
            n.avgStartUs = now;
            n.accSum = n.magSum = ekf::Vec3::zeros();
            n.pSum = n.tSum = 0.0;
            n.accN = n.magN = n.pN = 0;
        }
        n.nextRow = now;
        return;
    }

    // ---- Feed the filter ----
    if (imuNew) {
        // High-g blend (the pad offset isn't measured here: zero)
        if (HIGHG_ENABLE && g_status.acc && isfinite(s.kxX)) {
            const float raw[3] = {s.kxX, s.kxY, s.kxZ};
            ekf::Vec3 h;
            for (int i = 0; i < 3; i++) h[i] = HIGHG_SIGN[i] * raw[HIGHG_AXIS[i]] * NavEKF::G;
            const float hg = ekf::norm(h) / NavEKF::G;
            float w = (hg - HIGHG_RETURN_G) / (HIGHG_SWITCH_G - HIGHG_RETURN_G);
            w = w < 0.0f ? 0.0f : (w > 1.0f ? 1.0f : w);
            if (w > 0.0f) a = a * (1.0f - w) + h * w;
        }
        const uint32_t t0 = time_us_32();
        n.ekf.imu(now, a, g);
        speedNavEkf(t0);
        st.ekfImu++;
    }
    if (magNew) {
        const uint32_t t0 = time_us_32();
        const ekf::UpdateResult r = n.ekf.magnetometer(now, m);
        speedNavEkf(t0);
        if (r.status != ekf::UpdateStatus::Skipped) st.ekfMag++;   // fused (or tried), not rate-limited
    }
    const float mach = machNumber(n.ekf.speed(), n.ekf.altitude(), n.padTempK);
    const bool baroLocked = mach >= BARO_LOCKOUT_MACH_MIN && mach <= BARO_LOCKOUT_MACH_MAX;
    if (baroNew && !baroLocked) {
        const uint32_t t0 = time_us_32();
        const ekf::UpdateResult r = n.ekf.baroPressure(now, s.pressure);
        speedNavEkf(t0);
        if (r.status != ekf::UpdateStatus::Skipped) st.ekfBaro++;
    }
    const float tK = n.padTempK - 0.0065f * (n.ekf.altitude() > 0.0f ? n.ekf.altitude() : 0.0f);
    const float rho = isfinite(n.pressure) ? n.pressure * 100.0f / (287.05f * tK) : NAN;
    const float qbar = 0.5f * rho * n.ekf.speed() * n.ekf.speed();

    // ---- Per IMU sample: stillness, flight state machine, roll control ----
    if (imuNew) {
        const ekf::Vec3 ac = a - n.ekf.accelBias();
        const ekf::Vec3 w = g - n.ekf.gyroBias();
        FlightInputs in;
        in.accelG = ekf::norm(ac) / NavEKF::G;
        in.axialG = (ac[0] * ROCKET_AXIS[0] + ac[1] * ROCKET_AXIS[1] + ac[2] * ROCKET_AXIS[2]) / NavEKF::G;
        in.gyroDps = ekf::norm(w) * NavEKF::RAD2DEG;
        in.altM = n.ekf.altitude();
        in.vertSpeed = n.ekf.verticalSpeed();
        if (!n.stillInit) {
            n.stillGyroRef = g;
            n.stillAccRef = a;
            n.stillInit = true;
        } else {
            const float motionDps = ekf::norm(g - n.stillGyroRef) * NavEKF::RAD2DEG;
            const float motionG = ekf::norm(a - n.stillAccRef) / NavEKF::G;
            if (motionDps > n.maxGyroDps) n.maxGyroDps = motionDps;
            if (motionG > n.maxAccelDevG) n.maxAccelDevG = motionG;
            float k = (float)(now - n.lastImuUs) * 1e-6f / STILL_REF_TAU_S;
            k = k > 1.0f ? 1.0f : k;
            n.stillGyroRef = n.stillGyroRef + (g - n.stillGyroRef) * k;
            n.stillAccRef = n.stillAccRef + (a - n.stillAccRef) * k;
        }
        n.lastImuUs = now;
        const float rollRateDps = (w[0] * ROCKET_AXIS[0] + w[1] * ROCKET_AXIS[1] + w[2] * ROCKET_AXIS[2]) * NavEKF::RAD2DEG;
        n.rateSum = n.rateSum + w;
        n.accAvgSum = n.accAvgSum + ac;
        n.avgN++;
        n.flight.update(now, in);   // the detectors run (it stays LAUNCHPAD on the bench)
        // Roll control as if coasting (once on the pad first, so it sets its reference)
        n.roll.update(now, n.rollLaunched ? FlightState::Cruising : FlightState::Launchpad, rollRateDps,
                      n.ekf.speed(), qbar);
        n.rollLaunched = true;
    }
    // In flight (boost / coast) there is no pad hold or leveling (those run at NAV_STATIONARY_HZ only
    // on the ground and after apogee): everything above runs on every sample, as here.
    n.ekf.setFreezeBiases(FREEZE_BIASES_IN_FLIGHT);

    // ---- Nav row values at the in-flight log rate (computed like navPublish(), not logged) ----
    if (now >= n.nextRow) {
        n.nextRow += 1'000'000 / NAV_LOG_FLIGHT_HZ;
        if (n.nextRow < now) n.nextRow = now + 1'000'000 / NAV_LOG_FLIGHT_HZ;
        NavRow& r = n.row;
        const float inv = n.avgN ? 1.0f / n.avgN : 0.0f;
        r.p = n.rateSum[0] * inv * NavEKF::RAD2DEG;
        r.q = n.rateSum[1] * inv * NavEKF::RAD2DEG;
        r.r = n.rateSum[2] * inv * NavEKF::RAD2DEG;
        r.ax = n.accAvgSum[0] * inv; r.ay = n.accAvgSum[1] * inv; r.az = n.accAvgSum[2] * inv;
        n.rateSum = n.accAvgSum = ekf::Vec3::zeros();
        n.avgN = 0;
        r.mach = mach;
        r.speed = n.ekf.speed();
        r.qbar = qbar;
        r.tabDeg = n.roll.deflection();
        r.rollAngle = n.roll.rollDeg();
        r.rollCmd = n.roll.rollCmdDeg();
        const ekf::Quat& q = n.ekf.quaternion();
        r.qw = q.w; r.qx = q.x; r.qy = q.y; r.qz = q.z;
        const NavEKF::RocketAngles ang = n.ekf.rocketAngles();
        r.roll = ang.roll; r.pitch = ang.pitch; r.yaw = ang.yaw;
        r.tilt = n.ekf.tilt(); r.tiltAz = n.ekf.tiltAzimuth();
        r.north = n.ekf.north(); r.east = n.ekf.east(); r.alt = n.ekf.altitude();
        const ekf::Vec3& v = n.ekf.velocityNED();
        r.vn = v[0]; r.ve = v[1]; r.vd = v[2];
        r.baroAlt = isfinite(n.pressure) ? n.ekf.altitudeAt(n.pressure) : NAN;
        r.tiltStd = n.ekf.tiltStd(); r.headingStd = n.ekf.headingStd();
        r.altStd = n.ekf.altitudeStd(); r.horizStd = n.ekf.horizontalStd();
        st.navRows++;
        st.lastRoll = r.roll; st.lastPitch = r.pitch; st.lastYaw = r.yaw; st.lastAlt = r.alt; st.lastTilt = r.tilt;
    }
}
