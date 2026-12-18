/**
 * shared.h - Data passed between the boot, sensor and logger tasks.
 */
#pragma once

#include <stdint.h>
#include "rtos.h"

/** One snapshot of the latest value of every sensor. `fresh` marks which ones are new in this snapshot. */
struct Sample {
    uint64_t tUs;            // time since recording started
    uint32_t seq;            // snapshot number (gaps in the CSV = snapshots dropped by the logger)
    uint8_t  fresh;          // FRESH_* bits
    float imuAx, imuAy, imuAz, imuGx, imuGy, imuGz, imuTemp;
    float kxX, kxY, kxZ;
    float magX, magY, magZ;
    float pressure, baroTemp, altitude;
    float tmp117;
    float busV, currentMa, powerMw;
};

enum : uint8_t {
    FRESH_IMU = 1 << 0, FRESH_KX134 = 1 << 1, FRESH_MAG = 1 << 2, FRESH_BARO = 1 << 3,
    FRESH_TMP = 1 << 4, FRESH_INA = 1 << 5,
};

/** Which sensors started successfully (a failed sensor is skipped and its CSV columns stay empty). */
struct SensorStatus { bool imu, acc, mag, baro, temp, pwr, radio; };

/** Counters filled in by the sensor and logger tasks, printed at the end of the run. */
struct RunStats {
    // sensor task
    uint64_t sensorUs = 0;
    uint32_t loops = 0;
    uint32_t imuNew = 0, accNew = 0, magNew = 0, baroNew = 0, tmpNew = 0, inaNew = 0;
    uint32_t produced = 0, dropped = 0;
    uint32_t maxQueued = 0;
    // logger task
    uint64_t loggerUs = 0;
    uint32_t logged = 0;
    uint32_t writeErrors = 0;
    bool fileOk = false;
    // navigation calculations (second speed test, RUN_SPEED_TEST_NAV)
    bool     nav = false;                // this run also did the navigation calculations
    bool     navStarted = false;         // the EKF started (after NAV_ALIGN_AVG_MS of averaging)
    uint64_t navUs = 0;                  // time in the navigation calculations (all of them)
    uint32_t navMaxUs = 0;               // longest for one snapshot
    uint64_t ekfUs = 0;                  // of which inside the EKF
    uint32_t ekfMaxUs = 0;               // longest single EKF call
    uint32_t ekfImu = 0, ekfMag = 0, ekfBaro = 0;   // samples fed to the EKF
    uint32_t navRows = 0;                // nav row values computed (not logged)
    float    lastRoll = 0, lastPitch = 0, lastYaw = 0, lastAlt = 0, lastTilt = 0;   // final estimate
};

/** Event bits set in g_events when each recording task (and the servo sweep) has finished. */
enum : uint32_t { EVT_SENSOR_DONE = 1 << 0, EVT_LOGGER_DONE = 1 << 1, EVT_SERVO_DONE = 1 << 2,
                  EVT_SERVO_TUNE_DONE = 1 << 3 };

extern SensorStatus          g_status;        // written by boot, read by the sensor task
extern RunStats              g_stats;
extern rtos::Queue<Sample>   g_samples;       // sensor task -> logger task
extern rtos::EventGroup      g_events;
extern volatile bool         g_sensorsDone;   // sensor loop finished (logger drains, then stops)
extern char                  g_logName[48];   // CSV file name on the SD card

// ============================================================================
// Navigation (after the speed test)
// ============================================================================
/** Navigation phase, logged in every row. */
enum class NavPhase : uint8_t { Aligning = 1, Navigating = 2 };

/** One navigation CSV row: the EKF state at one instant. */
struct NavRow {
    uint64_t tUs;                    // since navigation started
    uint32_t seq;
    uint8_t  phase, inFlight;
    uint8_t  flightState;            // FlightState (flight_state.h)
    uint8_t  baroLocked;             // 1 = barometer ignored (transonic)
    float    mach;                   // EKF speed / speed of sound
    uint8_t  highG;                  // 1 = the KX134 is more than half of the blended accelerometer
    float    highGAccel;             // KX134 |accel|, g
    // Roll test (roll_test.h) and the data to analyse it
    float    p, q, r;                // body rates (IMU axes, bias-corrected), deg/s, averaged since the previous row
    float    rollRate;               // rate about the rocket's nose axis, deg/s, averaged since the previous row
    float    ax, ay, az;             // specific force (IMU axes, bias-corrected), m/s^2, averaged since the previous row
    float    magX, magY, magZ;       // latest magnetometer reading in IMU axes, gauss, as fed to the EKF
                                     // (hard/soft-iron corrected if cal/mag_cal.txt was loaded)
    float    speed;                  // EKF |velocity|, m/s
    float    pressure;               // latest barometer reading, mbar
    float    qbar;                   // dynamic pressure 1/2 rho V^2, Pa (rho from pressure and ISA temperature)
    float    tabDeg;                 // fin tabs commanded deflection (roll test or roll control; same on every tab), deg from center
    uint16_t tabUs;                  // first roll-test tab (PWM1) commanded pulse width, us
    uint8_t  rollTestStatus;         // RollTest::Status: 0 waiting, 1 running, 2 done, 3 aborted
    uint8_t  rollTestDoublet;        // doublet number while running (1, 2, ...)
    uint8_t  rollCtrlStatus;         // RollControl::Status: 0 waiting, 1 active, 2 done, 3 aborted
    float    rollAngle;              // roll control: gyro-integrated roll since launch, deg (0 = pad orientation)
    float    rollCmd;                // roll control: roll command, deg
    float qw, qx, qy, qz;            // attitude quaternion (IMU body -> NED)
    float roll, pitch, yaw;          // deg
    float tilt, tiltAz;              // deg: rocket axis from vertical, and its compass direction
    float north, east, alt;          // m, relative to the start position
    float vn, ve, vd;                // m/s (NED)
    float baroAlt;                   // m: altitude from the barometer alone, for comparison
    float tiltStd, headingStd, altStd, horizStd;   // 1-sigma
    float bax, bay, baz;             // accel bias, m/s^2
    float bgx, bgy, bgz;             // gyro bias, deg/s
    float ekfLoad;                   // % of core 0 spent inside the EKF since the previous row
    uint32_t ekfMaxUs;               // longest single EKF call since the previous row
    uint32_t imuN, baroN, magN;      // samples fed to the filter so far
    uint32_t dropped;                // rows dropped so far (logger behind)
    float imuTemp, baroTemp;         // ICM45686 and MS5611 die temperatures, deg C (latest readings)
    // The TMP117 board temperature and INA219 power columns are added by the logger (core 1), which
    // reads those I2C chips itself so the nav task never waits on the slow I2C bus
};

extern rtos::Queue<NavRow>*   g_navRows;      // nav task -> logger (created when navigation starts)

/**
 * Navigation calibration snapshot: the nav task fills one after each calibration (power-up
 * alignment, pad re-calibration) and the logger (which owns the SD card) appends it to
 * cal/nav_cal.txt in readable "key = value" form.
 */
struct NavCalRecord {
    uint8_t  kind;                   // 0 = power-up alignment, 1 = pad re-calibration
    uint64_t tUs;                    // since navigation started
    float gyroBiasDps[3];            // IMU axes
    float accelBias[3];              // IMU axes, m/s^2
    float roll, pitch, yaw, tilt, tiltAz;   // deg (rocket angles, as logged)
    float tiltStd, headingStd;       // deg, 1-sigma
    float padPressure;               // mbar (altitude zero)
    float padTempC;                  // used for the barometric altitude and Mach
    float accelAvg[3];               // raw accelerometer average over the still window, m/s^2 (IMU axes)
    float magAvg[3];                 // magnetometer average over the still window, gauss (IMU axes)
    float magRefStrength;            // field strength the EKF uses as its reference, gauss
    bool  magEnabled;
    bool  highGOk;                   // KX134 passed the pad cross-check
    float highGOffset[3];            // KX134 -> ICM45686 offset, m/s^2
    uint32_t stillMs;                // still time the calibration used
};
extern rtos::Queue<NavCalRecord>* g_navCal;   // nav task -> logger
extern volatile bool          g_navFailed;    // the filter could not start (no IMU data)
