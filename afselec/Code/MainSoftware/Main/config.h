/**
 * config.h - Every tunable setting for the flight computer firmware in one place.
 */
#pragma once

#include <stdint.h>
#include "FreeRTOS.h"
#include "roll_params.h"   // measured roll response (written by AFS_Matlab/FinTabSim/afs_fit_roll_test.m)

// ============================================================================
// BOOT TIMELINE: everything that runs at power-up, top to bottom. Switch each step on or off here.
// ============================================================================
// 1. Bench tests, in this order, then a summary table. Each prints only FAIL lines and its result
//    line unless its VERBOSE_ switch is on (then every PASS line and the sample readings too).
constexpr bool RUN_ICM45686_TEST  = true;   constexpr bool VERBOSE_ICM45686_TEST  = false;  // 6-DoF IMU
constexpr bool RUN_KX134_TEST     = true;   constexpr bool VERBOSE_KX134_TEST     = false;  // high-g accelerometer
constexpr bool RUN_MMC5983MA_TEST = true;   constexpr bool VERBOSE_MMC5983MA_TEST = false;  // magnetometer
constexpr bool RUN_MS5611_TEST    = true;   constexpr bool VERBOSE_MS5611_TEST    = false;  // barometer
constexpr bool RUN_TMP117_TEST    = true;   constexpr bool VERBOSE_TMP117_TEST    = false;  // board temperature
constexpr bool RUN_INA219_TEST    = true;   constexpr bool VERBOSE_INA219_TEST    = false;  // voltage / current
constexpr bool RUN_SDCARD_TEST    = true;   constexpr bool VERBOSE_SDCARD_TEST    = false;  // non-destructive: works in a _sdtest folder, then deletes it
constexpr bool RUN_FREERTOS_TEST  = false;  constexpr bool VERBOSE_FREERTOS_TEST  = false;  // both cores, queues, timing
constexpr bool RUN_RFM95W_TEST    = false;   constexpr bool VERBOSE_RFM95W_TEST   = false;  // only if RADIO_ENABLED
constexpr bool RFM95W_TEST_TRANSMIT = false;                                                       // RFM95W test also sends one 2 dBm packet (keep an antenna on)
constexpr bool RUN_EKF_TEST       = false;  constexpr bool VERBOSE_EKF_TEST       = false;  // simulated flight through the EKF (~1 s)

// 2. Every sensor set to its fastest rate; the radio set up (always runs)
constexpr bool     RADIO_ENABLED      = false;   // RFM95W on GPIO 0-3/10/11 (the LEDs are then not driven)

// 2b. Magnetometer hard/soft-iron calibration (mag_cal.h). Turn it on, power up with the rocket fully
//     assembled (battery, servos, everything that will fly), and when the tabs flap left-right:
//     slowly turn the rocket through EVERY orientation (figure-eights, nose up/down/sideways, rolled)
//     for MAG_CAL_MS. Result on the tabs: left-right twice = saved; held left for 2 s = failed (see the
//     serial port). The result is saved to cal/mag_cal.txt and loaded at every boot afterwards, so
//     this only needs redoing when the hardware changes. Turn it back off for flights.
constexpr bool     RUN_MAG_CAL        = false;
constexpr uint32_t MAG_CAL_MS         = 30'000;   // how long to turn the rocket
constexpr uint32_t MAG_CAL_COUNTDOWN_MS = 3000;   // after the start signal, before measuring
constexpr bool     MAG_CAL_LOAD       = true;     // apply cal/mag_cal.txt at boot if it exists
// The fit (mag_fit.h) uses every sample, least squares: an ellipsoid (hard iron + per-axis scale)
// when every axis pointed both ways along the field, otherwise a sphere (hard iron only). Every 5 s
// the serial port shows the coverage so far and which directions are still missing.
constexpr uint32_t MAG_CAL_SAMPLES        = 1500;    // samples kept (spread evenly over MAG_CAL_MS)
constexpr float    MAG_CAL_MIN_COVERAGE   = 50.0f;   // % of 26 directions reached, or it fails
constexpr float    MAG_CAL_MAX_SPREAD_PCT = 5.0f;    // corrected field strength 1-sigma, % of mean, or it fails
// Calibration files on the SD card (plain text, "key = value"):
//   cal/mag_cal.txt  magnetometer hard/soft iron (written by the routine above, read at boot)
//   cal/nav_cal.txt  every navigation calibration (power-up alignment, pad re-calibration) appended:
//                    biases, attitude, pad pressure/temperature, field, offsets
constexpr const char* CAL_DIR      = "cal";
constexpr const char* MAG_CAL_FILE = "cal/mag_cal.txt";
constexpr const char* NAV_CAL_FILE = "cal/nav_cal.txt";

// 3. Speed test: all sensors at full rate logged to <LOG_PREFIX>NNN.csv (see Recording), then a rate report
constexpr bool     RUN_SPEED_TEST     = true;
constexpr uint32_t RECORD_DURATION_MS = 30'000;   // how long it records
// 3b. The speed test again (same length, the next <LOG_PREFIX>NNN.csv), with the navigation task's
//     calculations also running on core 0 on every sample, as in flight (boost/coast): EKF in flight
//     mode with biases frozen (IMU, magnetometer, barometer), high-g blend, Mach lockout, flight state
//     machine, raw stillness, the roll control law (always active here) and the nav row values at
//     NAV_LOG_FLIGHT_HZ. No pad hold (in flight nothing is limited to NAV_STATIONARY_HZ).
//     Nothing is moved (no servo writes). As in flight, the SD card gets one row per 1/NAV_LOG_FLIGHT_HZ
//     (the latest raw readings) and core 1 reads the TMP117 at NAV_TEMP_HZ and the INA219 at NAV_POWER_HZ into every row.
//     The report adds the navigation load, next to the first run.
constexpr bool     RUN_SPEED_TEST_NAV = true;

// 4. Servo sweep: PWM1-PWM8 swept +-SERVO_SWEEP_DEG around their centers
constexpr bool     RUN_SERVO_SWEEP    = false;
constexpr uint32_t SERVO_SWEEP_MS     = 5'000;   // how long it sweeps

// 5. Servo tuning console on the serial port (waits until "Done." is sent)
constexpr bool     RUN_SERVO_TUNE     = false;

// 5b. Wait before navigation starts (0 = start right away), e.g. time to finish setting the rocket
//     on the rail after the sweep: alignment needs it still. The servos are released while waiting.
constexpr uint32_t NAV_START_DELAY_MS = 5'000;   

// 6. Navigation, forever: alignment (keep still), then LAUNCHPAD -> ... -> LANDED, logged to
//    flights/nav_NNN.csv. Options while it runs:
constexpr bool     ROLL_TEST_ENABLE        = false;   // fin tab doublets during coast (see Roll test)
constexpr bool     ROLL_CTRL_ENABLE        = false;   // roll hold on the fin tabs (see Roll control); not with ROLL_TEST_ENABLE
constexpr bool     TELEMETRY_ENABLED       = false;   // RFM95W downlink of the EKF state, as fast as the radio allows (ground station: Code/GroundStation)
constexpr bool     NAV_SERIAL_STATE_CMD    = true;  // bench only, OFF for flight: "state" on serial = next flight state
constexpr bool     NAV_SERIAL_STATE_MANUAL = true;  // bench only, OFF for flight: also pause the automatic detectors

// ============================================================================
// Sensors
// ============================================================================
// INA219 shunt resistor and maximum expected current
constexpr float INA219_SHUNT_OHMS = 0.002f;
constexpr float INA219_MAX_AMPS   = 3.2f;

// SPI clocks for the speed test (datasheet maximums; lower them if reads start failing)
constexpr uint32_t IMU_SPI_HZ  = 24'000'000;   // ICM45686:  24 MHz max
constexpr uint32_t ACC_SPI_HZ  = 10'000'000;   // KX134:     10 MHz max
constexpr uint32_t MAG_SPI_HZ  = 10'000'000;   // MMC5983MA: 10 MHz max
constexpr uint32_t BARO_SPI_HZ = 20'000'000;   // MS5611:    20 MHz max

// The I2C sensors are slow to poll (~100 us per transaction at 400 kHz), so they are only checked
// this often, to leave the loop free for the fast SPI sensors
constexpr uint32_t INA219_POLL_US  = 500;    // INA219 converts every ~1.06 ms (12-bit shunt + bus)
constexpr uint32_t TMP117_POLL_US  = 4000;   // TMP117 converts every 15.5 ms (no averaging)
constexpr uint8_t  BARO_TEMP_EVERY = 10;     // MS5611: one temperature conversion per 10 pressure ones

// ============================================================================
// Recording
// ============================================================================
constexpr uint32_t SAMPLE_QUEUE_LEN   = 512;     // snapshots buffered between the sensor and logger tasks

// Speed test logs: each run gets a new file (speedTestLog/log_000.csv, log_001.csv, ...), so nothing is overwritten
constexpr const char* LOG_PREFIX = "speedTestLog/log_";
constexpr const char* LOG_SUFFIX = ".csv";

// ============================================================================
// Servos (PWM1-PWM8): swept +-SERVO_SWEEP_DEG around each center before navigation starts
// ============================================================================
constexpr uint32_t SERVO_TUNE_IDLE_MS  = 300;     // a typed line also ends after this long with no characters
constexpr float    SERVO_SWEEP_DEG     = 10.0f;   // sweep is center - this .. center + this
constexpr uint32_t SERVO_SWEEP_HALF_MS = 1000;    // time to go from one end of the sweep to the other
constexpr uint32_t SERVO_UPDATE_MS     = 20;      // pulse width update period (one 50 Hz frame)
constexpr uint32_t SERVO_PWM_HZ        = 50;

// Servo power during navigation: when navigation starts every servo is driven to its center for
// SERVO_PAD_CENTER_MS, then released (PWM pulses stopped, so it stops drawing holding current) for
// the time on the pad. At launch every servo is driven to center again and held there for the
// whole flight (the roll test moves ROLL_TEST_SERVOS during coast). After landing they are
// released again if SERVO_RELEASE_AFTER_LANDING.
constexpr bool     SERVO_RELEASE_ON_PAD        = true;
constexpr uint32_t SERVO_PAD_CENTER_MS         = 2000;   // time to reach center before releasing
constexpr bool     SERVO_RELEASE_AFTER_LANDING = true;

// Ready signals on the fin tabs (ROLL_TEST_SERVOS, pad_indicator.h), each once per power-up, on the pad:
//   1. when nav lock (|pitch| and |yaw| < NAV_LOCK_DEG, the blue LED) has held for SERVO_INDICATE_LOCK_MS:
//      left 1 s, right 1 s                                           = good nav lock
//   2. then, whenever pad hold is holding (PAD_HOLD on, rocket still for 0.5 s; it waits as long as
//      it takes, straight after 1 if it already is): left 1 s, right 1 s again   = pad hold too
//   3. then (PAD_RECAL_ENABLE) the navigation calibration is re-run on the rail (see below); when it
//      is done: left, right, left, right                             = re-calibrated
// After each: back to center (and released, if SERVO_RELEASE_ON_PAD). No movement = no lock yet;
// one left-right only = locked, but the rocket isn't still enough for pad hold. Stops at launch.
constexpr bool     SERVO_INDICATE_ENABLE       = true;
constexpr float    SERVO_INDICATE_DEG          = 10.0f;  // left = -this, right = +this
constexpr uint32_t SERVO_INDICATE_STEP_MS      = 1000;   // each left / right
constexpr uint32_t SERVO_INDICATE_GAP_MS       = 500;    // centered between the two signals, and at the end
constexpr uint32_t SERVO_INDICATE_LOCK_MS      = 1000;   // nav lock must hold this long first

// Pad re-calibration: after the pad hold signal, with the rocket standing still on the rail, the
// navigation calibration is run again from scratch, like at power-up: the sensors are averaged for
// NAV_ALIGN_AVG_MS of stillness, the filter is restarted from them (tilt from gravity, heading from
// the magnetometer, altitude zero = pressure now), then it must hold still for NAV_ALIGN_MS while
// pad hold learns the biases. Moving restarts the step it's in. Then signal 3, and a block is added
// to cal/nav_cal.txt. If it launches first, the re-calibration is simply dropped.
constexpr bool     PAD_RECAL_ENABLE            = true;

// Biases frozen in flight: from launch until landed, no measurement may change the accel or gyro
// bias, which keep the values learned on the pad. Nothing measures them well in flight, and a
// disturbed sensor (magnetometer, accelerometer under the chute) would otherwise be "explained" as a
// bias change. Pad hold and the landed hold still learn them on the ground.
constexpr bool     FREEZE_BIASES_IN_FLIGHT     = true;

// Pulse width per degree: 1100-1900 us = 90 deg on our servos.
constexpr float    SERVO_US_PER_DEG    = 800.0f / 90.0f;

// Absolute limits: no servo is ever commanded outside these, whatever its center
constexpr uint32_t SERVO_MIN_US        = 1000;
constexpr uint32_t SERVO_MAX_US        = 2000;

// Each servo's own limits: its center +- SERVO_LIMIT_DEG (and inside the absolute limits above)
constexpr float    SERVO_LIMIT_DEG     = 30.0f;

// Center (neutral) pulse width of each servo, PWM1..PWM8 (PWM1-4 trimmed; PWM5-8 unused, left at 1500)
constexpr int      SERVO_COUNT = 8;
constexpr uint32_t SERVO_CENTER_US[SERVO_COUNT] = {
    1490,   // PWM1
    1535,   // PWM2
    1445,   // PWM3
    1510,   // PWM4
    1500,   // PWM5
    1500,   // PWM6
    1500,   // PWM7
    1500,   // PWM8
};

// Per-servo limits from the above (center +- SERVO_LIMIT_DEG, clipped to SERVO_MIN_US..SERVO_MAX_US)
constexpr uint32_t SERVO_LIMIT_US = (uint32_t)(SERVO_LIMIT_DEG * SERVO_US_PER_DEG + 0.5f);
constexpr uint32_t servoMinUs(int i) {
    return SERVO_CENTER_US[i] > SERVO_MIN_US + SERVO_LIMIT_US ? SERVO_CENTER_US[i] - SERVO_LIMIT_US : SERVO_MIN_US;
}
constexpr uint32_t servoMaxUs(int i) {
    return SERVO_CENTER_US[i] + SERVO_LIMIT_US < SERVO_MAX_US ? SERVO_CENTER_US[i] + SERVO_LIMIT_US : SERVO_MAX_US;
}

// ============================================================================
// Indicator LEDs (GPIO 0 blue, 1 red, 2 yellow, 3 green): all off by default
//   green = every enabled boot test passed and every sensor started
//   blue  = nav lock: navigating, with |pitch| and |yaw| both < NAV_LOCK_DEG
// ============================================================================
constexpr int      LED_COUNT       = 4;
constexpr bool     LED_ACTIVE_HIGH = true;   // true = GPIO high turns the LED on
constexpr float    NAV_LOCK_DEG    = 10.0f;

// ============================================================================
// RFM95W LoRa radio (external, pins in include/board_pins.h; RADIO_ENABLED and its test are at the top)
//   GPIO 0-3 are shared with the indicator LEDs: while RADIO_ENABLED the LEDs are not driven.
//   GPIO 10/11 (DIO0/RST) are shared with the external I2C connector, which is then unusable.
// ============================================================================
constexpr uint32_t RADIO_SPI_HZ         = 8'000'000;     // 10 MHz max
constexpr uint32_t RADIO_FREQ_HZ        = 915'000'000;   // 902-928 MHz (US) or 863-870 MHz (EU)
constexpr int      RADIO_TX_DBM         = 17;            // 2..17, or 20 (max 1% duty cycle)
// Packet rate vs. range for the 43-byte telemetry packet (4/5, 8-symbol preamble, CRC on):
//   SF7  500 kHz  ~22 ms  ~46 /s   shortest range       SF7  125 kHz  ~87 ms  ~11 /s
//   SF7  250 kHz  ~44 ms  ~23 /s   (default)            SF9  125 kHz ~288 ms  ~3.5 /s  longest range of these
// Each SF step up roughly doubles the time on air and adds ~2.5 dB of link margin; halving the
// bandwidth does the same. The ground station (GroundStation/config.h) must use the same values.
constexpr uint8_t  RADIO_SF             = 7;             // spreading factor 7..12: higher = longer range, slower
constexpr uint32_t RADIO_BANDWIDTH_HZ   = 250'000;       // 7800, 10400, 15600, 20800, 31250, 41700, 62500, 125000, 250000, 500000
constexpr uint8_t  RADIO_CODING_RATE    = 5;             // 4/5 .. 4/8
constexpr uint16_t RADIO_PREAMBLE       = 8;             // symbols
constexpr uint8_t  RADIO_SYNC_WORD      = 0x12;          // must match the ground station
constexpr bool     RADIO_CRC            = true;

// ============================================================================
// Navigation (runs forever, after the speed test if it is on)
// ============================================================================
// Alignment: the board must be still. Sensors are averaged for NAV_ALIGN_AVG_MS, the filter starts
// (tilt from gravity, heading from the magnetometer), then stationary() updates run until
// NAV_ALIGN_MS to learn the gyro biases. Navigation then runs forever.
constexpr uint32_t NAV_ALIGN_AVG_MS  = 500;
constexpr uint32_t NAV_ALIGN_MS      = 5000;
constexpr uint32_t NAV_STATIONARY_HZ = 100;

// true:  switch to flight mode as soon as alignment ends (flight process noise, 3D magnetometer).
//        Use this for bench tests where the board is moved by hand.
// false: stay in pad mode until NavEKF detects launch (> 2 g upward). Use this for real flights.
constexpr bool NAV_FLIGHT_MODE_AFTER_ALIGN = false;

// Stillness (alignment, pad hold, leveling, landed hold) is judged from the RAW gyro and
// accelerometer: how far each reading is from its own recent average (time constant
// STILL_REF_TAU_S), never from the filter's bias estimates. So a wrong bias estimate can't make a
// still rocket look like it's moving and lock pad hold out of fixing it. A slow tilt (e.g. raising
// the rail) still shows: the accelerometer lags its average. Alignment restarts if it moves.
constexpr float STILL_REF_TAU_S = 2.0f;

// Magnetometer in flight: true = heading only (it can't tilt the estimate, so a disturbed or
// uncalibrated field can't leak gravity into the horizontal velocity); false = full 3D direction.
// Either way it never changes the gyro bias. On the pad it is always heading only.
constexpr bool  MAG_FLIGHT_HEADING_ONLY = true;

// Pad hold: after alignment, while the flight state is LAUNCHPAD, the filter is told the rocket is
// not moving (zero velocity, zero rotation, horizontal position = pad), so small sensor offsets and
// noise don't make it drift. Each NAV_STATIONARY_HZ tick is only applied if the IMU really was
// still since the last one (rotation and |accel| - 1 g below the limits), so handling the rocket
// isn't absorbed as gyro bias. The altitude reference also follows slow weather pressure changes,
// so the altitude stays near 0 on the pad.
constexpr bool  PAD_HOLD              = true;
constexpr float PAD_STILL_GYRO_DPS    = 10.0f;    // max raw gyro change from its recent average counted as still
constexpr float PAD_STILL_ACCEL_G     = 0.1f;   // max raw accel change from its recent average counted as still
constexpr float PAD_HOLD_POS_STD_M    = 0.05f;   // how tightly the horizontal position is held at 0
constexpr float PAD_PRESSURE_TAU_S    = 20.0f;   // time constant of the pad pressure (altitude zero) follower
// Pad hold also holds the rocket's tilt (which way the nose leans: logged pitch_deg / yaw_deg); roll
// is left free. The flight starts from this tilt, so an error here becomes x/y drift in flight.
//   PAD_HOLD_TILT_FROM_GRAVITY = true:  the tilt is measured: on every pad hold tick the averaged
//       accelerometer is taken as "straight up" (gravity), so whatever the rail angle is, the filter
//       starts from it. Nothing to set. (Accurate to ~0.1 deg per 2 mg of horizontal accel bias.)
//   PAD_HOLD_TILT_FROM_GRAVITY = false: the tilt is held at PAD_HOLD_PITCH_DEG / PAD_HOLD_YAW_DEG,
//       which must then match the rail's lean (yaw = toward north, pitch = toward east).
// PAD_HOLD_TILT_STD_DEG = how tightly (per tick).
constexpr bool  PAD_HOLD_TILT              = true;
constexpr bool  PAD_HOLD_TILT_FROM_GRAVITY = true;
constexpr float PAD_HOLD_PITCH_DEG         = 0.0f;   // only if !PAD_HOLD_TILT_FROM_GRAVITY
constexpr float PAD_HOLD_YAW_DEG           = 0.0f;   // only if !PAD_HOLD_TILT_FROM_GRAVITY
constexpr float PAD_HOLD_TILT_STD_DEG      = 0.5f;

// After apogee (DESCENT and LANDED), nothing measures horizontal motion, so any tilt error makes
// gravity leak sideways and the horizontal velocity grows without limit. Two fixes:
//   Leveling: when the IMU is still (or in a steady descent) the accelerometer only measures
//             gravity, so its direction is fed to the EKF as "this way is up" (corrects tilt, so the
//             leak stops), NAV_STATIONARY_HZ times a second. Graded, not on/off: full weight
//             (LEVEL_STD_DEG) within the stillness limits, and less the more it moves:
//             std = LEVEL_STD_DEG * (1 + m^2), m = motion / limit (at 2x the limit: 1/25 weight).
//             A swinging rocket's accelerometer points along the shock cord, so it gets little weight.
//   Velocity prior: a weak "horizontal velocity is about 0", loose in descent (wind drift is real)
//             and tighter after landing. Pulls built-up velocity back to 0. Applied smoothly at
//             every tick, carrying as much information as one update of this std HVEL_PRIOR_HZ
//             times a second.
constexpr bool     LEVEL_WHEN_STILL      = true;
constexpr float    LEVEL_STILL_GYRO_DPS  = 5.0f;    // rotation rate where the weight starts to drop
constexpr float    LEVEL_STILL_ACCEL_G   = 0.1f;   // | |accel| - 1 g | where the weight starts to drop
constexpr float    LEVEL_STD_DEG         = 2.0f;    // 1-sigma of each leveling update when still
constexpr float    LEVEL_MOTION_TAU_S    = 1.0f;    // motion is remembered (fading) this long, so a
                                                    // swing keeps the weight low for its whole cycle
constexpr bool     HVEL_PRIOR            = true;
constexpr float    HVEL_DESCENT_STD_MPS  = 10.0f;   // 1-sigma in DESCENT (covers wind drift)
constexpr float    HVEL_LANDED_STD_MPS   = 1.0f;    // 1-sigma in LANDED
constexpr uint32_t HVEL_PRIOR_HZ         = 1;
// Landed hold: once LANDED, every NAV_STATIONARY_HZ tick tells the EKF the rocket is not moving
// (velocity 0 in all axes) and not rotating (re-learns the gyro bias, so heading and roll stop
// drifting). The rotation part is graded by recent motion like leveling (std x (1 + m^2)), so
// tumbling or bouncing right after touchdown isn't taken as gyro bias. Replaces the velocity
// prior after landing (HVEL_LANDED_STD_MPS is only used when this is off).
constexpr bool     LANDED_HOLD              = true;
constexpr float    LANDED_HOLD_VEL_STD_MPS  = 0.05f;   // 1-sigma of "velocity is 0"
constexpr float    LANDED_HOLD_RATE_STD_DPS = 0.1f;    // 1-sigma of "rotation is 0" when still

// Log rate (the filter always runs at the full IMU rate, and every sensor stays at its maximum rate):
//   LAUNCHPAD, LANDED and alignment: NAV_LOG_IDLE_HZ
//   POWERED_ASCENT, CRUISING, DESCENT: NAV_LOG_FLIGHT_HZ (raise it until the "dropped" count starts
//   growing in flight-rate bench tests; the SD card and CSV formatting on core 1 set the limit)
// A row is also logged the moment the state changes.
constexpr uint32_t    NAV_LOG_IDLE_HZ      = 10;
constexpr uint32_t    NAV_LOG_FLIGHT_HZ    = 500;
constexpr uint32_t    NAV_QUEUE_LEN        = 128;             // rows buffered for the logger (0.25 s at 500 Hz)
// TMP117 board temperature and INA219 voltage/current/power are read by the logger task (core 1)
// at these rates and written with every row (the latest values). The IMU and barometer
// temperatures come with their sensors' readings.
constexpr uint32_t    NAV_TEMP_HZ          = 50;    // TMP117: a new conversion every 15.5 ms (max ~64 Hz)
constexpr uint32_t    NAV_POWER_HZ         = 200;   // INA219: a new conversion every ~1.06 ms (max ~940 Hz)
constexpr uint32_t    NAV_STATUS_PERIOD_MS = 2'000;          // one status line on the serial port this often (0 = never)
constexpr const char* NAV_LOG_PREFIX       = "flights/nav_";  // flights/nav_000.csv, nav_001.csv, ...

// ============================================================================
// Flight state machine (flight_state.h): LAUNCHPAD -> POWERED_ASCENT -> CRUISING -> DESCENT -> LANDED
// Runs on every IMU sample once alignment is done. "Hold" = condition must stay true this long.
// ============================================================================
constexpr float    LAUNCH_ACCEL_G        = 3.0f;    // launch: |specific force| above this ...
constexpr uint32_t LAUNCH_HOLD_MS        = 50;      // ... for this long
constexpr float    LAUNCH_BACKUP_ALT_M   = 30.0f;   // backup launch: above this altitude ...
constexpr float    LAUNCH_BACKUP_VS_MPS  = 15.0f;   // ... and climbing faster than this ...
constexpr uint32_t LAUNCH_BACKUP_HOLD_MS = 250;     // ... for this long
constexpr float    BURNOUT_AXIAL_G       = 0.5f;    // burnout: thrust along the nose below this ...
constexpr uint32_t BURNOUT_HOLD_MS       = 100;     // ... for this long
constexpr uint32_t MIN_BURN_MS           = 300;     // no burnout earlier than this after launch
constexpr uint32_t APOGEE_HOLD_MS        = 300;     // apogee: EKF vertical speed < 0 for this long ...
constexpr float    APOGEE_ALT_DROP_M     = 10.0f;   // ... or altitude this far below the maximum
constexpr uint32_t MIN_COAST_MS          = 1000;    // no apogee earlier than this after burnout
// Landed = (settled) OR (impact):
//   settled: |vertical speed|, |specific force| - 1 g and rotation all below their limits, held for LANDED_HOLD_MS
//   impact:  |specific force| above LANDED_IMPACT_G for LANDED_IMPACT_HOLD_MS, no sooner than
//            LANDED_IMPACT_AFTER_MS after apogee (so the parachute opening shock doesn't count).
//            With a dual-deploy (main opened low), make LANDED_IMPACT_AFTER_MS longer than the time
//            from apogee to main deployment.
constexpr float    LANDED_VS_MPS         = 1.0f;    // settled: |vertical speed| below this,
constexpr float    LANDED_ACCEL_TOL_G    = 0.2f;    //   |specific force| within 1 g +- this,
constexpr float    LANDED_GYRO_DPS       = 20.0f;   //   rotation below this,
constexpr uint32_t LANDED_HOLD_MS        = 3000;    //   all for this long
constexpr float    LANDED_IMPACT_G       = 4.0f;    // impact: |specific force| above this ...
constexpr uint32_t LANDED_IMPACT_HOLD_MS = 5;       //   ... for this long ...
constexpr uint32_t LANDED_IMPACT_AFTER_MS = 20'000; //   ... at least this long after apogee (DESCENT)

// High-g blend: the ICM45686 accelerometer clips at +-16 g, so the KX134 (+-64 g) takes over
// gradually as the KX134's |accel| rises: the ICM45686 alone below HIGHG_RETURN_G, the KX134 alone
// above HIGHG_SWITCH_G, and a linear mix in between, so the EKF never sees a step when the source
// changes. The gyro always comes from the ICM45686. On the pad both are averaged together: the KX134 gets the ICM45686's offset, and if
// they differ by more than HIGHG_PAD_MAX_DIFF_G the takeover is disabled (axis mapping wrong).
constexpr bool  HIGHG_ENABLE         = true;
constexpr float HIGHG_SWITCH_G       = 15.0f;   // KX134 alone above this
constexpr float HIGHG_RETURN_G       = 13.0f;   // ICM45686 alone below this
constexpr float HIGHG_PAD_MAX_DIFF_G = 0.25f;
// KX134 axes -> IMU (ICM45686) axes, like MAG_AXIS / MAG_SIGN below:  imu_i = HIGHG_SIGN[i] * kx[HIGHG_AXIS[i]]
//   KX134:    +x toward the nose (top of the board), +y left, +z out of the board
//   ICM45686: +x right, +y toward the nose, +z out of the board
//   imu_x = -kx_y, imu_y = kx_x, imu_z = kx_z   (both right-handed)
constexpr int   HIGHG_AXIS[3] = {1, 0, 2};
constexpr float HIGHG_SIGN[3] = {-1.0f, 1.0f, 1.0f};

// Serial state command (bench testing): during navigation, sending "state" on the serial port moves
// the flight state machine to the next state (LAUNCHPAD -> POWERED_ASCENT -> CRUISING -> DESCENT ->
// LANDED). Ignored while aligning. Turn both OFF for flight. (Both switches are at the top of this file.)
//   NAV_SERIAL_STATE_MANUAL = true:  the automatic detectors are paused, so the state only changes
//                                    on "state" (otherwise e.g. a still board in CRUISING "reaches
//                                    apogee" ~1.3 s later)
//   NAV_SERIAL_STATE_MANUAL = false: "state" and the automatic detectors both work

// Roll test (roll_test.h): open-loop doublets on the fin tabs during coast, to measure roll
// acceleration vs. tab deflection at different speeds. Every servo in ROLL_TEST_SERVOS gets the
// same angle (the same angle on each tab rolls the same way); any other servo stays centered.
// The tabs are very effective: at a held tab angle the roll rate settles at about
// ROLL_FIT_RATE_PER_DEG_PER_MPS * V per degree (measured on Flight 2: 2.61, ~215 deg/s per degree
// at 83 m/s; the sim prior was 3.6). So each doublet's amplitude is chosen for a target roll rate
// at the speed when it starts:
//     amp = ROLL_TEST_RATES_DPS[k] / (|ROLL_FIT_RATE_PER_DEG_PER_MPS| * V), within MIN..MAX_DEG
// After a fitted flight roll_params.h holds the measured value, so the next test aims better.
// Timeline (83 m/s at burnout, ~6 s coast): starts 0.3 s after burnout, one doublet per second
// (+amp 0.3 s, -amp 0.3 s, center 0.4 s), target rates 180/360 deg/s in turn (amp 1 deg, the
// minimum, and ~1.7 deg at 83 m/s, up to ~4-8 deg at 17 m/s), ends when the climb rate drops below
// ROLL_TEST_STOP_VS_MPS (10 m/s) or ROLL_TEST_MAX_MS after burnout -> about 5-6 doublets.
// ROLL_TEST_ENABLE is at the top of this file.
constexpr int      ROLL_TEST_SERVOS[]       = {0, 1, 2, 3};   // servo indices: 0..3 = PWM1..PWM4 (fin tabs)
constexpr uint32_t ROLL_TEST_START_MS       = 300;      // wait after burnout
constexpr uint32_t ROLL_TEST_STEP_MS        = 300;      // each half of a doublet (+amp, then -amp)
constexpr uint32_t ROLL_TEST_REST_MS        = 400;      // centered between doublets
constexpr float    ROLL_TEST_RATES_DPS[]    = {180.0f, 360.0f};   // target roll rate of each doublet, used in turn
constexpr float    ROLL_TEST_MIN_DEG        = 1.0f;     // smallest amplitude (servo: 0.11 deg per us; smaller is lost in deadband)
constexpr float    ROLL_TEST_MAX_DEG        = 8.0f;     // largest amplitude
constexpr float    ROLL_TEST_SPEED_FLOOR_MPS = 10.0f;   // speed used for the amplitude never goes below this (bench: board at rest)
constexpr float    ROLL_TEST_STOP_VS_MPS    = 10.0f;    // end (tab centered) below this climb rate, before apogee
constexpr uint32_t ROLL_TEST_MAX_MS         = 6500;     // end at the latest this long after burnout
constexpr float    ROLL_TEST_ABORT_DPS      = 480.0f;   // end for good if |roll rate| stays above this ...
constexpr uint32_t ROLL_TEST_ABORT_HOLD_MS  = 50;       // ... for this long (a single gyro spike doesn't count)

// Roll control (roll_control.h): holds the rocket's roll angle at 0 = its orientation on the pad,
// with the fin tabs (every servo in ROLL_TEST_SERVOS gets the same angle). Roll angle = the
// bias-corrected roll gyro integrated from launch. Control law, ROLL_CTRL_HZ times a second:
//     roll_cmd moves toward the target at <= CMD_SLEW_DPS, speeding up/braking at <= CMD_ACCEL_DPS2
//     p     = mean measured roll rate since the last update
//     kv    = ROLL_FIT_RATE_PER_DEG_PER_MPS * V         (roll rate per degree of tab at this speed)
//     a     = ROLL_FIT_B_P * qbar / V                   (1/tau: how fast the roll rate follows the tab)
//     roll', p' = roll, p predicted PREDICT_MS ahead    (the tab commands still in the servo path, run
//                 through dp/dt = a*(kv*(tab - ROLL_FIT_TRIM_DEG) - p))
//     e     = wrap(roll_cmd - roll')                    (shortest way, -180..180 deg)
//     p_cmd = d(roll_cmd)/dt + RATE_TAU_S*d2(roll_cmd)/dt2 + KP*e   (wanted roll rate, limited to RATE_MAX)
//     G     = 1/(a*RATE_TAU_S) - 1, within 0..RATE_GAIN_MAX         (roll-rate feedback gain)
//     I    += KI*e*dt / kv                              (integral, in tab degrees, limited to I_MAX)
//     tab   = (p_cmd + G*(p_cmd - p'))/kv + ROLL_FIT_TRIM_DEG + I  (limited to DEF_MAX)
// The measured roll rate lags the tab by tau (~0.25 s at burnout, ~1 s near apogee on Flight 2,
// plus ~40 ms of servo delay); the rate feedback makes it follow in RATE_TAU_S at every speed, and
// the prediction takes the servo delay out of the loop.
// Tuned in the 6DOF with the firmware code (AFS_Matlab/FinTabSim, calibrated to Flight 2): hold 0
// ~1.2 deg RMS; each 90 deg move of the program overshoots ~3 deg (~10 without the move shaping and
// the prediction). Hold 0 stays within ~4 deg, nothing aborts, with the tabs 0.5-2x, the roll
// damping 0.5-2x or the inertia 2x of the fit, or the servo delay 25-70 ms.
// The 1/V schedule comes straight from the fitted roll response (roll_params.h), so the same gains
// work at every speed. roll_cmd moves toward its target at no more than CMD_SLEW_DPS.
// ROLL_CTRL_ENABLE is at the top of this file. Needs a measured roll_params.h (ROLL_FIT_MEASURED),
// because the prior doesn't know which way a positive tab rolls the rocket.
constexpr bool     ROLL_CTRL_ALLOW_PRIOR      = false;   // bench only: allow building with the unmeasured prior
constexpr uint32_t ROLL_CTRL_HZ               = 100;     // control updates per second (servo frames are 50 Hz)
constexpr float    ROLL_CTRL_KP               = 8.0f;    // 1/s: deg/s of roll rate per deg of roll error
constexpr float    ROLL_CTRL_KI               = 1.0f;    // 1/s^2
constexpr float    ROLL_CTRL_RATE_TAU_S       = 0.10f;   // s: roll-rate response the rate feedback aims for (0 = no rate feedback)
constexpr float    ROLL_CTRL_RATE_GAIN_MAX    = 10.0f;   // limit of the rate feedback gain G (low speed: tau is long)
constexpr float    ROLL_CTRL_I_MAX_DEG        = 2.0f;    // integral term limit, deg of tab
constexpr float    ROLL_CTRL_RATE_MAX_DPS     = 200.0f;  // wanted roll rate limit
constexpr float    ROLL_CTRL_CMD_SLEW_DPS     = 180.0f;  // roll command moves toward its target at most this fast
constexpr float    ROLL_CTRL_CMD_ACCEL_DPS2   = 720.0f;  // ... and speeds up / brakes at most this hard, deg/s^2 (0 = off)
constexpr float    ROLL_CTRL_PREDICT_MS       = ROLL_FIT_SERVO_DELAY_MS;   // servo delay predicted across, ms (0 = off)
constexpr float    ROLL_CTRL_DEF_MAX_DEG      = 10.0f;   // tab angle limit (inside SERVO_LIMIT_DEG)
constexpr float    ROLL_CTRL_SPEED_FLOOR_MPS  = 15.0f;   // speed used in the 1/V schedule never goes below this
constexpr float    ROLL_CTRL_QBAR_MIN_PA      = 150.0f;  // below this dynamic pressure (~16 m/s) the tabs are centered
constexpr uint32_t ROLL_CTRL_START_MS         = 0;       // after launch is detected, before it may start (the qbar check
                                                         // above already holds it until ~16 m/s, just after rail exit)
constexpr bool     ROLL_CTRL_IN_BOOST         = true;    // false: start at burnout instead
constexpr float    ROLL_CTRL_ABORT_DPS        = 450.0f;  // |roll rate| above this (normal: < ~250 with the program) ...
constexpr float    ROLL_CTRL_ABORT_ERR_DEG    = 60.0f;   // ... or |roll error| above this (normal: < ~25) ...
constexpr uint32_t ROLL_CTRL_ABORT_HOLD_MS    = 200;     // ... for this long: tabs centered for good (e.g. wrong sign)
constexpr float    ROLL_CTRL_BENCH_SPEED_MPS  = 40.0f;   // bench mode (NAV_SERIAL_STATE_CMD + _MANUAL): speed assumed, qbar check skipped
// Roll program: the roll target vs. time since launch. Off = hold 0 the whole flight.
// Default: hold 0, roll to 90 deg at 2.0 s, back to 0 at 3.5 s (each move takes 0.5 s at 180 deg/s).
constexpr bool     ROLL_PROGRAM_ENABLE        = false;
constexpr uint32_t ROLL_PROGRAM_T_MS[]        = {0, 2000, 3500};   // step times after launch, increasing
constexpr float    ROLL_PROGRAM_DEG[]         = {0.0f, 90.0f, 0.0f};   // roll target from each step time on

// Transonic barometer lockout: the static-pressure port reads wrong near Mach 1 (shock waves), so
// the barometer is not fed to the EKF while the EKF's Mach number is in this range.
constexpr float BARO_LOCKOUT_MACH_MIN = 0.9f;
constexpr float BARO_LOCKOUT_MACH_MAX = 1.1f;

// Serial plotter output: altitude (z = up, m) and orientation (roll, pitch, yaw, deg), one line
// NAV_PLOT_HZ times per second (0 = off). While it is on, the status line
// above is not printed, so the plotter only ever sees data lines.
//   NAV_PLOT_TELEPLOT = false: "x:1.23,y:4.56,..."  (Arduino IDE 2 Serial Plotter, VS Code Serial Monitor/Plotter)
//   NAV_PLOT_TELEPLOT = true:  ">x:1.23" one per line (Teleplot VS Code extension; each value gets its own chart)
constexpr uint32_t NAV_PLOT_HZ       = 0;
constexpr bool     NAV_PLOT_TELEPLOT = false;

// Board geometry. The filter works in the ICM45686's axes:
//   ICM45686:  +x right, +y toward the nose (top of the board), +z out of the board
//   MMC5983MA: +x toward the tail (-x toward the nose), +y right, +z out of the board
// MAG_AXIS[i] / MAG_SIGN[i] say which magnetometer axis (and sign) lies along IMU axis i:
//   imu_x = mag_y, imu_y = -mag_x, imu_z = mag_z
// (The MMC5983MA is right-handed, so with -x up and +y right its +z must point out of the board.
//  Check: lying flat face-up in the northern hemisphere, the raw mag z reading should be negative.)
constexpr int   MAG_AXIS[3]    = {1, 0, 2};
constexpr float MAG_SIGN[3]    = {1.0f, -1.0f, 1.0f};
constexpr float ROCKET_AXIS[3] = {0.0f, 1.0f, 0.0f};   // nose direction in IMU axes (+y, used for tilt)

// Logged/plotted roll, pitch and yaw are the ROCKET's angles, all 0 with the nose straight up and the
// board's right edge (this axis) facing north:
//   yaw   = nose tilt toward north, pitch = nose tilt toward east (both small near vertical),
//   roll  = spin about the nose (clockwise seen from the tail looking toward the nose)
constexpr float ROCKET_ROLL_REF_AXIS[3] = {1.0f, 0.0f, 0.0f};   // IMU +x = board right
constexpr float MAG_DECLINATION_DEG = 0.0f;            // local declination, east positive (0 = magnetic north)

// ============================================================================
// Tasks (stack sizes are in words = 4 bytes; higher priority runs first)
// ============================================================================
constexpr uint32_t    BOOT_STACK_WORDS   = 4096;
constexpr uint32_t    SENSOR_STACK_WORDS = 2048;
constexpr uint32_t    LOGGER_STACK_WORDS = 4096;
constexpr uint32_t    SERVO_STACK_WORDS  = 1024;
constexpr UBaseType_t SERVO_PRIORITY     = 3;
constexpr int SERVO_CORE  = 1;
constexpr uint32_t    SERVO_TUNE_STACK_WORDS = 1024;
constexpr UBaseType_t SENSOR_PRIORITY    = 5;
constexpr UBaseType_t BOOT_PRIORITY      = 4;
constexpr UBaseType_t LOGGER_PRIORITY    = 3;
constexpr int SENSOR_CORE = 0;
constexpr int LOGGER_CORE = 1;
constexpr int BOOT_CORE   = 1;   // not core 0: the sensor loop keeps core 0 100% busy

// Navigation: the EKF task needs ~9.5 kB of stack for its 15x15 matrix temporaries. Its log rows
// are written by the boot task (core 1), which becomes the nav logger after the speed test.
constexpr uint32_t    NAV_STACK_WORDS = 4096;
constexpr UBaseType_t NAV_PRIORITY    = 5;
constexpr int NAV_CORE = 0;

// Telemetry: sleeps between packets (polls the radio every 1 ms), so a high priority costs little
// and starts each packet as soon as the previous one is out
constexpr uint32_t    TELEMETRY_STACK_WORDS = 1024;
constexpr UBaseType_t TELEMETRY_PRIORITY    = 5;
constexpr int TELEMETRY_CORE = 1;
