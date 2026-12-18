/**
 * Main.cpp - AFS flight computer firmware (FreeRTOS on both RP2350 cores).
 *
 * At power-up the boot task:
 *   1. runs every bench test (including the simulated-flight EKF test),
 *   2. sets every sensor to its fastest rate and opens a new CSV log on the SD card,
 *   3. runs the sensor task (core 0) and logger task (core 1) for RECORD_DURATION_MS,
 *   4. prints the measured sensor and logging rates,
 *      (the green LED turns on if every enabled test passed and every sensor started),
 *      then (RUN_SPEED_TEST_NAV) repeats 3-4 with the navigation calculations also running on core 0,

 *   5. sweeps servos PWM1-PWM8 +-SERVO_SWEEP_DEG around their centers for SERVO_SWEEP_MS,
 *   6. runs the serial servo tuning console until "Done." is sent,
 *   7. then navigates forever: the NavEKF runs on core 0 at full sensor speed (keep the board
 *      still for NAV_ALIGN_MS first), and this task logs its state to flights/nav_NNN.csv.
 *
 * Files:
 *   config.h                 every tunable setting (tests, rates, durations, board geometry, task layout)
 *   src/system/
 *     devices.h/.cpp         the sensor and SD card objects
 *     shared.h/.cpp          data passed between tasks (Sample, NavRow, RunStats, queues, events)
 *     boot.h/.cpp            startup tests, sensor setup, log file creation
 *     aux_sensors.h/.cpp     TMP117 / INA219 reads on core 1
 *     serial_in.h/.cpp       serial (UART0) input, read a line at a time
 *     leds.h/.cpp            indicator LEDs on GPIO 0-3 (not driven while the RFM95W radio is enabled)
 *   src/speed_test/
 *     speed_test.h/.cpp      sensor/logger speed test tasks and the report
 *     speed_test_nav.h/.cpp  the navigation calculations inside the speed test (RUN_SPEED_TEST_NAV)
 *   src/nav/
 *     loop.h/.cpp            the flight loop: nav task (EKF, state machine, roll control) on core 0
 *     nav_logger.h/.cpp      navigation logger on core 1 (SD rows, calibration file, status lines)
 *     telemetry.h/.cpp       RFM95W radio downlink of the EKF state during navigation
 *   src/flight/
 *     flight_state.h/.cpp    flight state machine (LAUNCHPAD ... LANDED)
 *     roll_test.h/.cpp       in-flight roll test (fin tab doublets during coast)
 *     roll_control.h/.cpp    roll hold controller
 *     pad_indicator.h/.cpp   ready signals on the fin tabs
 *   src/servo/
 *     servo.h/.cpp           servo PWM outputs and the startup sweep task
 *     servo_tune.h/.cpp      serial console to set each servo's pulse width by hand
 *   src/mag_cal/
 *     mag_cal.h/.cpp         magnetometer hard/soft-iron calibration routine
 *     mag_fit.h/.cpp         its least-squares sphere/ellipsoid fit
 *   sim/                     replays a flight's nav CSV on the PC with different settings
 */
#include <stdio.h>
#include "pico/stdlib.h"
#include "rtos.h"

#include "config.h"
#include "devices.h"
#include "shared.h"
#include "boot.h"
#include "speed_test.h"
#include "loop.h"
#include "nav_logger.h"
#include "servo.h"
#include "servo_tune.h"
#include "leds.h"
#include "telemetry.h"
#include "mag_cal.h"
#include "EKF_test.h"

static void bootTask(void*)
{
    ledsInit();
    sleep_ms(2000);   // give the serial terminal time to connect

    // 1. Self-test everything
    deselectAllSpiDevices();
    bool bootOk = runStartupTests();
    if constexpr (RUN_EKF_TEST) bootOk &= EKF_test(VERBOSE_EKF_TEST);

    // 2. Set every sensor to its fastest rate (needed by navigation too)
    g_status = startSensorsMaxRate();
    const SensorStatus& st = g_status;
    bootOk &= st.imu && st.acc && st.mag && st.baro && st.temp && st.pwr && (!RADIO_ENABLED || st.radio);

    // Green LED = every enabled test passed and every sensor started
    ledSet(LED_GREEN, bootOk);
    printf("Boot checks: %s\n", bootOk ? "all passed (green LED on)" : "FAILED (green LED off)");

    // 2b. Magnetometer hard/soft-iron calibration (turn the assembled rocket when the tabs flap)
    if constexpr (RUN_MAG_CAL) {
        if (st.mag) magCalRun();
        else printf("Magnetometer calibration skipped: magnetometer not available\n");
    }

    // 3. Speed test: sensors on core 0, SD logging on core 1, until both are done, then the report.
    //    3b (RUN_SPEED_TEST_NAV): core 0 also does the navigation calculations
    runSpeedTests();

    // 5. Servo sweep: wait for it to finish before navigating
    if constexpr (RUN_SERVO_SWEEP) {
        rtos::spawn(servoTask, "servos", SERVO_STACK_WORDS, SERVO_PRIORITY, nullptr, SERVO_CORE);
        g_events.wait(EVT_SERVO_DONE);
    }

    // 6. Servo tuning over the serial port: waits until "Done." is sent
    if constexpr (RUN_SERVO_TUNE) {
        rtos::spawn(servoTuneTask, "servo_tune", SERVO_TUNE_STACK_WORDS, SERVO_PRIORITY, nullptr, SERVO_CORE);
        g_events.wait(EVT_SERVO_TUNE_DONE);
    }

    // 6b. Optional wait before navigation (servos released meanwhile; navigation re-centers them)
    if constexpr (NAV_START_DELAY_MS > 0) {
        if constexpr (RUN_SERVO_SWEEP || RUN_SERVO_TUNE) servoReleaseAll();
        printf("Waiting %.1f s before navigation (NAV_START_DELAY_MS)\n", NAV_START_DELAY_MS / 1e3);
        uint32_t left = NAV_START_DELAY_MS;
        while (left > 0) {
            const uint32_t step = left > 10'000 ? 10'000 : left;
            vTaskDelay(pdMS_TO_TICKS(step));
            left -= step;
            if (left > 0) printf("  navigation starts in %lu s\n", (unsigned long)((left + 999) / 1000));
        }
    }

    // 7. Navigate forever: EKF on core 0, this task becomes its logger
    startNavigation();
    startTelemetry();   // radio downlink of the newest nav row (core 1)
    navLoggerLoop();   // never returns
}

int main()
{
    stdio_init_all();

    if (!g_samples.valid()) panic("not enough FreeRTOS heap for the sample queue");

    rtos::spawn(bootTask, "boot", BOOT_STACK_WORDS, BOOT_PRIORITY, nullptr, BOOT_CORE);
    rtos::start();   // never returns
}
