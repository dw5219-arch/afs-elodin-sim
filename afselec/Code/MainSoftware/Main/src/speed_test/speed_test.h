/**
 * speed_test.h - Sensor / SD logging speed test (RECORD_DURATION_MS), run at boot before navigation.
 *
 *   sensorTask (core 0) polls every sensor as fast as possible and pushes a snapshot into
 *                       g_samples whenever any sensor has new data. Never blocks: if the queue is
 *                       full the snapshot is dropped (and counted).
 *   loggerTask (core 1) writes snapshots from g_samples to the CSV log as fast as it can, and
 *                       stops once the sensor task is done and the queue is empty.
 *   Both set their bit in g_events when they finish; printRunReport() then prints the rates.
 *
 * With navigation (RUN_SPEED_TEST_NAV) the sensor task also runs the navigation calculations on
 * every snapshot (speed_test_nav.cpp), to measure how much of core 0 they take.
 */
#pragma once

struct RunStats;

/**
 * Runs the enabled speed tests (RUN_SPEED_TEST, then RUN_SPEED_TEST_NAV) and prints their reports.
 * Call from the boot task; returns when both runs are done.
 */
void runSpeedTests();

/** arg: nullptr = sensors and logging only; non-null = also the navigation calculations (RUN_SPEED_TEST_NAV). */
void sensorTask(void* arg);
/** arg: nullptr = plain speed test; non-null = with navigation (reads the I2C sensors at NAV_TEMP_HZ / NAV_POWER_HZ). */
void loggerTask(void* arg);

/**
 * Prints the "Ending write" line and the measured rates from g_stats. For a run with navigation,
 * `first` (the run without it) is shown next to each rate.
 */
void printRunReport(const RunStats* first = nullptr);
