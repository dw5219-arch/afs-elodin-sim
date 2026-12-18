/**
 * loop.h - The flight loop: navigation on core 0, forever.
 *
 *   startNavigation() opens flights/nav_NNN.csv and starts the nav task on core 0. The nav task
 *   averages the sensors, aligns while the board is still (NAV_ALIGN_MS), then feeds every IMU,
 *   magnetometer and barometer sample to the NavEKF, runs the flight state machine, the roll
 *   test / roll control, pad hold and leveling, and pushes a NavRow at NAV_LOG_IDLE_HZ on the pad /
 *   landed and NAV_LOG_FLIGHT_HZ in flight. The rows are written by navLoggerLoop() (nav_logger.h).
 */
#pragma once

/** Opens the navigation log and starts the nav task on core 0. Returns false if there is no log. */
bool startNavigation();

/** "state" serial command (NAV_SERIAL_STATE_CMD): asks the nav task to step to the next flight state. */
void navRequestStateStep();
