/**
 * nav_logger.h - Navigation logger (core 1, forever): writes the nav task's rows to the SD card.
 *
 * navLogOpen() creates flights/nav_NNN.csv with its header. navLoggerLoop() then turns the calling
 * task into the logger: it writes every NavRow, appends calibration snapshots to NAV_CAL_FILE,
 * reads the TMP117 / INA219, feeds the radio downlink, handles the "state" serial command, prints
 * state changes and a status line every NAV_STATUS_PERIOD_MS, and drives the blue nav-lock LED.
 */
#pragma once

/** Creates the navigation log and writes its header. Returns false if there is no log. */
bool navLogOpen();

/** Name of the navigation log, or nullptr if there is none. */
const char* navLogName();

/** Writes navigation rows to the SD card forever (call from the task that should do the logging). */
[[noreturn]] void navLoggerLoop();
