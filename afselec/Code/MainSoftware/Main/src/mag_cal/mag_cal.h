/**
 * mag_cal.h - Magnetometer hard/soft-iron calibration of the assembled rocket, saved on the SD card.
 *
 * Why: the battery, servos, wiring and any steel in the rocket add their own field (hard iron) and
 * distort Earth's (soft iron). On the pad that is a constant offset and does no harm, but in flight
 * the error turns with the rocket. The min/max method needs the rocket turned through every
 * orientation, so it can't be done on the rail: run it once with the rocket assembled (RUN_MAG_CAL),
 * and every later boot loads the result.
 *
 * Files (plain text, "key = value", readable in any editor):
 *   cal/mag_cal.txt       the current calibration (loaded at boot when MAG_CAL_LOAD)
 *   cal/mag_cal_prev.txt  the one before it (kept when a new one is saved)
 *
 * Correction applied by the MMC5983MA driver to every reading (sensor axes, gauss):
 *   corrected = (raw - bridge_offset - hard_iron) * soft_iron_scale
 * The bridge offset is re-measured at every boot (calibrateOffset), so it is not in the file.
 */
#pragma once

#include <stdint.h>

struct MagCal {
    bool  loaded = false;            // a calibration is applied (loaded from the file or just measured)
    float hard[3] = {0, 0, 0};       // gauss, sensor axes
    float soft[3] = {1, 1, 1};       // scale per sensor axis
    float strength = 0.0f;           // calibrated field strength, gauss
};
extern MagCal g_magCal;

/** Reads MAG_CAL_FILE and applies it to the magnetometer. False if there is no (valid) file. */
bool magCalLoad();

/**
 * Interactive calibration (boot task, before navigation; the magnetometer must be in continuous
 * mode, as left by startSensorsMaxRate()). Signals on the fin tabs: left-right = start turning;
 * left-right twice = saved; held left 2 s = failed. Saves MAG_CAL_FILE on success. Leaves the
 * magnetometer in continuous mode again.
 */
bool magCalRun();
