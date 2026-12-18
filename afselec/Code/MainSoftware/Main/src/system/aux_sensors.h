/**
 * aux_sensors.h - TMP117 board temperature and INA219 power, read on core 1.
 *
 * Both are slow I2C reads (~300 us for the INA219), so they are never read by the nav loop on core 0:
 * the navigation logger (and the speed test with navigation) reads them at NAV_TEMP_HZ / NAV_POWER_HZ.
 */
#pragma once
#include <stdint.h>
#include <math.h>

struct AuxReadings { float boardTemp = NAN, busV = NAN, currentMa = NAN, powerMw = NAN; };

struct AuxPoller {
    uint64_t nextTempUs = 0, nextPowerUs = 0;
    /** Reads the TMP117 / INA219 when due and they have new data. Returns FRESH_TMP / FRESH_INA for what was read. */
    uint8_t poll(AuxReadings& a);
};
