/**
 * aux_sensors.cpp - TMP117 / INA219 poller for core 1 (see aux_sensors.h).
 */
#include "aux_sensors.h"
#include "pico/stdlib.h"
#include "config.h"
#include "devices.h"
#include "shared.h"

// Reads the TMP117 / INA219 when due (NAV_TEMP_HZ / NAV_POWER_HZ) and they have new data
uint8_t AuxPoller::poll(AuxReadings& a)
{
    const SensorStatus& on = g_status;
    const uint64_t now = time_us_64();
    uint8_t fresh = 0;
    if (on.temp && now >= nextTempUs) {
        nextTempUs = now + 1'000'000ull / NAV_TEMP_HZ;
        if (temp.dataReady()) {
            a.boardTemp = temp.readTemperature();
            fresh |= FRESH_TMP;
        }
    }
    if (on.pwr && now >= nextPowerUs) {
        nextPowerUs = now + 1'000'000ull / NAV_POWER_HZ;
        if (pwr.conversionReady()) {
            a.busV = pwr.readBusVoltage();
            a.currentMa = pwr.readCurrent_mA();
            a.powerMw = pwr.readPower_mW();   // reading power clears the ready flag
            fresh |= FRESH_INA;
        }
    }
    return fresh;
}
