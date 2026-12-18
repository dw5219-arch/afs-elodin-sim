/**
 * speed_test.cpp - Sensor / SD logging speed test (see speed_test.h).
 */
#include "speed_test.h"
#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "rtos.h"
#include "config.h"
#include "devices.h"
#include "shared.h"
#include "boot.h"
#include "aux_sensors.h"
#include "speed_test_nav.h"

// ============================================================================
// Sensor task (core 0): poll everything as fast as possible
// ============================================================================
static Sample emptySample()
{
    Sample s{};
    s.imuAx = s.imuAy = s.imuAz = s.imuGx = s.imuGy = s.imuGz = s.imuTemp = NAN;
    s.kxX = s.kxY = s.kxZ = NAN;
    s.magX = s.magY = s.magZ = NAN;
    s.pressure = s.baroTemp = s.altitude = NAN;
    s.tmp117 = NAN;
    s.busV = s.currentMa = s.powerMw = NAN;
    return s;
}


// Each poll function reads the sensor only if it has a new sample, updates `s`, and returns its FRESH_ bit (or 0)

static uint8_t pollImu(Sample& s)
{
    ICM45686::Data d;
    if (!imu.dataReady() || !imu.read(d)) return 0;
    s.imuAx = d.ax; s.imuAy = d.ay; s.imuAz = d.az;
    s.imuGx = d.gx; s.imuGy = d.gy; s.imuGz = d.gz; s.imuTemp = d.temperature;
    g_stats.imuNew++;
    return FRESH_IMU;
}

static uint8_t pollAccel(Sample& s)
{
    if (!acc.dataReady()) return 0;
    KX134::Data d;
    bool ok = acc.read(d);
    acc.clearInterrupts();   // release the data-ready flag so the next one is a new sample
    if (!ok) return 0;
    s.kxX = d.x; s.kxY = d.y; s.kxZ = d.z;
    g_stats.accNew++;
    return FRESH_KX134;
}

static uint8_t pollMag(Sample& s)
{
    MMC5983MA::Data d;
    if (!mag.dataReady() || !mag.read(d)) return 0;   // reading the data clears Meas_M_Done
    s.magX = d.x; s.magY = d.y; s.magZ = d.z;
    g_stats.magNew++;
    return FRESH_MAG;
}

static uint8_t pollBaro(Sample& s)
{
    if (!baro.update(BARO_TEMP_EVERY)) return 0;   // non-blocking state machine
    s.pressure = baro.getPressure();
    s.baroTemp = baro.getTemperature();
    s.altitude = baro.getAltitude();
    g_stats.baroNew++;
    return FRESH_BARO;
}

static uint8_t pollPower(Sample& s)
{
    if (!pwr.conversionReady()) return 0;
    s.busV = pwr.readBusVoltage();
    s.currentMa = pwr.readCurrent_mA();
    s.powerMw = pwr.readPower_mW();   // reading power clears the ready flag
    g_stats.inaNew++;
    return FRESH_INA;
}

static uint8_t pollTemp(Sample& s)
{
    if (!temp.dataReady()) return 0;
    s.tmp117 = temp.readTemperature();
    g_stats.tmpNew++;
    return FRESH_TMP;
}

/** Sends a snapshot to the logger without ever blocking; counts it as dropped if the queue is full. */
static void publish(Sample& s, uint8_t fresh, uint64_t tUs)
{
    s.tUs = tUs;
    s.seq = g_stats.produced++;
    s.fresh = fresh;
    if (!g_samples.send(s, 0)) g_stats.dropped++;
    uint32_t queued = g_samples.count();
    if (queued > g_stats.maxQueued) g_stats.maxQueued = queued;
}

/** arg: nullptr = sensors and logging only; non-null = also the navigation calculations (speedNavStep). */
void sensorTask(void* arg)
{
    const SensorStatus& on = g_status;
    const bool withNav = arg != nullptr;
    g_stats.nav = withNav;   // (speedNav starts fresh: this runs once per boot)
    Sample s = emptySample();

    const uint64_t start = time_us_64();
    const uint64_t stop = start + (uint64_t)RECORD_DURATION_MS * 1000;
    uint64_t nextIna = start, nextTmp = start;
    uint64_t now = start;
    const uint64_t pubPeriod = 1'000'000ull / NAV_LOG_FLIGHT_HZ;   // with navigation only
    uint64_t nextPub = start;
    uint8_t pending = 0;

    while (now < stop) {
        uint8_t fresh = 0;

        // Fast SPI sensors: checked every loop
        if (on.imu)  fresh |= pollImu(s);
        if (on.acc)  fresh |= pollAccel(s);
        if (on.mag)  fresh |= pollMag(s);
        if (on.baro) fresh |= pollBaro(s);

        // Slow I2C sensors: checked every INA219_POLL_US / TMP117_POLL_US. Not with navigation: in
        // flight the logger (core 1) reads them, never the nav loop (~300 us per INA219 read)
        now = time_us_64();
        if (!withNav && on.pwr && now >= nextIna) {
            nextIna = now + INA219_POLL_US;
            fresh |= pollPower(s);
        }
        if (!withNav && on.temp && now >= nextTmp) {
            nextTmp = now + TMP117_POLL_US;
            fresh |= pollTemp(s);
        }

        g_stats.loops++;
        if (!withNav) {
            if (fresh) publish(s, fresh, now - start);
        } else {
            // With navigation: one row to the SD card at the in-flight nav log rate, like the real
            // nav log (the FRESH_ bits say what was new since the previous row)
            pending |= fresh;
            if (pending && now >= nextPub) {
                nextPub += pubPeriod;
                if (nextPub < now) nextPub = now + pubPeriod;
                publish(s, pending, now - start);
                pending = 0;
            }
        }
        if (withNav && fresh) {   // after publishing, so the snapshot reaches the logger first
            const uint32_t t0 = time_us_32();
            speedNavStep(s, fresh, time_us_64());
            const uint32_t us = time_us_32() - t0;
            g_stats.navUs += us;
            if (us > g_stats.navMaxUs) g_stats.navMaxUs = us;
        }
        now = time_us_64();
    }

    g_stats.sensorUs = now - start;
    g_sensorsDone = true;
    g_events.set(EVT_SENSOR_DONE);
    vTaskDelete(nullptr);
}

// ============================================================================
// Logger task (core 1): write snapshots to the SD card as fast as possible
// ============================================================================
static void writeCsvRow(const Sample& s)
{
    logFile.add(s.tUs).add(s.seq).add((uint32_t)s.fresh)
           .add(s.imuAx, 4).add(s.imuAy, 4).add(s.imuAz, 4).add(s.imuGx, 2).add(s.imuGy, 2).add(s.imuGz, 2)
           .add(s.imuTemp, 2)
           .add(s.kxX, 3).add(s.kxY, 3).add(s.kxZ, 3)
           .add(s.magX, 5).add(s.magY, 5).add(s.magZ, 5)
           .add(s.pressure, 2).add(s.baroTemp, 2).add(s.altitude, 2)
           .add(s.tmp117, 3)
           .add(s.busV, 3).add(s.currentMa, 1).add(s.powerMw, 1)
           .endRow();
}

/** arg: nullptr = plain speed test; non-null = with navigation (the I2C sensors are read here, as in flight). */
void loggerTask(void* arg)
{
    const bool withNav = arg != nullptr;
    const bool toFile = g_stats.fileOk;
    const uint64_t start = time_us_64();
    // With navigation the TMP117 and INA219 are read on this core like pollAux() in flight, and
    // their latest values go into every row
    AuxPoller aux;
    AuxReadings auxVal;

    Sample s;
    while (true) {
        if (withNav) {
            const uint8_t f = aux.poll(auxVal);
            if (f & FRESH_TMP) g_stats.tmpNew++;
            if (f & FRESH_INA) g_stats.inaNew++;
        }
        if (g_samples.receive(s, withNav ? 1 : 5)) {
            if (withNav) {
                s.tmp117 = auxVal.boardTemp;
                s.busV = auxVal.busV; s.currentMa = auxVal.currentMa; s.powerMw = auxVal.powerMw;
            }
            if (toFile) writeCsvRow(s);
            g_stats.logged++;
        } else if (g_sensorsDone && g_samples.empty()) {
            break;   // sensor loop finished and everything it produced has been written
        }
    }

    if (toFile) {
        g_stats.writeErrors = logFile.errorCount();
        if (!logFile.close()) g_stats.writeErrors++;
    }
    g_stats.loggerUs = time_us_64() - start;
    g_events.set(EVT_LOGGER_DONE);
    vTaskDelete(nullptr);
}

// ============================================================================
// End-of-run report
// ============================================================================
static double hzOf(uint32_t count, uint64_t us) { return us ? count * 1e6 / (double)us : 0.0; }

/** One rate line; with `first`, the same rate from the first run (without navigation) next to it. */
static void printRate(const char* name, uint32_t count, uint64_t us, const char* note, const RunStats* first = nullptr,
                      uint32_t firstCount = 0, uint64_t firstUs = 0)
{
    const double hz = hzOf(count, us);
    if (first) {
        const double hz1 = hzOf(firstCount, firstUs);
        printf("  %-26s %9.1f Hz  (%lu)   without nav %9.1f Hz  %+6.1f%%%s\n", name, hz, (unsigned long)count, hz1,
               hz1 > 0 ? 100.0 * (hz - hz1) / hz1 : 0.0, note);
    } else {
        printf("  %-26s %9.1f Hz  (%lu)%s\n", name, hz, (unsigned long)count, note);
    }
}

void printRunReport(const RunStats* first)
{
    const RunStats& r = g_stats;
    const SensorStatus& on = g_status;
    const uint64_t us = r.sensorUs;
    const RunStats* f = (r.nav && first && first->sensorUs) ? first : nullptr;   // comparison
    const uint64_t fu = f ? f->sensorUs : 0;
#define CMP(field) f, f ? f->field : 0, fu

    if (r.fileOk) {
        printf("Ending write: %s, %lu rows%s\n", g_logName, (unsigned long)r.logged,
               r.writeErrors ? " (SD write errors, file may be incomplete)" : "");
    }

    printf("\n========== Max-rate test%s (%.1f s) ==========\n", r.nav ? " WITH NAVIGATION" : "", us / 1e6);
    printf("Sensor task (core 0), new samples per second:\n");
    printRate("loop (all sensors polled)", r.loops, us, "", CMP(loops));
    printRate("ICM45686 accel+gyro", r.imuNew, us, on.imu ? "  [ODR 6400 Hz]" : "  [not started]", CMP(imuNew));
    printRate("KX134 accel", r.accNew, us, on.acc ? "  [ODR 25600 Hz]" : "  [not started]", CMP(accNew));
    printRate("MMC5983MA mag", r.magNew, us, on.mag ? "  [1000 Hz continuous]" : "  [not started]", CMP(magNew));
    printRate("MS5611 pressure", r.baroNew, us, on.baro ? "  [OSR 256]" : "  [not started]", CMP(baroNew));
    printRate("TMP117 temperature", r.tmpNew, us,
              !on.temp ? "  [not started]" : r.nav ? "  [core 1, NAV_TEMP_HZ, as in flight]" : "  [15.5 ms conversion]",
              CMP(tmpNew));
    printRate("INA219 power", r.inaNew, us,
              !on.pwr ? "  [not started]" : r.nav ? "  [core 1, NAV_POWER_HZ, as in flight]" : "  [12-bit shunt + bus]",
              CMP(inaNew));
    printRate("snapshots produced", r.produced, us, r.nav ? "  [NAV_LOG_FLIGHT_HZ, as in flight]" : "", CMP(produced));

    printf("Logger task (core 1):\n");
    printRate(r.fileOk ? "rows written to SD" : "snapshots consumed (no SD)", r.logged, r.loggerUs, "", f,
              f ? f->logged : 0, f ? f->loggerUs : 0);
    printf("  dropped (logger behind):   %lu of %lu (%.1f%%), max queue fill %lu / %lu\n",
           (unsigned long)r.dropped, (unsigned long)r.produced,
           r.produced ? 100.0 * r.dropped / r.produced : 0.0, (unsigned long)r.maxQueued,
           (unsigned long)SAMPLE_QUEUE_LEN);
#undef CMP

    if (r.nav) {
        printf("Navigation calculations (core 0, same loop; nothing moved):\n");
        if (!r.navStarted) {
            printf("  the EKF did not start (no IMU data?)\n");
        } else {
            printf("  load:                      %5.1f%% of core 0 (EKF alone %.1f%%)\n",
                   us ? 100.0 * r.navUs / (double)us : 0.0, us ? 100.0 * r.ekfUs / (double)us : 0.0);
            printf("  longest for one snapshot:  %lu us (longest EKF call %lu us)\n", (unsigned long)r.navMaxUs,
                   (unsigned long)r.ekfMaxUs);
            printRate("EKF IMU updates", r.ekfImu, us, "");
            printRate("EKF magnetometer fusions", r.ekfMag, us, "  [max 1/magFusePeriodS]");
            printRate("EKF barometer fusions", r.ekfBaro, us, "  [max 1/baroFusePeriodS]");
            printRate("nav rows computed", r.navRows, us, "  [NAV_LOG_FLIGHT_HZ; not logged]");
            printf("  final estimate:            roll %.1f pitch %.1f yaw %.1f deg, tilt %.1f deg, alt %.2f m\n",
                   r.lastRoll, r.lastPitch, r.lastYaw, r.lastTilt, r.lastAlt);
        }
    }
    printf("============================================\n");
}

// ============================================================================
// Running the tests (boot task)
// ============================================================================
/** One run: sensors on core 0, SD logging on core 1, until both are done, then the report. */
static void runSpeedTest(bool withNav, RunStats& firstRun)
{
    g_stats = RunStats{};
    g_sensorsDone = false;
    g_events.clear(EVT_SENSOR_DONE | EVT_LOGGER_DONE);
    g_stats.fileOk = openLogFile(g_logName, sizeof g_logName);
    if (withNav) printf("\nSpeed test with the navigation calculations (nothing is moved)\n");
    if (g_stats.fileOk) printf("Starting write: %s\n", g_logName);
    static int navFlag = 1;
    rtos::spawn(loggerTask, "logger", LOGGER_STACK_WORDS, LOGGER_PRIORITY, withNav ? &navFlag : nullptr, LOGGER_CORE);
    rtos::spawn(sensorTask, "sensors", withNav ? NAV_STACK_WORDS : SENSOR_STACK_WORDS, SENSOR_PRIORITY,
                withNav ? &navFlag : nullptr, SENSOR_CORE);
    g_events.wait(EVT_SENSOR_DONE | EVT_LOGGER_DONE, /*all*/ true);
    printRunReport(withNav && RUN_SPEED_TEST ? &firstRun : nullptr);
    if (!withNav) firstRun = g_stats;
}

void runSpeedTests()
{
    static RunStats firstRun;   // the run without navigation, for the comparison
    if constexpr (RUN_SPEED_TEST) runSpeedTest(false, firstRun);
    if constexpr (RUN_SPEED_TEST_NAV) runSpeedTest(true, firstRun);
}
