#include "telemetry.h"

#include <stdio.h>
#include "config.h"
#include "devices.h"
#include "TelemetryPacket.h"

static constexpr float G = 9.80665f;

static rtos::Mutex s_lock;
static Telemetry   s_latest;
static bool        s_have = false;
static volatile uint32_t s_sent = 0;

void telemetryUpdate(const NavRow& r, bool loggingOk)
{
    Telemetry t;
    t.timeMs = (uint32_t)(r.tUs / 1000);
    t.status = (uint8_t)((r.flightState & TLM_STATE_MASK) |
                         (r.phase == (uint8_t)NavPhase::Navigating ? TLM_NAVIGATING : 0) |
                         (r.highG ? TLM_HIGH_G : 0) |
                         (r.baroLocked ? TLM_BARO_LOCKED : 0) |
                         (r.rollTestStatus == 1 ? TLM_ROLL_TEST : 0) |
                         (loggingOk ? TLM_LOGGING_OK : 0));
    t.x = r.north; t.y = r.east; t.z = -r.alt;
    t.altitude = r.alt;
    t.vx = r.vn; t.vy = r.ve; t.vz = r.vd;
    t.ax = r.ax / G; t.ay = r.ay / G; t.az = r.az / G;
    t.roll = r.roll; t.pitch = r.pitch; t.yaw = r.yaw;

    rtos::LockGuard<rtos::Mutex> g(s_lock);
    s_latest = t;
    s_have = true;
}

uint32_t telemetrySent() { return s_sent; }

static void telemetryTask(void*)
{
    // Back-to-back transmissions: +20 dBm is only allowed at a 1% duty cycle, so cap at 17 dBm
    if (radio.getTxPower() > 17) {
        radio.setTxPower(17);
        printf("Telemetry: TX power capped at 17 dBm (20 dBm is limited to a 1%% duty cycle)\n");
    }
    printf("Telemetry: %u-byte packets, %.1f ms on air each -> up to %.0f packets/s\n",
           (unsigned)TELEMETRY_PACKET_BYTES, radio.timeOnAirUs(TELEMETRY_PACKET_BYTES) / 1e3,
           1e6 / radio.timeOnAirUs(TELEMETRY_PACKET_BYTES));

    uint16_t seq = 0;
    bool busy = false;
    uint8_t buf[TELEMETRY_PACKET_BYTES];
    absolute_time_t deadline = nil_time;

    while (true) {
        if (busy) {
            if (radio.txDone()) {
                busy = false;
                s_sent = s_sent + 1;
            } else if (time_reached(deadline)) {   // TxDone never came: drop this packet
                radio.standby();
                busy = false;
            } else {
                rtos::delay(1);
                continue;
            }
        }

        Telemetry t;
        bool have;
        {
            rtos::LockGuard<rtos::Mutex> g(s_lock);
            have = s_have;
            t = s_latest;
        }
        if (!have) { rtos::delay(5); continue; }   // navigation has not produced a row yet

        t.seq = seq++;
        const size_t n = telemetryEncode(t, buf);
        if (radio.startSend(buf, n)) {
            busy = true;
            deadline = make_timeout_time_ms(radio.timeOnAirUs(n) / 1000 + 50);
        } else {
            rtos::delay(1);
        }
    }
}

void startTelemetry()
{
    if constexpr (!RADIO_ENABLED || !TELEMETRY_ENABLED) return;
    if (!g_status.radio) {
        printf("Telemetry: off (the RFM95W did not start)\n");
        return;
    }
    rtos::spawn(telemetryTask, "telemetry", TELEMETRY_STACK_WORDS, TELEMETRY_PRIORITY, nullptr, TELEMETRY_CORE);
}
