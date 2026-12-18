/**
 * main.cpp - AFS ground station: receives the flight computer's telemetry over an RFM95W and
 * prints each packet as a serial-plotter line on the Pico 2's USB serial port.
 *
 * Packet format: MainSoftware/Main/lib/Telemetry/TelemetryPacket.h (shared with the flight code).
 * The on-board LED toggles on every good packet.
 */
#include <stdio.h>
#include "pico/stdlib.h"

#include "config.h"
#include "RFM95W.h"
#include "TelemetryPacket.h"

static RFM95W radio(RFM95_CS, SOFT_SCK, SOFT_MOSI, SOFT_MISO, RFM95_RST, RFM95_INT, RADIO_SPI_HZ);

static bool startRadio()
{
    radio.setFrequency(RADIO_FREQ_HZ);   // stored, then applied by begin()
    radio.setSpreadingFactor(RADIO_SF);
    radio.setBandwidth(RFM95W::bandwidthFromHz(RADIO_BANDWIDTH_HZ));
    radio.setCodingRate(RADIO_CODING_RATE);
    radio.setPreambleLength(RADIO_PREAMBLE);
    radio.setSyncWord(RADIO_SYNC_WORD);
    radio.setCrc(RADIO_CRC);
    if (!radio.begin()) return false;
    radio.startReceive();
    return true;
}

// ---------------------------------------------------------------------------
// Output: "name:value," (Arduino) or ">name:value\n" (Teleplot)
// ---------------------------------------------------------------------------
static bool s_first;

static void field(const char* name, float v, int decimals)
{
    if constexpr (PLOT_TELEPLOT) {
        printf(">%s:%.*f\n", name, decimals, v);
    } else {
        printf("%s%s:%.*f", s_first ? "" : ",", name, decimals, v);
        s_first = false;
    }
}

static void plot(const Telemetry& t, float rssi, float snr, uint32_t lost, float rate)
{
    s_first = true;
    if constexpr (PLOT_TIME) field("t", t.timeMs / 1000.0f, 3);
    if constexpr (PLOT_POSITION) {
        field("x", t.x, 2); field("y", t.y, 2); field("z", t.z, 2); field("alt", t.altitude, 2);
    }
    if constexpr (PLOT_VELOCITY) {
        field("vx", t.vx, 1); field("vy", t.vy, 1); field("vz", t.vz, 1);
    }
    if constexpr (PLOT_ACCEL) {
        field("ax", t.ax, 2); field("ay", t.ay, 2); field("az", t.az, 2);
    }
    if constexpr (PLOT_ANGLES) {
        field("roll", t.roll, 2); field("pitch", t.pitch, 2); field("yaw", t.yaw, 2);
    }
    if constexpr (PLOT_STATUS) {
        field("state", t.flightState(), 0);
        field("nav", (t.status & TLM_NAVIGATING) ? 1 : 0, 0);
        field("highg", (t.status & TLM_HIGH_G) ? 1 : 0, 0);
        field("baro_off", (t.status & TLM_BARO_LOCKED) ? 1 : 0, 0);
        field("roll_test", (t.status & TLM_ROLL_TEST) ? 1 : 0, 0);
        field("sd_ok", (t.status & TLM_LOGGING_OK) ? 1 : 0, 0);
    }
    if constexpr (PLOT_LINK) {
        field("rssi", rssi, 1); field("snr", snr, 1); field("lost", (float)lost, 0); field("rate", rate, 1);
    }
    if constexpr (!PLOT_TELEPLOT) printf("\n");
}

static const char* stateName(uint8_t s)
{
    static const char* NAMES[] = {"LAUNCHPAD", "POWERED_ASCENT", "CRUISING", "DESCENT", "LANDED"};
    return s < 5 ? NAMES[s] : "?";
}

int main()
{
    stdio_init_all();
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    sleep_ms(1500);   // time for the USB serial port to come up

    while (!startRadio()) {
        if (PRINT_INFO) printf("# RFM95W not found (RegVersion 0x%02X), retrying...\n", radio.version());
        gpio_xor_mask(1u << PICO_DEFAULT_LED_PIN);
        sleep_ms(1000);
    }
    gpio_put(PICO_DEFAULT_LED_PIN, 0);
    if (PRINT_INFO)
        printf("# Ground station listening: %.3f MHz, SF%u, %lu Hz, 4/%u, sync 0x%02X (%u-byte packets, %.1f ms on air)\n",
               radio.getFrequency() / 1e6, radio.getSpreadingFactor(),
               (unsigned long)RFM95W::bandwidthHz(radio.getBandwidth()), radio.getCodingRate(),
               radio.getSyncWord(), (unsigned)TELEMETRY_PACKET_BYTES,
               radio.timeOnAirUs(TELEMETRY_PACKET_BYTES) / 1e3);

    uint8_t buf[RFM95W::MAX_PAYLOAD];
    Telemetry t;
    bool haveSeq = false, linkUp = false;
    uint16_t lastSeq = 0;
    uint8_t lastState = 0xFF;
    uint32_t lost = 0, crcErrors = 0, badPackets = 0;
    uint64_t lastPacketUs = 0;

    // Packet rate over a sliding 1 s window
    uint32_t windowCount = 0;
    uint64_t windowStart = time_us_64();
    float rate = 0.0f;

    while (true) {
        const uint64_t now = time_us_64();
        if (now - windowStart >= 1'000'000) {
            rate = windowCount * 1e6f / (float)(now - windowStart);
            windowCount = 0;
            windowStart = now;
        }
        if (linkUp && now - lastPacketUs > (uint64_t)LINK_LOST_MS * 1000) {
            linkUp = false;
            if (PRINT_INFO) printf("# link lost (no packet for %lu ms)\n", (unsigned long)LINK_LOST_MS);
        }

        if (!radio.available()) {
            sleep_us(200);
            continue;
        }
        const int n = radio.readPacket(buf, sizeof buf);
        if (n < 0) { crcErrors++; continue; }
        if (n == 0) continue;
        if (!telemetryDecode(buf, (size_t)n, t)) {
            badPackets++;   // wrong length/magic/version: another LoRa user, or a format mismatch
            continue;
        }

        const float rssi = radio.packetRssi(), snr = radio.packetSnr();
        const uint16_t gap = (uint16_t)(t.seq - lastSeq - 1);
        if (haveSeq && gap < 5000) lost += gap;   // a bigger jump = the flight computer restarted
        lastSeq = t.seq;
        haveSeq = true;
        windowCount++;
        lastPacketUs = now;
        gpio_xor_mask(1u << PICO_DEFAULT_LED_PIN);

        if (!linkUp) {
            linkUp = true;
            if (PRINT_INFO) printf("# link up (%lu CRC errors, %lu foreign packets so far)\n",
                                   (unsigned long)crcErrors, (unsigned long)badPackets);
        }
        if (PRINT_INFO && t.flightState() != lastState) {
            printf("# state -> %s at t = %.1f s\n", stateName(t.flightState()), t.timeMs / 1e3);
        }
        lastState = t.flightState();

        plot(t, rssi, snr, lost, rate);
    }
}
