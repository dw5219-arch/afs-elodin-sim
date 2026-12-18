#include "RFM95W_test.h"
#include <stdio.h>
#include <string.h>

namespace {

bool g_verbose = false;
#define VLOG(...) do { if (g_verbose) printf(__VA_ARGS__); } while (0)

struct Checker {
    int pass = 0, fail = 0;
    bool operator()(const char* name, bool ok) {
        if (!ok || g_verbose) printf("[RFM95W] %s: %s\n", ok ? "PASS" : "FAIL", name);
        ok ? pass++ : fail++;
        return ok;
    }
};

} // namespace

bool RFM95W_test(RFM95W& radio, bool verbose, bool transmit) {
    g_verbose = verbose;
    Checker check;
    VLOG("\n===== RFM95W test =====\n");

    // --- Communication ---
    if (!check("begin()", radio.begin())) {
        printf("[RFM95W] RegVersion = 0x%02X (expected 0x%02X), aborting\n",
               radio.version(), RFM95W::VERSION_VALUE);
        return false;
    }
    check("version == 0x12", radio.version() == RFM95W::VERSION_VALUE);

    // --- Modes ---
    radio.sleep();
    check("sleep mode readback", radio.getMode() == RFM95W::Mode::Sleep);
    radio.standby();
    check("standby mode readback", radio.getMode() == RFM95W::Mode::Standby);
    check("LoRa mode bit set", radio.readRegister(RFM95W::REG_OP_MODE) & 0x80);

    // --- Setting readback ---
    check("set 915 MHz", radio.setFrequency(915'000'000u));
    const uint32_t f = radio.getFrequency();
    VLOG("  frequency %lu Hz\n", (unsigned long)f);
    check("frequency readback (+-61 Hz step)", f > 915'000'000u - 62 && f < 915'000'000u + 62);
    check("reject 2 GHz", !radio.setFrequency(2'000'000'000u));

    radio.setSpreadingFactor(10);
    radio.setBandwidth(RFM95W::Bandwidth::BW250k);
    radio.setCodingRate(7);
    radio.setPreambleLength(12);
    radio.setSyncWord(0x34);
    radio.setCrc(false);
    check("spreading factor readback", radio.getSpreadingFactor() == 10);
    check("bandwidth readback", radio.getBandwidth() == RFM95W::Bandwidth::BW250k);
    check("coding rate readback", radio.getCodingRate() == 7);
    check("preamble readback", radio.getPreambleLength() == 12);
    check("sync word readback", radio.getSyncWord() == 0x34);
    check("CRC off readback", !radio.getCrc());
    radio.setCrc(true);
    check("CRC on readback", radio.getCrc());

    radio.setSpreadingFactor(12);
    radio.setBandwidth(RFM95W::Bandwidth::BW125k);
    check("low data rate optimize on at SF12/125k", radio.readRegister(RFM95W::REG_MODEM_CONFIG_3) & 0x08);
    radio.setSpreadingFactor(7);
    check("low data rate optimize off at SF7/125k", !(radio.readRegister(RFM95W::REG_MODEM_CONFIG_3) & 0x08));

    // --- SPI data integrity: write a pattern into the FIFO and read it back ---
    radio.standby();
    uint8_t out[64], in[64];
    for (int i = 0; i < 64; i++) out[i] = (uint8_t)(i * 37 + 0xA5);
    out[0] = 0x00; out[1] = 0xFF; out[2] = 0x55; out[3] = 0xAA;
    radio.writeRegister(RFM95W::REG_FIFO_ADDR_PTR, 0x80);
    radio.writeBurst(RFM95W::REG_FIFO, out, sizeof out);
    radio.writeRegister(RFM95W::REG_FIFO_ADDR_PTR, 0x80);
    memset(in, 0, sizeof in);
    radio.readBurst(RFM95W::REG_FIFO, in, sizeof in);
    int bad = 0;
    for (int i = 0; i < 64; i++) bad += in[i] != out[i];
    if (bad) printf("[RFM95W] FIFO pattern: %d of 64 bytes wrong (first: wrote 0x%02X read 0x%02X)\n",
                    bad, out[0], in[0]);
    check("FIFO 64-byte write/read", bad == 0);

    // --- Receiver ---
    radio.setFrequency(915'000'000u);
    radio.startReceive();
    sleep_ms(20);
    check("receive mode readback", radio.getMode() == RFM95W::Mode::RxContinuous);
    const float rssi = radio.rssi();
    VLOG("  channel RSSI %.1f dBm\n", rssi);
    check("channel RSSI plausible (-160..-20 dBm)", rssi > -160.0f && rssi < -20.0f);
    radio.standby();

    // --- Transmit (lowest power) ---
    if (transmit) {
        radio.setTxPower(2);
        radio.setSpreadingFactor(7);
        radio.setBandwidth(RFM95W::Bandwidth::BW125k);
        radio.setCodingRate(5);
        radio.setPreambleLength(8);
        const uint8_t msg[] = "RFM95W test";
        const uint32_t toa = radio.timeOnAirUs(sizeof msg);
        VLOG("  time on air for %u bytes: %lu us\n", (unsigned)sizeof msg, (unsigned long)toa);
        check("time on air plausible (SF7/125k, 12 B: 30..50 ms)", toa > 30'000 && toa < 50'000);

        check("DIO0 low before sending", !radio.dio0());
        const absolute_time_t t0 = get_absolute_time();
        check("startSend()", radio.startSend(msg, sizeof msg));
        check("transmit mode while sending", radio.isTransmitting());
        bool done = false, dioSeen = false;
        const absolute_time_t deadline = make_timeout_time_ms(toa / 1000 + 100);
        while (!time_reached(deadline)) {
            if (radio.dio0()) dioSeen = true;
            if (radio.txDone()) { done = true; break; }
            sleep_us(100);
        }
        const int64_t us = absolute_time_diff_us(t0, get_absolute_time());
        VLOG("  TxDone after %lld us\n", (long long)us);
        check("TxDone within time on air + 100 ms", done);
        check("DIO0 went high on TxDone", dioSeen);
        check("transmit took >= 80% of time on air", done && us >= (int64_t)toa * 8 / 10);
        check("back in standby after sending", radio.getMode() == RFM95W::Mode::Standby);
        check("blocking send()", radio.send(msg, sizeof msg));
    }

    // --- Re-initialise (with the test's settings; the caller applies its own afterwards) ---
    check("begin() again", radio.begin());

    printf("[RFM95W] %s (%d passed, %d failed)\n", check.fail ? "FAILED" : "passed", check.pass, check.fail);
    return check.fail == 0;
}
