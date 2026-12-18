/**
 * config.h - Ground station settings.
 */
#pragma once

#include <stdint.h>

// ============================================================================
// RFM95W wiring (Raspberry Pi Pico 2). The SPI bus runs on PIO, so any pins work.
// ============================================================================
constexpr uint32_t RFM95_CS   = 13;
constexpr uint32_t RFM95_RST  = 21;
constexpr uint32_t RFM95_INT  = 20;   // DIO0 (G0)
constexpr uint32_t SOFT_MISO  = 12;
constexpr uint32_t SOFT_MOSI  = 15;
constexpr uint32_t SOFT_SCK   = 14;
constexpr uint32_t RADIO_SPI_HZ = 8'000'000;

// ============================================================================
// Radio link: MUST match the RADIO_* settings in MainSoftware/Main/config.h
// ============================================================================
constexpr uint32_t RADIO_FREQ_HZ      = 915'000'000;
constexpr uint8_t  RADIO_SF           = 7;
constexpr uint32_t RADIO_BANDWIDTH_HZ = 250'000;
constexpr uint8_t  RADIO_CODING_RATE  = 5;
constexpr uint16_t RADIO_PREAMBLE     = 8;
constexpr uint8_t  RADIO_SYNC_WORD    = 0x12;
constexpr bool     RADIO_CRC          = true;

// ============================================================================
// Serial plotter output (USB): one line per received packet
//   PLOT_TELEPLOT = false: "x:1.23,y:4.56,..."  (Arduino IDE 2 Serial Plotter, VS Code Serial Plotter)
//   PLOT_TELEPLOT = true:  ">x:1.23" one per line (Teleplot VS Code extension)
// Turn groups off to keep the plot readable. The Python GroundStationDisplay uses every group.
// ============================================================================
constexpr bool PLOT_TELEPLOT = false;
constexpr bool PLOT_TIME     = true;    // t = flight computer time (s); needed by GroundStationDisplay, turn off for the Arduino plotter
constexpr bool PLOT_POSITION = true;    // x, y, z (N, E, D, m) and alt (m)
constexpr bool PLOT_VELOCITY = true;    // vx, vy, vz (N, E, D, m/s)
constexpr bool PLOT_ACCEL    = true;    // ax, ay, az (IMU axes, g)
constexpr bool PLOT_ANGLES   = true;    // roll, pitch, yaw (deg)
constexpr bool PLOT_STATUS   = true;    // state (0 pad .. 4 landed), nav, highg, baro_off, roll_test, sd_ok
constexpr bool PLOT_LINK     = true;    // rssi (dBm), snr (dB), lost (packets missed so far), rate (packets/s)

// Text lines (start-up, link lost/regained) start with '#'. Turn off if the plotter complains.
constexpr bool PRINT_INFO = true;
constexpr uint32_t LINK_LOST_MS = 1000;   // "# link lost" after this long without a packet
