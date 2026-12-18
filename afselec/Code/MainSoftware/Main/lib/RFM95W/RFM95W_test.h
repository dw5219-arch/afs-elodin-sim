/**
 * RFM95W_test.h - Bench test for the RFM95W driver.
 *
 * verbose = false: prints only FAIL lines, diagnostics and the one-line result.
 * verbose = true:  also prints every PASS line and the measured values.
 *
 * Checks the chip ID, setting readback, SPI data integrity through the FIFO, mode changes and the
 * receiver RSSI. With `transmit`, also sends one short packet at the lowest power (2 dBm) and
 * checks TxDone on both RegIrqFlags and the DIO0 pin, and the time on air.
 * Keep an antenna (or a 50 ohm load) on the radio before transmitting.
 *
 * The test changes the radio settings (frequency 915 MHz, SF7, 2 dBm, ...), so apply your own
 * settings and call begin() after it.
 *
 *   RFM95W radio(CS, SCK, MOSI, MISO, RST, DIO0);
 *   RFM95W_test(radio);
 */
#pragma once

#include "RFM95W.h"

bool RFM95W_test(RFM95W& radio, bool verbose = false, bool transmit = true);
