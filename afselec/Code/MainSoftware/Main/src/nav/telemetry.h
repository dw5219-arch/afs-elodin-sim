/**
 * telemetry.h - Radio downlink during navigation: sends the latest EKF state over the RFM95W as
 * often as the radio allows (one packet starts the moment the previous one has gone out).
 *
 * Packet format: lib/Telemetry/TelemetryPacket.h (shared with the ground station).
 * The nav logger (core 1) hands every nav row to telemetryUpdate(); the telemetry task (core 1)
 * always sends the newest one, so the radio never falls behind - it just skips rows.
 */
#pragma once

#include "shared.h"

/** Called by the nav logger with every row. */
void telemetryUpdate(const NavRow& r, bool loggingOk);

/** Starts the telemetry task (only if RADIO_ENABLED, TELEMETRY_ENABLED and the radio started). */
void startTelemetry();

/** Packets sent so far. */
uint32_t telemetrySent();
