/**
 * TelemetryPacket.h - The radio downlink packet, shared by the flight computer (sender) and the
 * ground station (receiver, AFSElec/Code/GroundStation). Header-only, no dependencies.
 *
 * 43 bytes, little-endian, fixed-point integers (both ends are RP2350, but the byte layout is
 * written out explicitly so it does not depend on struct packing):
 *
 *   off size  field          unit / scale                  range
 *    0   1    magic          TELEMETRY_MAGIC (0xAF)
 *    1   1    version        TELEMETRY_VERSION
 *    2   2    seq            packet counter (wraps)        gaps = lost packets
 *    4   4    timeMs         ms since navigation started
 *    8   1    status         TLM_* bits below
 *    9  12    x, y, z        EKF position N, E, D, cm      +-21000 km
 *   21   4    altitude       EKF altitude (up), cm         +-21000 km
 *   25   6    vx, vy, vz     EKF velocity N, E, D, 0.1 m/s +-3276 m/s
 *   31   6    ax, ay, az     accelerometer, IMU axes, 0.01 g  +-327 g (bias-corrected
 *                            specific force, the KX134 blended in above 13 g)
 *   37   6    roll, pitch, yaw  EKF rocket angles, 0.01 deg   +-327 deg
 *   43        (end; total 43 bytes)
 */
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <string.h>

constexpr uint8_t TELEMETRY_MAGIC   = 0xAF;
constexpr uint8_t TELEMETRY_VERSION = 1;
constexpr size_t  TELEMETRY_PACKET_BYTES = 43;

/** status byte */
enum : uint8_t {
    TLM_STATE_MASK  = 0x07,   // bits 0-2: flight state 0 LAUNCHPAD, 1 POWERED_ASCENT, 2 CRUISING, 3 DESCENT, 4 LANDED
    TLM_NAVIGATING  = 1 << 3, // aligned and navigating (0 = still aligning: keep the rocket still)
    TLM_HIGH_G      = 1 << 4, // the KX134 high-g accelerometer is in use (> ~14 g)
    TLM_BARO_LOCKED = 1 << 5, // barometer ignored by the EKF (transonic)
    TLM_ROLL_TEST   = 1 << 6, // roll test running (fin tabs moving)
    TLM_LOGGING_OK  = 1 << 7, // SD card log open with no write errors
};

/** Decoded packet, in SI-ish units. */
struct Telemetry {
    uint16_t seq = 0;
    uint32_t timeMs = 0;
    uint8_t  status = 0;
    float x = 0, y = 0, z = 0;           // m, north / east / down from the start position
    float altitude = 0;                  // m, up
    float vx = 0, vy = 0, vz = 0;        // m/s, north / east / down
    float ax = 0, ay = 0, az = 0;        // g
    float roll = 0, pitch = 0, yaw = 0;  // deg

    uint8_t flightState() const { return status & TLM_STATE_MASK; }
};

namespace tlm_detail {
inline void put16(uint8_t*& p, int32_t v) {
    if (v > 32767) v = 32767;
    if (v < -32768) v = -32768;
    const uint16_t u = (uint16_t)(int16_t)v;
    *p++ = (uint8_t)u; *p++ = (uint8_t)(u >> 8);
}
inline void put32(uint8_t*& p, uint32_t u) {
    *p++ = (uint8_t)u; *p++ = (uint8_t)(u >> 8); *p++ = (uint8_t)(u >> 16); *p++ = (uint8_t)(u >> 24);
}
inline int32_t scale(float v, float k) {   // round, clamp to int32, NaN -> 0
    if (!(v == v)) return 0;
    const float s = v * k;
    if (s > 2.1e9f) return 2100000000;
    if (s < -2.1e9f) return -2100000000;
    return (int32_t)(s < 0 ? s - 0.5f : s + 0.5f);
}
inline uint16_t get16(const uint8_t*& p) { uint16_t u = (uint16_t)(p[0] | (p[1] << 8)); p += 2; return u; }
inline uint32_t get32(const uint8_t*& p) {
    uint32_t u = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    p += 4;
    return u;
}
} // namespace tlm_detail

/** Writes the packet into buf (at least TELEMETRY_PACKET_BYTES). Returns the length. */
inline size_t telemetryEncode(const Telemetry& t, uint8_t* buf)
{
    using namespace tlm_detail;
    uint8_t* p = buf;
    *p++ = TELEMETRY_MAGIC;
    *p++ = TELEMETRY_VERSION;
    *p++ = (uint8_t)t.seq; *p++ = (uint8_t)(t.seq >> 8);
    put32(p, t.timeMs);
    *p++ = t.status;
    put32(p, (uint32_t)scale(t.x, 100.0f));
    put32(p, (uint32_t)scale(t.y, 100.0f));
    put32(p, (uint32_t)scale(t.z, 100.0f));
    put32(p, (uint32_t)scale(t.altitude, 100.0f));
    put16(p, scale(t.vx, 10.0f));   put16(p, scale(t.vy, 10.0f));    put16(p, scale(t.vz, 10.0f));
    put16(p, scale(t.ax, 100.0f));  put16(p, scale(t.ay, 100.0f));   put16(p, scale(t.az, 100.0f));
    put16(p, scale(t.roll, 100.0f)); put16(p, scale(t.pitch, 100.0f)); put16(p, scale(t.yaw, 100.0f));
    return (size_t)(p - buf);
}

/** Decodes a received packet. False if the length, magic or version is wrong. */
inline bool telemetryDecode(const uint8_t* buf, size_t len, Telemetry& t)
{
    using namespace tlm_detail;
    if (len != TELEMETRY_PACKET_BYTES || buf[0] != TELEMETRY_MAGIC || buf[1] != TELEMETRY_VERSION) return false;
    const uint8_t* p = buf + 2;
    t.seq = get16(p);
    t.timeMs = get32(p);
    t.status = *p++;
    t.x = (int32_t)get32(p) * 0.01f;
    t.y = (int32_t)get32(p) * 0.01f;
    t.z = (int32_t)get32(p) * 0.01f;
    t.altitude = (int32_t)get32(p) * 0.01f;
    t.vx = (int16_t)get16(p) * 0.1f;  t.vy = (int16_t)get16(p) * 0.1f;  t.vz = (int16_t)get16(p) * 0.1f;
    t.ax = (int16_t)get16(p) * 0.01f; t.ay = (int16_t)get16(p) * 0.01f; t.az = (int16_t)get16(p) * 0.01f;
    t.roll = (int16_t)get16(p) * 0.01f; t.pitch = (int16_t)get16(p) * 0.01f; t.yaw = (int16_t)get16(p) * 0.01f;
    return true;
}

static_assert(TELEMETRY_PACKET_BYTES == 1 + 1 + 2 + 4 + 1 + 4 * 4 + 3 * 2 * 3, "packet layout");
