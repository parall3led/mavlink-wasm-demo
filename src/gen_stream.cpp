// gen_stream.cpp — generates a synthetic MAVLink v2 byte stream for the demo.
//
// Same header, same CRC code, as the WASM parser — so the stream this writes
// is guaranteed to parse cleanly in the browser.
//
// The simulated vehicle flies a figure-8 at ~2 m altitude, 40 s total, 50 Hz
// position updates interleaved with 1 Hz heartbeats and 2 Hz pings.

#include "mavlink_v2.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <fstream>

namespace mv = mavlink_v2;

constexpr uint8_t  SYSID        = 1;
constexpr uint8_t  COMPID       = 191;  // onboard controller
constexpr double   DURATION_S   = 40.0;
constexpr double   POS_HZ       = 50.0;
constexpr double   HEARTBEAT_HZ = 1.0;
constexpr double   PING_HZ      = 2.0;

static void write_heartbeat(std::ostream& os, uint8_t& seq) {
    uint8_t payload[9] = {};
    payload[4] = 18;  // ONBOARD_CONTROLLER
    payload[5] = 8;   // autopilot INVALID
    payload[6] = 1;   // CUSTOM_MODE_ENABLED
    payload[7] = 4;   // STATE_ACTIVE
    payload[8] = 3;   // mavlink_version
    uint8_t buf[32];
    uint16_t n = mv::pack(buf, sizeof(buf), mv::MSG_ID_HEARTBEAT,
                          payload, 9, SYSID, COMPID, seq++);
    os.write(reinterpret_cast<const char*>(buf), n);
}

static void write_ping(std::ostream& os, uint8_t& seq, uint64_t t_us, uint32_t ping_seq) {
    uint8_t payload[14] = {};
    std::memcpy(&payload[0], &t_us,     8);
    std::memcpy(&payload[8], &ping_seq, 4);
    uint8_t buf[32];
    uint16_t n = mv::pack(buf, sizeof(buf), mv::MSG_ID_PING,
                          payload, 14, SYSID, COMPID, seq++);
    os.write(reinterpret_cast<const char*>(buf), n);
}

static void write_position(std::ostream& os, uint8_t& seq,
                           uint32_t t_boot_ms,
                           float x, float y, float z,
                           float vx, float vy, float vz) {
    uint8_t payload[28] = {};
    std::memcpy(&payload[0],  &t_boot_ms, 4);
    std::memcpy(&payload[4],  &x,  4);
    std::memcpy(&payload[8],  &y,  4);
    std::memcpy(&payload[12], &z,  4);
    std::memcpy(&payload[16], &vx, 4);
    std::memcpy(&payload[20], &vy, 4);
    std::memcpy(&payload[24], &vz, 4);
    uint8_t buf[64];
    uint16_t n = mv::pack(buf, sizeof(buf), mv::MSG_ID_LOCAL_POSITION_NED,
                          payload, 28, SYSID, COMPID, seq++);
    os.write(reinterpret_cast<const char*>(buf), n);
}

int main(int argc, char** argv) {
    const char* out_path = (argc > 1) ? argv[1] : "stream.bin";
    std::ofstream os(out_path, std::ios::binary);
    if (!os) { std::fprintf(stderr, "cannot open %s\n", out_path); return 1; }

    uint8_t seq = 0;
    uint32_t ping_seq = 0;

    double dt = 1.0 / POS_HZ;
    double heartbeat_period = 1.0 / HEARTBEAT_HZ;
    double ping_period      = 1.0 / PING_HZ;
    double next_hb = 0, next_ping = 0.5;

    // Figure-8 (lemniscate of Bernoulli): r^2 = a^2 * cos(2t)
    // Parametric: x = a*cos(t)/(1+sin^2(t)), y = a*sin(t)*cos(t)/(1+sin^2(t))
    const double a = 10.0;  // meters

    for (double t = 0; t < DURATION_S; t += dt) {
        if (t >= next_hb)   { write_heartbeat(os, seq); next_hb += heartbeat_period; }
        if (t >= next_ping) {
            uint64_t us = static_cast<uint64_t>(t * 1e6);
            write_ping(os, seq, us, ping_seq++);
            next_ping += ping_period;
        }

        const double u    = 0.4 * t;                      // ~1 loop per 15 s
        const double den  = 1.0 + std::sin(u) * std::sin(u);
        const double x    = a * std::cos(u) / den;
        const double y    = a * std::sin(u) * std::cos(u) / den;
        const double z    = -2.0 - 0.3 * std::sin(0.8 * t);  // NED → down positive; hover ~2 m up
        // crude finite-diff velocities (fine for a demo)
        static double px = x, py = y, pz = z;
        const double vx = (x - px) / dt;
        const double vy = (y - py) / dt;
        const double vz = (z - pz) / dt;
        px = x; py = y; pz = z;

        write_position(os, seq,
                       static_cast<uint32_t>(t * 1000.0),
                       static_cast<float>(x), static_cast<float>(y), static_cast<float>(z),
                       static_cast<float>(vx), static_cast<float>(vy), static_cast<float>(vz));
    }

    std::fprintf(stderr, "wrote %s (%ld bytes)\n", out_path, static_cast<long>(os.tellp()));
    return 0;
}
