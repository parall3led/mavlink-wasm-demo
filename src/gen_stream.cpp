// gen_stream.cpp — synthetic MAVLink v2 byte stream generator for the demo.
//
// Same header, same CRC code, as the WASM parser — so every byte this writes
// parses cleanly in the browser. Three motion profiles to toggle between:
//
//   figure8    — lemniscate of Bernoulli, 10 m scale, 40 s, aggressive turns
//   waypoints  — indoor room traversal between 5 corner waypoints, 60 s
//   hover      — hover 5 s, 5 m translate, hover 5 s, 5 m translate back
//
// All profiles emit position @ 50 Hz, heartbeat @ 1 Hz, ping @ 2 Hz.
//
// Usage:
//   gen_stream [--profile figure8|waypoints|hover] [--out path]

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
constexpr double   POS_HZ       = 50.0;
constexpr double   HEARTBEAT_HZ = 1.0;
constexpr double   PING_HZ      = 2.0;

struct Pose { double x, y, z; };

// ---- motion profiles ------------------------------------------------------
//   Each returns {x, y, z} in NED metres (z positive down).

static Pose figure8(double t) {
    const double a = 10.0;
    const double u = 0.4 * t;                     // ~1 loop / 15 s
    const double den = 1.0 + std::sin(u) * std::sin(u);
    return {a * std::cos(u) / den,
            a * std::sin(u) * std::cos(u) / den,
            -2.0 - 0.3 * std::sin(0.8 * t)};
}

// Smooth Catmull-Rom-ish spline between 5 indoor-room waypoints.
// Represents a realistic D455 handheld / small-drone indoor flight.
static Pose waypoints(double t, double duration) {
    static const Pose wps[] = {
        { 0.0,  0.0, -1.0},   // start at origin, 1 m up
        { 4.0,  0.0, -1.5},
        { 4.0,  4.0, -2.0},   // peak altitude at far corner
        {-2.0,  4.0, -1.5},
        {-2.0, -1.0, -1.0},
        { 0.0,  0.0, -1.0},   // return home
    };
    const int N = sizeof(wps) / sizeof(wps[0]);
    const double u = (t / duration) * (N - 1);
    const int    i = std::min(static_cast<int>(u), N - 2);
    const double f = u - i;
    // cosine ease for gentle accel at every waypoint
    const double w = 0.5 - 0.5 * std::cos(f * M_PI);
    return { wps[i].x * (1 - w) + wps[i + 1].x * w,
             wps[i].y * (1 - w) + wps[i + 1].y * w,
             wps[i].z * (1 - w) + wps[i + 1].z * w };
}

// Hover → translate → hover → translate back. Good for demonstrating the
// MSCKF's handling of long stationary periods (which is where naïve VIO
// implementations typically fail).
static Pose hover(double t) {
    const double z = -1.5;
    if (t < 5.0)                  return { 0.0, 0.0, z };
    if (t < 10.0)                 return { (t - 5.0) * (5.0 / 5.0), 0.0, z };
    if (t < 15.0)                 return { 5.0, 0.0, z };
    if (t < 20.0)                 return { 5.0 - (t - 15.0) * 1.0, 0.0, z };
    return { 0.0, 0.0, z };
}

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
    std::string profile = "figure8";
    std::string out_path;
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if      (a == "--profile" && i + 1 < argc) profile  = argv[++i];
        else if (a == "--out"     && i + 1 < argc) out_path = argv[++i];
        else {
            std::fprintf(stderr, "usage: %s [--profile figure8|waypoints|hover] [--out path]\n", argv[0]);
            return 2;
        }
    }
    double duration = 0;
    if      (profile == "figure8")   duration = 40.0;
    else if (profile == "waypoints") duration = 60.0;
    else if (profile == "hover")     duration = 25.0;
    else { std::fprintf(stderr, "unknown profile: %s\n", profile.c_str()); return 2; }

    if (out_path.empty()) out_path = "stream_" + profile + ".bin";

    std::ofstream os(out_path, std::ios::binary);
    if (!os) { std::fprintf(stderr, "cannot open %s\n", out_path.c_str()); return 1; }

    uint8_t seq = 0;
    uint32_t ping_seq = 0;

    const double dt = 1.0 / POS_HZ;
    const double heartbeat_period = 1.0 / HEARTBEAT_HZ;
    const double ping_period      = 1.0 / PING_HZ;
    double next_hb = 0, next_ping = 0.5;

    Pose prev{0, 0, 0};
    bool have_prev = false;

    for (double t = 0; t < duration; t += dt) {
        if (t >= next_hb)   { write_heartbeat(os, seq); next_hb += heartbeat_period; }
        if (t >= next_ping) {
            uint64_t us = static_cast<uint64_t>(t * 1e6);
            write_ping(os, seq, us, ping_seq++);
            next_ping += ping_period;
        }

        Pose p =
            profile == "figure8"   ? figure8(t)              :
            profile == "waypoints" ? waypoints(t, duration)  :
                                     hover(t);
        const double vx = have_prev ? (p.x - prev.x) / dt : 0.0;
        const double vy = have_prev ? (p.y - prev.y) / dt : 0.0;
        const double vz = have_prev ? (p.z - prev.z) / dt : 0.0;
        prev = p; have_prev = true;

        write_position(os, seq, static_cast<uint32_t>(t * 1000.0),
                       static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z),
                       static_cast<float>(vx), static_cast<float>(vy), static_cast<float>(vz));
    }

    std::fprintf(stderr, "wrote %s (%s, %ld bytes)\n",
                 out_path.c_str(), profile.c_str(), static_cast<long>(os.tellp()));
    return 0;
}
