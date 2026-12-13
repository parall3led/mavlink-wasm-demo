// tum_to_mavlink.cpp — convert a TUM-format trajectory into a MAVLink v2
//                       byte stream playable by the WASM demo.
//
// Input format (whitespace-separated, one pose per line, comments '#'):
//   timestamp tx ty tz qx qy qz qw
//
// This is exactly what OpenVINS's `ov_msckf_replay --tum` emits, what evo
// speaks, and what every VIO benchmark publishes. Drop the output of any
// VIO run through this and you can visualize it in the browser demo.
//
// Usage:
//   tum_to_mavlink input.tum output.bin
//
// Flags the stream at 50 Hz if the input is denser, otherwise emits one
// LOCAL_POSITION_NED per input row with heartbeats @ 1 Hz and pings @ 2 Hz
// interleaved in real time.

#include "mavlink_v2.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace mv = mavlink_v2;

constexpr uint8_t SYSID  = 1;
constexpr uint8_t COMPID = 191;

struct Row { double t; double x, y, z; };

static void write_heartbeat(std::ostream& os, uint8_t& seq) {
    uint8_t payload[9] = {};
    payload[4] = 18; payload[5] = 8; payload[6] = 1; payload[7] = 4; payload[8] = 3;
    uint8_t buf[32];
    uint16_t n = mv::pack(buf, sizeof(buf), mv::MSG_ID_HEARTBEAT,
                          payload, 9, SYSID, COMPID, seq++);
    os.write(reinterpret_cast<const char*>(buf), n);
}
static void write_ping(std::ostream& os, uint8_t& seq, uint64_t t_us, uint32_t pseq) {
    uint8_t payload[14] = {};
    std::memcpy(&payload[0], &t_us, 8);
    std::memcpy(&payload[8], &pseq, 4);
    uint8_t buf[32];
    uint16_t n = mv::pack(buf, sizeof(buf), mv::MSG_ID_PING,
                          payload, 14, SYSID, COMPID, seq++);
    os.write(reinterpret_cast<const char*>(buf), n);
}
static void write_position(std::ostream& os, uint8_t& seq, uint32_t t_boot_ms,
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
    if (argc != 3) {
        std::fprintf(stderr, "usage: %s input.tum output.bin\n", argv[0]);
        return 2;
    }
    std::ifstream in(argv[1]);
    if (!in) { std::fprintf(stderr, "cannot open %s\n", argv[1]); return 1; }

    std::vector<Row> rows;
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream ss(line);
        Row r;
        double qx, qy, qz, qw;
        if (!(ss >> r.t >> r.x >> r.y >> r.z >> qx >> qy >> qz >> qw)) continue;
        rows.push_back(r);
    }
    if (rows.size() < 2) {
        std::fprintf(stderr, "need >= 2 rows, got %zu\n", rows.size());
        return 1;
    }
    std::sort(rows.begin(), rows.end(),
              [](const Row& a, const Row& b) { return a.t < b.t; });

    std::ofstream out(argv[2], std::ios::binary);
    if (!out) { std::fprintf(stderr, "cannot open %s\n", argv[2]); return 1; }

    const double t0 = rows.front().t;
    uint8_t seq = 0;
    uint32_t pseq = 0;
    double next_hb = 0, next_ping = 0.5;

    for (size_t i = 0; i < rows.size(); i++) {
        const double t = rows[i].t - t0;
        while (t >= next_hb) {
            write_heartbeat(out, seq); next_hb += 1.0;
        }
        while (t >= next_ping) {
            write_ping(out, seq, static_cast<uint64_t>(t * 1e6), pseq++);
            next_ping += 0.5;
        }

        float vx = 0, vy = 0, vz = 0;
        if (i > 0) {
            const double dt = std::max(1e-6, rows[i].t - rows[i - 1].t);
            vx = static_cast<float>((rows[i].x - rows[i - 1].x) / dt);
            vy = static_cast<float>((rows[i].y - rows[i - 1].y) / dt);
            vz = static_cast<float>((rows[i].z - rows[i - 1].z) / dt);
        }
        write_position(out, seq, static_cast<uint32_t>(t * 1000.0),
                       static_cast<float>(rows[i].x),
                       static_cast<float>(rows[i].y),
                       static_cast<float>(rows[i].z),
                       vx, vy, vz);
    }

    std::fprintf(stderr, "wrote %s  (%zu poses, %ld bytes)\n",
                 argv[2], rows.size(), static_cast<long>(out.tellp()));
    return 0;
}
