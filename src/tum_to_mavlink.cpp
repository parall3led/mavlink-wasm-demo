// tum_to_mavlink.cpp — convert a TUM-format trajectory into a MAVLink v2
//                       byte stream playable by the WASM demo.
//
// Input (whitespace-separated, one pose per line, '#' starts a comment):
//   timestamp tx ty tz qx qy qz qw
//   timestamp tx ty tz qx qy qz qw Pr11 Pr12 Pr13 Pr22 Pr23 Pr33 Pt11 Pt12 Pt13 Pt22 Pt23 Pt33
//
// The first form is what `ov_msckf_replay --tum`, evo and most benchmarks
// write. The 20-column form is OpenVINS ov_eval's estimate format with the
// upper triangles of the orientation (Pr) and position (Pt) covariances.
// A line containing only `# reset` marks an estimator reset before the next
// pose; ODOMETRY output increments reset_counter there.
//
// Usage:
//   tum_to_mavlink [--odometry] input.tum output.bin
//
// Default output is LOCAL_POSITION_NED (32): position and velocity (zero at the
// first pose), time in milliseconds since the first pose. With --odometry the converter writes
// ODOMETRY (331) instead: original microsecond timestamps, orientation,
// body-frame velocity and rates, pose covariance when the input has it,
// reset_counter and estimator_type VIO. Axes are copied unchanged in both
// modes. Heartbeats at 1 Hz and pings at 2 Hz are interleaved.

#include "mavlink_v2.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace mv = mavlink_v2;

constexpr uint8_t SYSID  = 1;
constexpr uint8_t COMPID = 191;
constexpr uint8_t MAV_FRAME_BODY_FRD = 12;
constexpr uint8_t MAV_FRAME_LOCAL_FRD = 20;
constexpr uint8_t MAV_ESTIMATOR_TYPE_VIO = 3;

struct Quat { double w, x, y, z; };
struct Row {
    double t = 0, x = 0, y = 0, z = 0;
    Quat q{1, 0, 0, 0};
    bool has_cov = false;
    double cov_rot[6]{}, cov_pos[6]{};  // upper triangles 11 12 13 22 23 33
    bool reset = false;
};

static Quat conj(Quat q) { return {q.w, -q.x, -q.y, -q.z}; }
static Quat mul(Quat a, Quat b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
// Rotate v by the inverse of q: world-frame vector into the body frame.
static void to_body(Quat q, const double v[3], double out[3]) {
    const Quat p{0, v[0], v[1], v[2]};
    const Quat r = mul(mul(conj(q), p), q);
    out[0] = r.x; out[1] = r.y; out[2] = r.z;
}

template <class T> static void put(uint8_t* p, size_t off, T v) { std::memcpy(p + off, &v, sizeof v); }

static void write_frame(std::ostream& os, uint8_t& seq, uint32_t id, const uint8_t* payload, uint8_t len) {
    uint8_t buf[12 + 255];
    const uint16_t n = mv::pack(buf, sizeof(buf), id, payload, len, SYSID, COMPID, seq++);
    os.write(reinterpret_cast<const char*>(buf), n);
}
static void write_heartbeat(std::ostream& os, uint8_t& seq) {
    uint8_t payload[9] = {};
    payload[4] = 18; payload[5] = 8; payload[6] = 1; payload[7] = 4; payload[8] = 3;
    write_frame(os, seq, mv::MSG_ID_HEARTBEAT, payload, 9);
}
static void write_ping(std::ostream& os, uint8_t& seq, uint64_t t_us, uint32_t pseq) {
    uint8_t payload[14] = {};
    put(payload, 0, t_us);
    put(payload, 8, pseq);
    write_frame(os, seq, mv::MSG_ID_PING, payload, 14);
}
static void write_position(std::ostream& os, uint8_t& seq, uint32_t t_boot_ms, const Row& r, const double v[3]) {
    uint8_t payload[28] = {};
    put(payload, 0, t_boot_ms);
    const float f[6] = {float(r.x), float(r.y), float(r.z), float(v[0]), float(v[1]), float(v[2])};
    for (int i = 0; i < 6; i++) put(payload, 4 + 4 * i, f[i]);
    write_frame(os, seq, mv::MSG_ID_LOCAL_POSITION_NED, payload, 28);
}
static void write_odometry(std::ostream& os, uint8_t& seq, const Row& r, const double v_body[3],
                           const double rates[3], uint8_t reset_counter) {
    uint8_t p[mv::ODOMETRY_LEN] = {};
    put(p, 0, static_cast<uint64_t>(std::llround(r.t * 1e6)));
    const float head[13] = {float(r.x), float(r.y), float(r.z),
                            float(r.q.w), float(r.q.x), float(r.q.y), float(r.q.z),
                            float(v_body[0]), float(v_body[1]), float(v_body[2]),
                            float(rates[0]), float(rates[1]), float(rates[2])};
    for (int i = 0; i < 13; i++) put(p, 8 + 4 * i, head[i]);
    // pose_covariance: upper triangle of the 6x6 (x y z roll pitch yaw), row major.
    float pose[21] = {};
    if (r.has_cov) {
        const int pos[6] = {0, 1, 2, 6, 7, 11}, rot[6] = {15, 16, 17, 18, 19, 20};
        for (int i = 0; i < 6; i++) { pose[pos[i]] = float(r.cov_pos[i]); pose[rot[i]] = float(r.cov_rot[i]); }
    } else {
        pose[0] = std::numeric_limits<float>::quiet_NaN();  // unknown
    }
    float twist[21] = {};
    twist[0] = std::numeric_limits<float>::quiet_NaN();
    for (int i = 0; i < 21; i++) { put(p, 60 + 4 * i, pose[i]); put(p, 144 + 4 * i, twist[i]); }
    p[228] = MAV_FRAME_LOCAL_FRD;
    p[229] = MAV_FRAME_BODY_FRD;
    p[230] = reset_counter;
    p[231] = MAV_ESTIMATOR_TYPE_VIO;
    p[232] = 0;  // quality unknown
    write_frame(os, seq, mv::MSG_ID_ODOMETRY, p, mv::ODOMETRY_LEN);
}

int main(int argc, char** argv) {
    bool odometry = false;
    std::vector<std::string> paths;
    for (int i = 1; i < argc; i++) {
        if (std::strcmp(argv[i], "--odometry") == 0) odometry = true;
        else paths.emplace_back(argv[i]);
    }
    if (paths.size() != 2) {
        std::fprintf(stderr, "usage: %s [--odometry] input.tum output.bin\n", argv[0]);
        return 2;
    }
    std::ifstream in(paths[0]);
    if (!in) { std::fprintf(stderr, "cannot open %s\n", paths[0].c_str()); return 1; }

    std::vector<Row> rows;
    std::string line;
    bool pending_reset = false;
    size_t number = 0;
    while (std::getline(in, line)) {
        number++;
        const size_t hash = line.find('#');
        if (hash != std::string::npos) {
            std::istringstream comment(line.substr(hash + 1));
            std::string word, extra;
            if (comment >> word && word == "reset" && !(comment >> extra)) pending_reset = true;
            line.resize(hash);
        }
        std::istringstream ss(line);
        std::vector<double> v;
        double value;
        while (ss >> value) v.push_back(value);
        if (v.empty()) continue;
        if (!ss.eof() || (v.size() != 8 && v.size() != 20)) {
            std::fprintf(stderr, "line %zu: expected 8 or 20 numeric columns\n", number);
            return 1;
        }
        Row r;
        r.t = v[0]; r.x = v[1]; r.y = v[2]; r.z = v[3];
        const double n = std::sqrt(v[4] * v[4] + v[5] * v[5] + v[6] * v[6] + v[7] * v[7]);
        if (!(n > 1e-9) || !std::all_of(v.begin(), v.end(), [](double x) { return std::isfinite(x); })) {
            std::fprintf(stderr, "line %zu: values must be finite and the quaternion non-zero\n", number);
            return 1;
        }
        r.q = {v[7] / n, v[4] / n, v[5] / n, v[6] / n};
        if (v.size() == 20) {
            r.has_cov = true;
            for (int i = 0; i < 6; i++) { r.cov_rot[i] = v[8 + i]; r.cov_pos[i] = v[14 + i]; }
        }
        r.reset = pending_reset;
        pending_reset = false;
        rows.push_back(r);
    }
    if (rows.size() < 2) {
        std::fprintf(stderr, "need >= 2 rows, got %zu\n", rows.size());
        return 1;
    }
    std::stable_sort(rows.begin(), rows.end(), [](const Row& a, const Row& b) { return a.t < b.t; });
    for (size_t i = 1; i < rows.size(); i++) {
        if (rows[i].t == rows[i - 1].t) {
            std::fprintf(stderr, "duplicate timestamp %.9f\n", rows[i].t);
            return 1;
        }
    }

    std::ofstream out(paths[1], std::ios::binary);
    if (!out) { std::fprintf(stderr, "cannot open %s\n", paths[1].c_str()); return 1; }

    const double t0 = rows.front().t;
    uint8_t seq = 0, resets = 0;
    uint32_t pseq = 0;
    double next_hb = 0, next_ping = 0.5;

    for (size_t i = 0; i < rows.size(); i++) {
        const Row& r = rows[i];
        if (r.reset && i > 0) resets++;
        const double t = r.t - t0;
        while (t >= next_hb) { write_heartbeat(out, seq); next_hb += 1.0; }
        while (t >= next_ping) {
            write_ping(out, seq, static_cast<uint64_t>(t * 1e6), pseq++);
            next_ping += 0.5;
        }
        // Backward difference, forward at the first pose and after a reset.
        const bool forward = i == 0 || (r.reset && i + 1 < rows.size());
        const Row& a = forward ? r : rows[i - 1];
        const Row& b = forward ? rows[i + 1] : r;
        const double dt = b.t - a.t;
        const double v[3] = {(b.x - a.x) / dt, (b.y - a.y) / dt, (b.z - a.z) / dt};
        if (!odometry) {
            // LOCAL_POSITION_NED keeps its original zero velocity at the first pose.
            const double zero[3] = {0, 0, 0};
            write_position(out, seq, static_cast<uint32_t>(t * 1000.0), r, i == 0 ? zero : v);
            continue;
        }
        double v_body[3];
        to_body(r.q, v, v_body);
        Quat d = mul(conj(a.q), b.q);
        if (d.w < 0) d = {-d.w, -d.x, -d.y, -d.z};
        const double s = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
        const double angle = 2 * std::atan2(s, d.w);
        const double k = s > 1e-12 ? angle / (s * dt) : 2 / dt;
        const double rates[3] = {d.x * k, d.y * k, d.z * k};
        write_odometry(out, seq, r, v_body, rates, resets);
    }

    std::fprintf(stderr, "wrote %s  (%zu poses as %s, %u resets, %ld bytes)\n",
                 paths[1].c_str(), rows.size(), odometry ? "ODOMETRY" : "LOCAL_POSITION_NED",
                 static_cast<unsigned>(resets), static_cast<long>(out.tellp()));
    return 0;
}
