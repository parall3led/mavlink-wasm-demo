// synth_d455: a synthetic D455-style recording with exact ground truth.
//
// Renders a textured room seen by a pinhole radtan camera rigidly attached to
// an IMU that follows one of the no-mocap bench routes, and writes an OVSS v1
// sensor stream (the input of OpenVINS ov_msckf_replay) plus the true IMU
// trajectory as TUM. The camera and IMU are described by the same Kalibr YAML
// files the estimator reads, so a run is a rehearsal of the real bench session
// with a perfectly known answer. Optional errors make the true unit differ from
// its calibration, to see what a miscalibrated D455 does to the bench numbers.
//
//   synth_d455 --imucam kalibr_imucam_chain.yaml --imu kalibr_imu_chain.yaml
//              --route loop --length 20 --seed 1 --truth truth.tum > run.ovss
//
// Every route starts with 3 s still in a cradle, a 1.5 s hand shake that lets
// the OpenVINS static initializer fire (it waits for an accelerometer jolt
// after a still window), 1 s still, the motion, and 3 s still at the end:
//   still    after the shake, --hold seconds (default 60) still
//   loop     a closed rounded loop of --length metres back onto the start pose;
//            --pause S stops S seconds on a mark halfway round, straight across
//            from the start (the "mark" distance in the summary)
//   line     a straight --length metres (default 10) along the floor
//   outage   the loop with the lens covered for --cover seconds halfway
//
// The OVSS v1 format is documented in OpenVINS (zauberflote1 fork)
// ov_core/src/utils/sensor_stream.h; this is an independent writer.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;

struct V3 {
    double x = 0, y = 0, z = 0;
};
V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
V3 operator*(double s, V3 a) { return {s * a.x, s * a.y, s * a.z}; }
double dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
double norm(V3 a) { return std::sqrt(dot(a, a)); }

struct M3 {
    double m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
};
M3 operator*(const M3 &a, const M3 &b) {
    M3 r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            r.m[i][j] = 0;
            for (int k = 0; k < 3; k++) r.m[i][j] += a.m[i][k] * b.m[k][j];
        }
    return r;
}
V3 operator*(const M3 &a, V3 v) {
    return {a.m[0][0] * v.x + a.m[0][1] * v.y + a.m[0][2] * v.z, a.m[1][0] * v.x + a.m[1][1] * v.y + a.m[1][2] * v.z,
            a.m[2][0] * v.x + a.m[2][1] * v.y + a.m[2][2] * v.z};
}
M3 transpose(const M3 &a) {
    M3 r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) r.m[i][j] = a.m[j][i];
    return r;
}
M3 about(int axis, double angle) {
    M3 r;
    const double c = std::cos(angle), s = std::sin(angle);
    const int i = (axis + 1) % 3, j = (axis + 2) % 3;
    r.m[i][i] = c, r.m[i][j] = -s, r.m[j][i] = s, r.m[j][j] = c;
    return r;
}
M3 exp_so3(V3 w) {
    const double a = norm(w);
    M3 r;
    if (a < 1e-12) return r;
    const V3 k = (1 / a) * w;
    const double K[3][3] = {{0, -k.z, k.y}, {k.z, 0, -k.x}, {-k.y, k.x, 0}};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            double kk = 0;
            for (int l = 0; l < 3; l++) kk += K[i][l] * K[l][j];
            r.m[i][j] += std::sin(a) * K[i][j] + (1 - std::cos(a)) * kk;
        }
    return r;
}
V3 log_so3(const M3 &R) {
    const double c = std::clamp((R.m[0][0] + R.m[1][1] + R.m[2][2] - 1) / 2, -1.0, 1.0);
    const double a = std::acos(c);
    const V3 v{R.m[2][1] - R.m[1][2], R.m[0][2] - R.m[2][0], R.m[1][0] - R.m[0][1]};
    if (a < 1e-9) return 0.5 * v;
    return (a / (2 * std::sin(a))) * v;
}
// Hamilton quaternion x, y, z, w of a rotation matrix.
std::array<double, 4> quaternion(const M3 &R) {
    const auto &m = R.m;
    const double t = m[0][0] + m[1][1] + m[2][2];
    double x, y, z, w;
    if (t > 0) {
        const double s = 2 * std::sqrt(1 + t);
        w = s / 4, x = (m[2][1] - m[1][2]) / s, y = (m[0][2] - m[2][0]) / s, z = (m[1][0] - m[0][1]) / s;
    } else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) {
        const double s = 2 * std::sqrt(1 + m[0][0] - m[1][1] - m[2][2]);
        w = (m[2][1] - m[1][2]) / s, x = s / 4, y = (m[0][1] + m[1][0]) / s, z = (m[0][2] + m[2][0]) / s;
    } else if (m[1][1] > m[2][2]) {
        const double s = 2 * std::sqrt(1 + m[1][1] - m[0][0] - m[2][2]);
        w = (m[0][2] - m[2][0]) / s, x = (m[0][1] + m[1][0]) / s, y = s / 4, z = (m[1][2] + m[2][1]) / s;
    } else {
        const double s = 2 * std::sqrt(1 + m[2][2] - m[0][0] - m[1][1]);
        w = (m[1][0] - m[0][1]) / s, x = (m[0][2] + m[2][0]) / s, y = (m[1][2] + m[2][1]) / s, z = s / 4;
    }
    if (w < 0) x = -x, y = -y, z = -z, w = -w;
    return {x, y, z, w};
}

// ---------------------------------------------------------------- Kalibr YAML

std::string slurp(const std::string &path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot read " + path);
    std::stringstream s;
    s << in.rdbuf();
    return s.str();
}
std::vector<double> numbers(const std::string &text) {
    std::vector<double> out;
    const char *p = text.c_str();
    while (*p) {
        if (std::strchr("+-.0123456789", *p)) {
            char *end;
            const double v = std::strtod(p, &end);
            if (end != p) {
                out.push_back(v);
                p = end;
                continue;
            }
        }
        ++p;
    }
    return out;
}
// The value of `key:`, up to the end of its line, or of its next `lines` list lines.
std::string field(const std::string &text, const std::string &key, int lines = 0) {
    size_t at = 0;
    for (;;) {
        at = text.find(key + ":", at);
        if (at == std::string::npos) throw std::runtime_error("missing " + key);
        const size_t line = text.rfind('\n', at);
        const std::string before = text.substr(line == std::string::npos ? 0 : line + 1, at - (line + 1));
        if (before.find('#') == std::string::npos) break;
        at += key.size();
    }
    size_t end = text.find('\n', at);
    for (int i = 0; i < lines && end != std::string::npos; i++) end = text.find('\n', end + 1);
    return text.substr(at + key.size() + 1, end == std::string::npos ? std::string::npos : end - at - key.size() - 1);
}
std::vector<double> list(const std::string &text, const std::string &key, size_t count, int lines = 0) {
    std::string value = field(text, key, lines);
    const size_t hash = value.find('#');
    if (!lines && hash != std::string::npos) value = value.substr(0, hash);
    std::vector<double> v = numbers(value);
    if (v.size() < count) throw std::runtime_error(key + ": expected " + std::to_string(count) + " numbers");
    v.resize(count);
    return v;
}

struct Calibration {
    int width = 0, height = 0;
    double fx = 0, fy = 0, cx = 0, cy = 0;
    std::array<double, 4> k{};  // k1 k2 p1 p2
    M3 R_ci;                    // IMU to camera rotation
    V3 t_ci;                    // IMU origin in the camera frame
    double td = 0;              // t_imu = t_cam + td
    double sigma_g = 0, sigma_bg = 0, sigma_a = 0, sigma_ba = 0, gravity = 9.81;
};

Calibration read_calibration(const std::string &imucam, const std::string &imu, const std::string &config) {
    Calibration c;
    const std::string a = slurp(imucam), b = slurp(imu);
    const auto T = list(a, "T_cam_imu", 16, 4);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) c.R_ci.m[i][j] = T[4 * i + j];
    c.t_ci = {T[3], T[7], T[11]};
    const auto in = list(a, "intrinsics", 4), d = list(a, "distortion_coeffs", 4), r = list(a, "resolution", 2);
    if (field(a, "distortion_model").find("radtan") == std::string::npos ||
        field(a, "camera_model").find("pinhole") == std::string::npos)
        throw std::runtime_error("only pinhole radtan cameras are supported");
    c.fx = in[0], c.fy = in[1], c.cx = in[2], c.cy = in[3];
    std::copy(d.begin(), d.end(), c.k.begin());
    c.width = int(r[0]), c.height = int(r[1]);
    c.td = list(a, "timeshift_cam_imu", 1)[0];
    c.sigma_g = list(b, "gyroscope_noise_density", 1)[0];
    c.sigma_bg = list(b, "gyroscope_random_walk", 1)[0];
    c.sigma_a = list(b, "accelerometer_noise_density", 1)[0];
    c.sigma_ba = list(b, "accelerometer_random_walk", 1)[0];
    if (!config.empty()) c.gravity = list(slurp(config), "gravity_mag", 1)[0];
    return c;
}

// ---------------------------------------------------------------- Routes

double smooth(double x) { return x <= 0 ? 0 : x >= 1 ? 1 : x * x * x * (10 + x * (-15 + 6 * x)); }
double smooth_integral(double x) { return x <= 0 ? 0 : x >= 1 ? 0.5 + (x - 1) : x * x * x * x * (2.5 + x * (-3 + x)); }
// Zero with its first two derivatives at both ends of [0, 1].
double bump(double x) { return x <= 0 || x >= 1 ? 0 : 64 * x * x * x * (1 - x) * (1 - x) * (1 - x); }

struct Options {
    std::string route = "loop";
    double length = 0;            // metres; 20 for loops, 10 for the line
    double speed = 1.2;           // mean walking speed, m/s
    double still = 3;             // seconds still at each end
    double hold = 60;             // seconds still after the shake on the still route
    double cover = 2;             // seconds of covered lens on the outage route
    double pause = 0;             // loop only: seconds stopped on a mark halfway round
    double shake = 1;             // scale on the start-up shake (0: a smooth start)
    double height = 1.25;         // camera height above the floor, m
    double pitch = 7 * kPi / 180; // camera nose down
    double fps = 30, imu_rate = 200, t0 = 1000;
    double imu_noise = 1;         // scale on the IMU noise and bias
    bool images = true;           // false: IMU-only stream (tests)
    unsigned seed = 1, room_seed = 1, unit_seed = 1;
    double rot_error_deg = 0, pos_error_cm = 0, td_error_ms = 0, focal_error_pct = 0;
    std::string imucam, imu, config, truth, out = "-";
};

struct Pose {
    V3 p;
    M3 R;  // world from IMU; world z up
};

class Route {
public:
    explicit Route(const Options &o) : o_(o) {
        const std::string &r = o.route;
        if (r == "loop" || r == "outage") {
            length_ = o.length > 0 ? o.length : 20;
            // Rounded loop: C(u) = (A (cos u - k cos 3u), B (sin u + k sin 3u)) / (1 - k).
            double per = 0;
            const int n = 20000;
            for (int i = 0; i < n; i++) {
                const double u = 2 * kPi * (i + 0.5) / n;
                per += std::hypot(tangent(u, 1, 1 / kAspect).x, tangent(u, 1, 1 / kAspect).y) * 2 * kPi / n;
            }
            A_ = length_ / per, B_ = A_ / kAspect;
            total_ = 2 * kPi;
            if (o.pause > 0) {
                if (r != "loop") throw std::runtime_error("--pause applies to the loop route");
                legs_ = 2;
            }
            leg_ = length_ / legs_ / o.speed + kRamp;
            motion_ = legs_ * leg_ + (legs_ - 1) * o.pause;
        } else if (r == "line") {
            length_ = o.length > 0 ? o.length : 10;
            total_ = length_;
            leg_ = motion_ = length_ / o.speed + kRamp;
        } else if (r == "still") {
            motion_ = o.hold;
        } else {
            throw std::runtime_error("unknown route " + r);
        }
        duration_ = start() + motion_ + o.still;
    }
    double duration() const { return duration_; }
    double length() const { return length_; }
    // Straight-line distance from the start to the halfway mark (loops).
    double mark() const { return legs_ > 1 ? 2 * A_ : 0; }
    // The covered-lens window in route time, or an empty one.
    std::pair<double, double> covered() const {
        if (o_.route != "outage") return {0, 0};
        const double mid = start() + motion_ / 2;
        return {mid - o_.cover / 2, mid + o_.cover / 2};
    }
    // Room bounds around the route with a 3 m margin.
    std::array<double, 4> bounds() const {
        if (o_.route == "line") return {-4, length_ + 4, -4, 4};
        if (o_.route == "still") return {-4, 4, -3, 3};
        return {-A_ - 3, A_ + 3, -B_ - 3, B_ + 3};
    }

    // Route time at which the motion begins.
    double start() const { return o_.still + kShake + kSettle; }

    Pose at(double t) const {
        const double tau = t - start();  // time since motion began
        double progress = 0, walking = 0;
        if (o_.route != "still") {
            // One leg, or two separated by the pause: each ramps up, cruises and ramps down.
            const double share = total_ / legs_, V = share / (leg_ - kRamp);
            double x = tau, base = 0;
            if (legs_ > 1 && tau > leg_) {
                base = share;
                x = tau - leg_ - o_.pause;
            }
            if (x <= 0) progress = base;
            else if (x < kRamp) progress = base + V * kRamp * smooth_integral(x / kRamp), walking = smooth(x / kRamp);
            else if (x < leg_ - kRamp) progress = base + V * (x - kRamp / 2), walking = 1;
            else if (x < leg_)
                progress = base + share - V * kRamp * smooth_integral((leg_ - x) / kRamp),
                walking = smooth((leg_ - x) / kRamp);
            else progress = base + share;
        }
        V3 p{0, 0, o_.height};
        double heading = 0;
        if (o_.route == "loop" || o_.route == "outage") {
            const double u = progress;
            p.x = A_ * (std::cos(u) - kK * std::cos(3 * u)) / (1 - kK);
            p.y = B_ * (std::sin(u) + kK * std::sin(3 * u)) / (1 - kK);
            const V3 d = tangent(u, A_, B_);
            heading = std::atan2(d.y, d.x);
        } else if (o_.route == "line") {
            p.x = progress;
        }
        // The shake in the cradle: a 3 cm lift with a 3 Hz, 1.5 cm and 3 degree wobble.
        const double s = t - o_.still, b = o_.shake * bump(s / kShake), wobble = b * std::sin(2 * kPi * 3 * s);
        p.z += 0.03 * b + 0.015 * wobble;
        heading += 0.05 * wobble;
        // Handheld walking: a 1.8 Hz step bob, pitch nod and roll sway at half the step rate.
        const double f = 1.8;
        p.z += 0.025 * walking * std::sin(2 * kPi * f * t);
        const double pitch = o_.pitch + 0.015 * walking * std::sin(2 * kPi * f * t + 0.7) +
                             0.04 * b * std::sin(2 * kPi * 3 * s + 1.1);
        const double roll = 0.02 * walking * std::sin(kPi * f * t + 0.3);
        // Body frame: x forward, y left, z up. IMU (D455 optical): x right, y down, z forward.
        M3 body_imu;
        body_imu.m[0][0] = 0, body_imu.m[0][1] = 0, body_imu.m[0][2] = 1;
        body_imu.m[1][0] = -1, body_imu.m[1][1] = 0, body_imu.m[1][2] = 0;
        body_imu.m[2][0] = 0, body_imu.m[2][1] = -1, body_imu.m[2][2] = 0;
        return {p, about(2, heading) * about(1, pitch) * about(0, roll) * body_imu};
    }

private:
    static constexpr double kK = 0.1, kAspect = 1.6, kRamp = 1.5, kShake = 1.5, kSettle = 1.0;
    static V3 tangent(double u, double A, double B) {
        return {A * (-std::sin(u) + 3 * kK * std::sin(3 * u)) / (1 - kK),
                B * (std::cos(u) + 3 * kK * std::cos(3 * u)) / (1 - kK), 0};
    }
    Options o_;
    double length_ = 0, A_ = 0, B_ = 0, total_ = 0, motion_ = 0, leg_ = 0, duration_ = 0;
    int legs_ = 1;
};

// Angular velocity in the IMU frame and specific force in the IMU frame, by
// central differences of the smooth route (h = 0.1 ms).
void inertial(const Route &route, double t, double gravity, V3 &w, V3 &f) {
    const double h = 1e-4;
    const Pose a = route.at(t - h), b = route.at(t), c = route.at(t + h);
    w = (1 / (2 * h)) * log_so3(transpose(a.R) * c.R);
    const V3 acc = (1 / (h * h)) * (a.p - 2.0 * b.p + c.p);
    f = transpose(b.R) * (acc + V3{0, 0, gravity});
}

// ---------------------------------------------------------------- Room

struct Texture {
    int w = 0, h = 0;
    double texel = 0.006;  // metres per texel
    std::vector<float> data;
    float sample(double u, double v) const {
        double x = u / texel - 0.5, y = v / texel - 0.5;
        x = std::clamp(x, 0.0, w - 1.001), y = std::clamp(y, 0.0, h - 1.001);
        const int i = int(x), j = int(y);
        const double fx = x - i, fy = y - j;
        const float *r0 = &data[size_t(j) * w + i], *r1 = r0 + w;
        return float((r0[0] * (1 - fx) + r0[1] * fx) * (1 - fy) + (r1[0] * (1 - fx) + r1[1] * fx) * fy);
    }
};

// Posters, tiles and marks: random rectangles, rotated boxes and discs of
// 4-40 cm on a mid-grey ground, about 30 per square metre, lightly blurred.
Texture make_texture(double width, double height, std::mt19937_64 &rng) {
    Texture t;
    t.w = std::max(2, int(std::ceil(width / t.texel))), t.h = std::max(2, int(std::ceil(height / t.texel)));
    std::uniform_real_distribution<double> U(0, 1);
    t.data.assign(size_t(t.w) * t.h, float(100 + 60 * U(rng)));
    const int shapes = int(30 * width * height);
    for (int s = 0; s < shapes; s++) {
        const double cx = U(rng) * width, cy = U(rng) * height;
        const double size = 0.04 * std::pow(10.0, U(rng));
        const double aspect = 0.4 + 1.2 * U(rng), angle = U(rng) * kPi;
        const float value = float(15 + 225 * U(rng));
        const int kind = int(U(rng) * 3);
        const double hx = size / 2, hy = size * aspect / 2, r = std::max(hx, hy);
        const int x0 = std::max(0, int((cx - r) / t.texel)), x1 = std::min(t.w - 1, int((cx + r) / t.texel));
        const int y0 = std::max(0, int((cy - r) / t.texel)), y1 = std::min(t.h - 1, int((cy + r) / t.texel));
        const double c = std::cos(angle), sn = std::sin(angle);
        for (int y = y0; y <= y1; y++)
            for (int x = x0; x <= x1; x++) {
                const double dx = (x + 0.5) * t.texel - cx, dy = (y + 0.5) * t.texel - cy;
                bool in;
                if (kind == 0) in = std::abs(dx) <= hx && std::abs(dy) <= hy;
                else if (kind == 1) in = std::abs(c * dx + sn * dy) <= hx && std::abs(-sn * dx + c * dy) <= hy;
                else in = dx * dx + dy * dy <= hx * hx;
                if (in) t.data[size_t(y) * t.w + x] = value;
            }
    }
    std::vector<float> blurred(t.data.size());
    for (int y = 0; y < t.h; y++)
        for (int x = 0; x < t.w; x++) {
            float sum = 0;
            int n = 0;
            for (int j = std::max(0, y - 1); j <= std::min(t.h - 1, y + 1); j++)
                for (int i = std::max(0, x - 1); i <= std::min(t.w - 1, x + 1); i++) sum += t.data[size_t(j) * t.w + i], n++;
            blurred[size_t(y) * t.w + x] = sum / n;
        }
    t.data.swap(blurred);
    return t;
}

struct Room {
    double x0, x1, y0, y1, z0 = 0, z1 = 2.8;
    Texture face[6];  // -x +x -y +y floor ceiling
    Room(std::array<double, 4> b, unsigned seed) : x0(b[0]), x1(b[1]), y0(b[2]), y1(b[3]) {
        std::mt19937_64 rng(seed);
        face[0] = make_texture(y1 - y0, z1 - z0, rng);
        face[1] = make_texture(y1 - y0, z1 - z0, rng);
        face[2] = make_texture(x1 - x0, z1 - z0, rng);
        face[3] = make_texture(x1 - x0, z1 - z0, rng);
        face[4] = make_texture(x1 - x0, y1 - y0, rng);
        face[5] = make_texture(x1 - x0, y1 - y0, rng);
    }
    float shade(V3 o, V3 d) const {
        const double tx = d.x > 0 ? (x1 - o.x) / d.x : d.x < 0 ? (x0 - o.x) / d.x : 1e30;
        const double ty = d.y > 0 ? (y1 - o.y) / d.y : d.y < 0 ? (y0 - o.y) / d.y : 1e30;
        const double tz = d.z > 0 ? (z1 - o.z) / d.z : d.z < 0 ? (z0 - o.z) / d.z : 1e30;
        if (tx <= ty && tx <= tz) {
            const V3 q = o + tx * d;
            return face[d.x > 0].sample(q.y - y0, q.z - z0);
        }
        if (ty <= tz) {
            const V3 q = o + ty * d;
            return face[2 + (d.y > 0)].sample(q.x - x0, q.z - z0);
        }
        const V3 q = o + tz * d;
        return face[4 + (d.z > 0)].sample(q.x - x0, q.y - y0);
    }
};

// ---------------------------------------------------------------- OVSS v1 writer

class Ovss {
public:
    explicit Ovss(std::FILE *out) : out_(out) {
        std::setvbuf(out_, nullptr, _IOFBF, 1 << 22);
        raw("OVSS", 4);
        put<uint32_t>(1);
    }
    template <class T> void put(T v) { raw(&v, sizeof v); }  // little-endian hosts only
    void raw(const void *p, size_t n) {
        if (std::fwrite(p, 1, n, out_) != n) throw std::runtime_error("write failed");
    }
    void camera(const Calibration &c, const std::string &name) {
        put<uint8_t>('C');
        put<uint32_t>(0), put<int32_t>(c.width), put<int32_t>(c.height);
        for (double v : {c.fx, c.fy, c.cx, c.cy}) put<double>(v);
        put<uint32_t>(4);
        for (double v : c.k) put<double>(v);
        put<uint8_t>(0), put<double>(0.0);
        put<uint32_t>(uint32_t(name.size()));
        raw(name.data(), name.size());
    }
    void imu(double t, V3 w, V3 a) {
        put<uint8_t>('I');
        for (double v : {t, w.x, w.y, w.z, a.x, a.y, a.z, std::nan("")}) put<double>(v);
    }
    void frame(double t, float exposure, int w, int h, const std::vector<uint8_t> &pixels) {
        put<uint8_t>('F');
        put<uint32_t>(0), put<double>(t), put<float>(exposure), put<int64_t>(-1), put<int32_t>(w), put<int32_t>(h);
        raw(pixels.data(), pixels.size());
    }
    void end() {
        put<uint8_t>('E');
        std::fflush(out_);
    }

private:
    std::FILE *out_;
};

double arg_number(int &i, int argc, char **argv) {
    if (i + 1 >= argc) throw std::runtime_error(std::string(argv[i]) + " needs a value");
    char *end;
    const double v = std::strtod(argv[++i], &end);
    if (*end) throw std::runtime_error(std::string(argv[i - 1]) + ": not a number");
    return v;
}

int run(int argc, char **argv) {
    Options o;
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        auto text = [&]() -> std::string {
            if (i + 1 >= argc) throw std::runtime_error(a + " needs a value");
            return argv[++i];
        };
        if (a == "--imucam") o.imucam = text();
        else if (a == "--imu") o.imu = text();
        else if (a == "--config") o.config = text();
        else if (a == "--route") o.route = text();
        else if (a == "--truth") o.truth = text();
        else if (a == "--out") o.out = text();
        else if (a == "--length") o.length = arg_number(i, argc, argv);
        else if (a == "--speed") o.speed = arg_number(i, argc, argv);
        else if (a == "--hold") o.hold = arg_number(i, argc, argv);
        else if (a == "--cover") o.cover = arg_number(i, argc, argv);
        else if (a == "--pause") o.pause = arg_number(i, argc, argv);
        else if (a == "--shake-scale") o.shake = arg_number(i, argc, argv);
        else if (a == "--imu-rate") o.imu_rate = arg_number(i, argc, argv);
        else if (a == "--fps") o.fps = arg_number(i, argc, argv);
        else if (a == "--imu-noise-scale") o.imu_noise = arg_number(i, argc, argv);
        else if (a == "--no-images") o.images = false;
        else if (a == "--seed") o.seed = unsigned(arg_number(i, argc, argv));
        else if (a == "--room-seed") o.room_seed = unsigned(arg_number(i, argc, argv));
        else if (a == "--unit-seed") o.unit_seed = unsigned(arg_number(i, argc, argv));
        else if (a == "--rotation-error-deg") o.rot_error_deg = arg_number(i, argc, argv);
        else if (a == "--position-error-cm") o.pos_error_cm = arg_number(i, argc, argv);
        else if (a == "--time-error-ms") o.td_error_ms = arg_number(i, argc, argv);
        else if (a == "--focal-error-pct") o.focal_error_pct = arg_number(i, argc, argv);
        else if (a == "--help" || a == "-h") {
            std::fprintf(stderr,
                         "synth_d455 --imucam CHAIN.yaml --imu IMU.yaml [--config ESTIMATOR.yaml]\n"
                         "           [--route still|loop|line|outage] [--length M] [--speed M/S] [--hold S]\n"
                         "           [--cover S] [--pause S] [--seed N] [--room-seed N] [--unit-seed N] [--truth TRUTH.tum] [--out RUN.ovss]\n"
                         "           [--rotation-error-deg D] [--position-error-cm C] [--time-error-ms T]\n"
                         "           [--focal-error-pct P] [--imu-noise-scale S] [--no-images]\n"
                         "           [--imu-rate HZ (200)] [--fps HZ (30)] [--shake-scale S (1; 0 = smooth start)]\n");
            return 0;
        } else throw std::runtime_error("unknown option " + a);
    }
    if (o.imucam.empty() || o.imu.empty()) throw std::runtime_error("--imucam and --imu are required (see --help)");

    const Calibration believed = read_calibration(o.imucam, o.imu, o.config);
    // The true unit: the believed calibration with the requested errors, in
    // directions drawn from --unit-seed, so repeats with different --seed share
    // one miscalibrated unit, as on a real bench.
    Calibration c = believed;
    std::normal_distribution<double> N(0, 1);
    std::mt19937_64 unit(o.unit_seed);
    auto direction = [&]() {
        const V3 v{N(unit), N(unit), N(unit)};
        return (1 / norm(v)) * v;
    };
    const V3 rot_axis = direction(), pos_axis = direction();
    std::mt19937_64 rng(o.seed);
    c.R_ci = exp_so3((o.rot_error_deg * kPi / 180) * rot_axis) * believed.R_ci;
    c.t_ci = believed.t_ci + (o.pos_error_cm / 100) * pos_axis;
    c.td = believed.td + o.td_error_ms / 1000;
    c.fx *= 1 + o.focal_error_pct / 100, c.fy *= 1 + o.focal_error_pct / 100;

    const Route route(o);
    const Room room(route.bounds(), o.room_seed);

    // Undistorted viewing ray of every pixel in the true camera.
    std::vector<V3> rays(size_t(c.width) * c.height);
    for (int v = 0; v < c.height; v++)
        for (int u = 0; u < c.width; u++) {
            const double xd = (u - c.cx) / c.fx, yd = (v - c.cy) / c.fy;
            double x = xd, y = yd;
            for (int it = 0; it < 20; it++) {
                const double r2 = x * x + y * y, radial = 1 + c.k[0] * r2 + c.k[1] * r2 * r2;
                const double dx = 2 * c.k[2] * x * y + c.k[3] * (r2 + 2 * x * x);
                const double dy = c.k[2] * (r2 + 2 * y * y) + 2 * c.k[3] * x * y;
                x = (xd - dx) / radial, y = (yd - dy) / radial;
            }
            rays[size_t(v) * c.width + u] = {x, y, 1};
        }
    const M3 R_ic = transpose(c.R_ci);
    const V3 camera_in_imu = -1.0 * (R_ic * c.t_ci);

    std::FILE *out = o.out == "-" ? stdout : std::fopen(o.out.c_str(), "wb");
    if (!out) throw std::runtime_error("cannot write " + o.out);
    Ovss ovss(out);
    ovss.camera(believed, "synthetic_d455");

    // IMU noise and biases: discrete white noise sigma * sqrt(rate), biases random walks.
    const double dt = 1 / o.imu_rate;
    const double scale = o.imu_noise;
    V3 bg = scale * V3{0.002 * N(rng), 0.002 * N(rng), 0.002 * N(rng)};
    V3 ba = scale * V3{0.02 * N(rng), 0.02 * N(rng), 0.02 * N(rng)};
    const double wg = scale * c.sigma_g / std::sqrt(dt), wa = scale * c.sigma_a / std::sqrt(dt);
    const double rg = scale * c.sigma_bg * std::sqrt(dt), ra = scale * c.sigma_ba * std::sqrt(dt);

    std::FILE *truth = nullptr;
    if (!o.truth.empty()) {
        truth = std::fopen(o.truth.c_str(), "w");
        if (!truth) throw std::runtime_error("cannot write " + o.truth);
        std::fprintf(truth, "# synth_d455 truth: IMU pose in a gravity-aligned world (z up), Hamilton x y z w\n");
    }

    const long truth_stride = std::max(1l, std::lround(o.imu_rate / 100));  // truth at about 100 Hz
    const auto cover = route.covered();
    const double end = route.duration();
    // Frames whose camera-clock stamp falls within the IMU stream.
    const long n_imu = long(std::floor(end * o.imu_rate));
    const long n_frames = o.images ? long(std::floor((n_imu * (1 / o.imu_rate) + c.td) * o.fps - 0.5)) : -1;
    std::vector<uint8_t> pixels(size_t(c.width) * c.height);
    uint64_t noise = 0x9E3779B97F4A7C15ull ^ o.seed;
    auto uniform = [&noise]() {
        noise ^= noise << 13, noise ^= noise >> 7, noise ^= noise << 17;
        return double(noise >> 11) * (1.0 / 9007199254740992.0);
    };
    long i = 0, k = 0;
    while (i <= n_imu || k <= n_frames) {
        const double t_imu = i * dt;
        // Frame k is exposed at true time k / fps and stamped on the camera clock.
        const double t_frame = (k + 0.5) / o.fps;
        const double stamp = t_frame - c.td;
        if (i <= n_imu && (k > n_frames || t_imu <= stamp)) {
            V3 w, f;
            inertial(route, t_imu, c.gravity, w, f);
            ovss.imu(o.t0 + t_imu, V3{w.x + bg.x + wg * N(rng), w.y + bg.y + wg * N(rng), w.z + bg.z + wg * N(rng)},
                     V3{f.x + ba.x + wa * N(rng), f.y + ba.y + wa * N(rng), f.z + ba.z + wa * N(rng)});
            bg = bg + V3{rg * N(rng), rg * N(rng), rg * N(rng)};
            ba = ba + V3{ra * N(rng), ra * N(rng), ra * N(rng)};
            if (truth && i % truth_stride == 0) {
                const Pose p = route.at(t_imu);
                const auto q = quaternion(p.R);
                std::fprintf(truth, "%.6f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n", o.t0 + t_imu, p.p.x, p.p.y, p.p.z, q[0],
                             q[1], q[2], q[3]);
            }
            i++;
        } else {
            const bool covered = t_frame >= cover.first && t_frame < cover.second;
            const Pose p = route.at(t_frame);
            const M3 R_wc = p.R * R_ic;
            const V3 origin = p.p + p.R * camera_in_imu;
            for (size_t n = 0; n < pixels.size(); n++) {
                const double gauss = (uniform() + uniform() + uniform() + uniform() - 2) * 1.732 * 1.5;
                const double value = covered ? 4 + gauss : room.shade(origin, R_wc * rays[n]) + gauss;
                pixels[n] = uint8_t(std::clamp(std::lround(value), 0l, 255l));
            }
            ovss.frame(o.t0 + stamp, 0.005f, c.width, c.height, pixels);
            k++;
        }
    }
    ovss.end();
    if (out != stdout) std::fclose(out);
    if (truth) std::fclose(truth);
    std::fprintf(stderr,
                 "{\"route\":\"%s\",\"duration\":%.3f,\"length\":%.3f,\"mark\":%.6f,\"frames\":%ld,\"imu\":%ld,\"t0\":%.3f,"
                 "\"covered\":[%.3f,%.3f],\"td\":%.6f,\"rotation_error_deg\":%g,\"position_error_cm\":%g,"
                 "\"time_error_ms\":%g,\"focal_error_pct\":%g,\"T_cam_imu\":[%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,"
                 "%.9f,%.9f,%.9f,%.9f]}\n",
                 o.route.c_str(), end, route.length(), route.mark(), k, i, o.t0, cover.first ? o.t0 + cover.first : 0,
                 cover.second ? o.t0 + cover.second : 0, c.td, o.rot_error_deg, o.pos_error_cm, o.td_error_ms,
                 o.focal_error_pct, c.R_ci.m[0][0], c.R_ci.m[0][1], c.R_ci.m[0][2], c.t_ci.x, c.R_ci.m[1][0], c.R_ci.m[1][1],
                 c.R_ci.m[1][2], c.t_ci.y, c.R_ci.m[2][0], c.R_ci.m[2][1], c.R_ci.m[2][2], c.t_ci.z);
    return 0;
}

}  // namespace

int main(int argc, char **argv) {
    try {
        return run(argc, argv);
    } catch (const std::exception &e) {
        std::fprintf(stderr, "synth_d455: %s\n", e.what());
        return 1;
    }
}
