#pragma once

#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <ostream>
#include <stdexcept>

namespace trajectory_lab {

// Give the writer an exclusive stream and feed it one trajectory in one fixed frame.
class CsvWriter {
    std::ostream& out_;
    double last_ = -std::numeric_limits<double>::infinity();

public:
    explicit CsvWriter(std::ostream& out) : out_(out) {
        out_.imbue(std::locale::classic());
        out_ << std::defaultfloat << std::setprecision(std::numeric_limits<double>::max_digits10)
             << "timestamp,x,y,z\n";
        if (!out_) throw std::runtime_error("cannot write CSV header");
    }

    void append(double seconds, double x, double y, double z) {
        if (!std::isfinite(seconds) || seconds <= last_ ||
            !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
            throw std::invalid_argument("expected increasing seconds and finite XYZ");
        out_ << seconds << ',' << x << ',' << y << ',' << z << '\n';
        if (!out_) throw std::runtime_error("cannot write CSV pose");
        last_ = seconds;
    }

    // ROS 2 builtin_interfaces::msg::Time and geometry_msgs::msg::Point.
    template<class Stamp, class Point>
    void append(const Stamp& stamp, const Point& position) {
        if (stamp.nanosec >= 1000000000u) throw std::invalid_argument("invalid nanoseconds");
        append(static_cast<double>(stamp.sec) + stamp.nanosec * 1e-9,
               position.x, position.y, position.z);
    }

    template<class Odometry>
    void odometry(const Odometry& msg) { append(msg.header.stamp, msg.pose.pose.position); }

    template<class PoseStamped>
    void pose_stamped(const PoseStamped& msg) { append(msg.header.stamp, msg.pose.position); }
};

} // namespace trajectory_lab
