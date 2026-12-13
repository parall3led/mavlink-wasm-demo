#include "../adapters/trajectory_csv.hpp"
#include <iostream>

struct Stamp { int sec; unsigned nanosec; };
struct Header { Stamp stamp; };
struct Point { double x, y, z; };
struct Pose { Point position; };
struct PoseStamped { Header header; Pose pose; };
struct Odometry { Header header; struct { Pose pose; } pose; };

int main() {
    trajectory_lab::CsvWriter writer(std::cout);
    writer.append(10, 0, 0, 0);
    PoseStamped pose{};
    pose.header.stamp = {10, 125000000};
    pose.pose.position = {0.1, -1, 3};
    writer.pose_stamped(pose);
    Odometry odom{};
    odom.header.stamp = {10, 250000000};
    odom.pose.pose.position = {0.2, -2, 6};
    writer.odometry(odom);
    try {
        writer.odometry(odom);
        return 1;
    } catch (const std::invalid_argument&) {
        return 0;
    }
}
