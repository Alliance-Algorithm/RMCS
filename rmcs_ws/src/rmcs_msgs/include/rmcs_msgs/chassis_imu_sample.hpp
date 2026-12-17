#pragma once

#include <eigen3/Eigen/Geometry>
#include <rmcs_msgs/board_clock.hpp>

namespace rmcs_msgs {

struct ChassisImuSample {
    // Body-to-world attitude at gyro_timestamp. Both vectors use the chassis axes.
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d gyro_body = Eigen::Vector3d::Zero();  // rad/s
    Eigen::Vector3d accel_body = Eigen::Vector3d::Zero(); // Specific force, m/s^2
    BoardClock::time_point gyro_timestamp{};
    BoardClock::time_point accel_timestamp{};
    bool gyro_valid = false;
    bool accel_valid = false;
};

} // namespace rmcs_msgs
