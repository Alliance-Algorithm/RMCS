#pragma once

#include <array>
#include <chrono>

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

    // Host reception times. A default time point means no real sample has arrived yet.
    std::chrono::steady_clock::time_point gyro_received{};
    std::chrono::steady_clock::time_point accel_received{};
    std::array<std::chrono::steady_clock::time_point, 4> wheel_received{}; // LF, LB, RB, RF
};

} // namespace rmcs_msgs
