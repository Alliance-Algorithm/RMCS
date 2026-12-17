#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <utility>

#include <eigen3/Eigen/Geometry>
#include <rmcs_msgs/chassis_imu_sample.hpp>
#include <rmcs_utility/ring_buffer.hpp>

namespace rmcs_core::controller::chassis {

// Wheels are always ordered LF, LB, RB, RF. Keep the wheel-only projection independent of the IMU.
inline Eigen::Vector3d
    omni_wheel_odometry(const Eigen::Vector4d& w, double wheel_radius, double span) {
    return (-std::numbers::sqrt2 * wheel_radius / 4.0)
         * Eigen::Vector3d{-w[0] - w[1] + w[2] + w[3], w[0] - w[1] - w[2] + w[3], w.sum() / span};
}

class SlipObserver {
    using BoardTime = rmcs_msgs::BoardClock::time_point;
    using HostTime = std::chrono::steady_clock::time_point;

public:
    struct Config {
        Eigen::Vector3d imu_position = Eigen::Vector3d::Zero(); // Centre to IMU, body axes, m
        Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();    // rad/s
        Eigen::Vector3d accel_bias = Eigen::Vector3d::Zero();   // m/s²
        double window_ms = 50.0;
        double gyro_filter_cutoff = 40.0;
        double accel_filter_cutoff = 30.0;
    };

    struct Result {
        Eigen::Vector2d diagonal = Eigen::Vector2d::Zero();     // Mean slip of LF/RB and LB/RF, m/s
        Eigen::Vector2d translation = Eigen::Vector2d::Zero();  // Change in slip, body axes, m/s
        double dt = 0.0;
        bool gyro_valid = false;
        bool translation_valid = false;
    };

    SlipObserver(const Config& config, double wheel_radius, double span)
        : config_(config)
        , wheel_radius_(wheel_radius)
        , span_(span) {
        if (!(config.window_ms >= 10 && config.window_ms <= 200)
            || !(config.gyro_filter_cutoff > 0 && config.gyro_filter_cutoff <= 500)
            || !(config.accel_filter_cutoff > 0 && config.accel_filter_cutoff <= 500)
            || !config.imu_position.allFinite() || !config.gyro_bias.allFinite()
            || !config.accel_bias.allFinite())
            throw std::invalid_argument("Invalid omni wheel slip observer parameters");
    }

    void reset() {
        window_.clear();
        filtered_.setZero();
        result_ = {};
        previous_received_ = {};
    }

    Result update(
        const rmcs_msgs::ChassisImuSample& imu, const Eigen::Vector4d& velocities, HostTime now) {
        const auto fresh = [now](HostTime t) {
            return t != HostTime{} && t <= now && now - t <= timeout_;
        };
        const double offset = seconds(imu.accel_timestamp - imu.gyro_timestamp);
        if (!fresh(imu.gyro_received) || !fresh(imu.accel_received)
            || !std::ranges::all_of(imu.wheel_received, fresh) || std::abs(offset) > 0.005
            || !velocities.allFinite() || !imu.accel_body.allFinite() || !imu.gyro_body.allFinite()
            || !(std::abs(imu.orientation.squaredNorm() - 1.0) < 0.01)
            || imu.gyro_body.cwiseAbs().maxCoeff() >= 0.98 * 2000 * std::numbers::pi / 180
            || imu.accel_body.cwiseAbs().maxCoeff() >= 0.98 * 6 * 9.81) {
            reset();
            return result_;
        }

        if (const auto* last = window_.peek_back()) {
            const auto da = imu.accel_timestamp - last->stamp;
            const auto dg = imu.gyro_timestamp - last_gyro_;
            if (da < da.zero() || dg < dg.zero() || da > timeout_ || dg > timeout_) {
                reset();
                return result_;
            }
            if (da == da.zero() || dg == dg.zero()) {
                result_.dt = 0.0;
                return result_;
            }
        }

        // CAN has host receive times only. Interpolate when the IMU frame lies between wheel
        // samples, otherwise use the nearest sample only for a small skew.
        Eigen::Vector4d w = velocities;
        for (int i = 0; i < 4; ++i) {
            const auto t = imu.accel_received;
            const auto before = previous_received_[i], after = imu.wheel_received[i];
            if (before != HostTime{} && before <= t && t < after && after - before <= timeout_) {
                w[i] = std::lerp(
                    previous_velocities_[i], velocities[i],
                    seconds(t - before) / seconds(after - before));
            } else if (t < before && seconds(before - t) <= 0.005) {
                w[i] = previous_velocities_[i];
            } else if (std::abs(seconds(t - after)) > 0.005) {
                reset();
                return result_;
            }
        }
        previous_received_ = imu.wheel_received;
        previous_velocities_ = velocities;
        last_gyro_ = imu.gyro_timestamp;

        const auto* last = window_.peek_back();
        const double dt = last ? seconds(imu.accel_timestamp - last->stamp) : 0.0;
        const Eigen::Vector3d gyro = imu.gyro_body - config_.gyro_bias;
        const Eigen::Vector2d diagonal =
            (wheel_radius_ / 2.0) * Eigen::Vector2d{w[0] + w[2], w[1] + w[3]}
            + Eigen::Vector2d::Constant(span_ / std::numbers::sqrt2 * gyro.z());
        result_.diagonal += gain(dt, config_.gyro_filter_cutoff) * (diagonal - result_.diagonal);
        result_.gyro_valid = true;
        result_.dt = dt;

        // Evaluate orientation at the accelerometer timestamp, not the executor tick.
        Eigen::Quaterniond dq;
        dq.w() = 1.0;
        dq.vec() = 0.5 * offset * gyro;
        const Eigen::Quaterniond q = (imu.orientation * dq).normalized();

        // Express both measurements at the IMU point in the same inertial frame. This also
        // compensates tangential and centripetal acceleration without differentiating the gyro.
        Eigen::Vector3d body_velocity = omni_wheel_odometry(w, wheel_radius_, span_);
        body_velocity.z() = 0.0;
        const Eigen::Vector3d velocity = q * (body_velocity + gyro.cross(config_.imu_position));
        const Eigen::Vector3d accel =
            q * (imu.accel_body - config_.accel_bias) - 9.81 * Eigen::Vector3d::UnitZ();

        Frame frame{
            imu.accel_timestamp, velocity.head<2>(), accel.head<2>(), Eigen::Vector2d::Zero()};
        if (last)
            frame.integral = last->integral + 0.5 * dt * (last->accel + frame.accel);
        if (!window_.push_back(std::move(frame))) {
            reset();
            return result_;
        }
        update_translation(*window_.peek_back(), q);
        return result_;
    }

private:
    struct Frame {
        BoardTime stamp;
        Eigen::Vector2d velocity;
        Eigen::Vector2d accel;
        Eigen::Vector2d integral;
    };

    static double seconds(auto duration) { return std::chrono::duration<double>(duration).count(); }

    static double gain(double dt, double hz) {
        return dt == 0.0 ? 1.0 : -std::expm1(-2.0 * std::numbers::pi * hz * dt);
    }

    void update_translation(const Frame& frame, const Eigen::Quaterniond& q) {
        const auto start = frame.stamp
                         - std::chrono::duration_cast<BoardTime::duration>(
                               std::chrono::duration<double, std::milli>{config_.window_ms});
        auto frames = window_.readable_view();
        while (frames.size() > 2 && frames[1].stamp <= start) {
            window_.pop_front([](const Frame&) noexcept {});
            frames = window_.readable_view();
        }
        const auto& a = frames.front();
        if (a.stamp > start || frames.size() < 2)
            return;
        const auto& b = frames[1];
        const double fraction = seconds(start - a.stamp) / seconds(b.stamp - a.stamp);
        const Eigen::Vector2d innovation =
            (frame.velocity - frame.integral) - (a.velocity - a.integral)
            - fraction * ((b.velocity - a.velocity) - (b.integral - a.integral));
        // Filter the residual, so the two sides of the comparison have identical phase delay.
        const double k =
            result_.translation_valid ? gain(result_.dt, config_.accel_filter_cutoff) : 1.0;
        filtered_ += k * (innovation - filtered_);
        result_.translation =
            (q.conjugate() * Eigen::Vector3d{filtered_.x(), filtered_.y(), 0.0}).head<2>();
        result_.translation_valid = true;
    }

    static constexpr auto timeout_ = std::chrono::milliseconds{10};
    const Config config_;
    const double wheel_radius_, span_;
    Result result_;
    BoardTime last_gyro_{};
    std::array<HostTime, 4> previous_received_{};
    Eigen::Vector4d previous_velocities_ = Eigen::Vector4d::Zero();
    Eigen::Vector2d filtered_ = Eigen::Vector2d::Zero();
    rmcs_utility::RingBuffer<Frame> window_{256}; // 200 ms at 1 kHz plus interpolation samples
};

} // namespace rmcs_core::controller::chassis
