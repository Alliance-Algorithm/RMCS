#pragma once

#include <eigen3/Eigen/Geometry>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <mutex>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <utility>

#include <rmcs_msgs/board_clock.hpp>
#include <rmcs_msgs/imu_snapshot.hpp>

#include "filter/imu_ekf.hpp"
#include "hardware/device/imu_lever_arm.hpp"

namespace rmcs_core::hardware::device {

class Bmi088Ekf {
public:
    struct Config {
        Eigen::Matrix3d body_to_sensor = Eigen::Matrix3d::Identity();
        // Body origin -> accelerometer, in body axes, metres.
        Eigen::Vector3d sensor_position_body_m = Eigen::Vector3d::Zero();
        double angular_acceleration_filter_tau_s = 0.01;
        double gyro_filter_tau_s = 0.0;
        int gyro_filter_stages = 2;
        double stationary_bias_window_s = 0.0;
        Eigen::Vector3d gyro_bias_rad_per_sec = Eigen::Vector3d::Zero();
        filter::ImuEkf::Config ekf_config{};
    };

    using TimePoint = rmcs_msgs::BoardClock::time_point;
    using Snapshot = rmcs_msgs::ImuSnapshot;

    struct Diagnostics {
        double chi_square = std::numeric_limits<double>::quiet_NaN();
        std::optional<TimePoint> correction_time;
        bool correction_attempted = false;
        bool correction_applied = false;
        bool gyro_saturated = false;
        bool time_gap_rejected = false;
    };

    struct AccelerationSnapshot {
        Eigen::Vector3d specific_force_body_mps2;
        TimePoint timestamp;
    };

    explicit Bmi088Ekf(Config config)
        : config_(std::move(config))
        , lever_arm_(config_.sensor_position_body_m, config_.angular_acceleration_filter_tau_s)
        , ekf_(config_.ekf_config)
        , gyro_bias_(config_.gyro_bias_rad_per_sec) {
        if (!config_.body_to_sensor.allFinite()
            || std::abs(config_.body_to_sensor.determinant() - 1.0) > 1e-3
            || (config_.body_to_sensor.transpose() * config_.body_to_sensor
                - Eigen::Matrix3d::Identity())
                       .norm()
                   > 1e-3)
            throw std::invalid_argument("IMU installation must be a proper rotation matrix");
        if (!std::isfinite(config_.gyro_filter_tau_s) || config_.gyro_filter_tau_s < 0.0)
            throw std::invalid_argument("IMU gyro filter tau must be finite and non-negative");
        if (config_.gyro_filter_stages != 1 && config_.gyro_filter_stages != 2)
            throw std::invalid_argument("IMU gyro filter stages must be 1 or 2");
    }

    Bmi088Ekf()
        : Bmi088Ekf(Config{}) {}

    void push_temperature_sample(std::uint16_t raw, std::uint32_t tick) {
        // BMI088 temperature is a signed 11-bit value left-aligned in the register pair.
        const int counts = (raw >> 5) - ((raw & 0x8000) ? 2048 : 0);
        const double celsius = 23. + counts * .125;
        if (std::abs(celsius - 50.) > .5) {
            stable_since_.reset();
            temperature_stable_ = false;
            reset_bias_window();
            return;
        }
        if (!stable_since_ || tick - temperature_tick_ > kTemperatureTimeoutTicks) {
            stable_since_ = tick;
            temperature_stable_ = false;
            reset_bias_window();
        }
        if (tick - *stable_since_ >= 10 * 4'000'000U)
            temperature_stable_ = true;
        temperature_tick_ = tick;
    }

    bool push_accelerometer_sample(
        std::int16_t x, std::int16_t y, std::int16_t z, TimePoint sample_time) {
        const Eigen::Vector3d accel_g =
            config_.body_to_sensor.transpose() * convert_accelerometer(x, y, z);

        if ((initialized_ && sample_time < ekf_state_time_)
            || (pending_accel_sample_ && sample_time < pending_accel_sample_->sample_time)
            || (lever_arm_.enabled() && initialized_ && sample_time == ekf_state_time_))
            return false;
        if (config_.stationary_bias_window_s > 0.)
            bias_accel_ = AccelSample{accel_g, sample_time};

        if (lever_arm_.enabled()) {
            // Wait for bracketing gyro samples before publishing or correcting the EKF.
            pending_accel_sample_ = {accel_g, sample_time};
            return true;
        }

        if (!initialized_) {
            if (ekf_.reset_from_accel(accel_g)) {
                ekf_state_time_ = sample_time;
                const auto guard = std::scoped_lock{mutex_};
                latest_snapshot_ = {
                    ekf_.quaternion(),
                    Eigen::Vector3d::Zero(),
                    ekf_state_time_,
                };
                latest_acceleration_ = AccelerationSnapshot{accel_g * 9.80665, sample_time};
                initialized_ = true;
                return true;
            }
            return false;
        }

        {
            const auto guard = std::scoped_lock{mutex_};
            latest_acceleration_ = AccelerationSnapshot{accel_g * 9.80665, sample_time};
        }
        pending_accel_sample_ = {accel_g, sample_time};
        return true;
    }

    std::optional<Snapshot> try_update_with_gyroscope_sample(
        std::int16_t x, std::int16_t y, std::int16_t z, TimePoint sample_time,
        Diagnostics* diagnostics = nullptr) {
        if (diagnostics)
            *diagnostics = {};
        if (initialized_ && sample_time < ekf_state_time_)
            return std::nullopt;
        const Eigen::Vector3d raw_sensor_gyro = convert_gyroscope(x, y, z);
        // Clipping occurs on the physical sensor axes, before bias removal and mounting rotation.
        const bool gyro_saturated = is_gyro_saturated(raw_sensor_gyro);
        if (diagnostics)
            diagnostics->gyro_saturated = gyro_saturated;
        update_stationary_bias(raw_sensor_gyro, sample_time);
        const Eigen::Vector3d sensor_gyro = raw_sensor_gyro - gyro_bias_;
        const Eigen::Vector3d gyro_rad_per_sec = config_.body_to_sensor.transpose() * sensor_gyro;
        const Eigen::Vector3d filtered_gyro_body = filter_gyro_body(gyro_rad_per_sec, sample_time);

        if (lever_arm_.enabled()) {
            if (gyro_saturated)
                lever_arm_.reset();
            else if (!lever_arm_.observe(filtered_gyro_body, sample_time))
                return std::nullopt;
        }

        if (!initialized_) {
            if (!lever_arm_.enabled() || !pending_accel_sample_)
                return std::nullopt;
            const auto& sample = *pending_accel_sample_;
            const auto corrected = lever_arm_.correct(sample.accel_g * 9.80665, sample.sample_time);
            if (!corrected || !ekf_.reset_from_accel(*corrected / 9.80665))
                return std::nullopt;
            ekf_state_time_ = sample.sample_time;
            const auto guard = std::scoped_lock{mutex_};
            latest_acceleration_ = AccelerationSnapshot{*corrected, sample.sample_time};
            latest_snapshot_ = {ekf_.quaternion(), filtered_gyro_body, ekf_state_time_};
            initialized_ = true;
            pending_accel_sample_.reset();
        }

        if (sample_time < ekf_state_time_)
            return std::nullopt;

        // Check for a receive gap before the accelerometer update can advance the state timestamp.
        if (std::chrono::duration<double>{sample_time - ekf_state_time_}.count()
            > ImuLeverArm::kMaximumSampleInterval) {
            if (diagnostics)
                diagnostics->time_gap_rejected = true;
            ekf_state_time_ = sample_time;
            if (pending_accel_sample_ && pending_accel_sample_->sample_time <= sample_time)
                pending_accel_sample_ = std::nullopt;
            return std::nullopt;
        }

        if (gyro_saturated)
            ekf_.inflate_attitude_uncertainty_to_initial();

        while (pending_accel_sample_) {
            const auto& accel_sample_time = pending_accel_sample_->sample_time;
            if (accel_sample_time < ekf_state_time_ || accel_sample_time > sample_time)
                break;

            if (!ekf_.predict(
                    gyro_rad_per_sec,
                    std::chrono::duration<double>{accel_sample_time - ekf_state_time_}.count()))
                break;
            ekf_state_time_ = accel_sample_time;

            Eigen::Vector3d accel_g = pending_accel_sample_->accel_g;
            if (lever_arm_.enabled()) {
                const auto corrected = lever_arm_.correct(accel_g * 9.80665, accel_sample_time);
                if (!corrected) {
                    pending_accel_sample_.reset();
                    break;
                }
                accel_g = *corrected / 9.80665;
                const auto guard = std::scoped_lock{mutex_};
                latest_acceleration_ = AccelerationSnapshot{*corrected, accel_sample_time};
            }
            const auto correction = ekf_.prepare_correction(accel_g);
            if (diagnostics) {
                diagnostics->correction_attempted = true;
                diagnostics->correction_time = accel_sample_time;
                if (correction)
                    diagnostics->chi_square = correction->chi_square();
            }
            if (!correction || correction->chi_square() >= 3.0)
                break;
            if (!ekf_.correct(*correction))
                break;
            if (diagnostics)
                diagnostics->correction_applied = true;

            pending_accel_sample_ = std::nullopt;
            break;
        }

        if (!ekf_.predict(
                gyro_rad_per_sec,
                std::chrono::duration<double>{sample_time - ekf_state_time_}.count()))
            return std::nullopt;
        ekf_state_time_ = sample_time;

        auto snapshot = Snapshot{
            ekf_.quaternion(),
            filtered_gyro_body,
            ekf_state_time_,
        };
        {
            const auto guard = std::scoped_lock{mutex_};
            latest_snapshot_ = snapshot;
        }
        return snapshot;
    }

    // Called on the receive thread after a control reset. Preserve physical attitude and mount.
    void reset_motion_history() {
        reset_bias_window();
        bias_accel_.reset();
        bias_last_time_ = {};
        gyro_filter_last_time_.reset();
        lever_arm_.reset();
        pending_accel_sample_.reset();
        const auto guard = std::scoped_lock{mutex_};
        latest_acceleration_.reset();
    }

    [[nodiscard]] bool initialized() const noexcept {
        const auto guard = std::scoped_lock{mutex_};
        return initialized_;
    }

    [[nodiscard]] std::optional<Snapshot> snapshot() const noexcept {
        const auto guard = std::scoped_lock{mutex_};
        if (!initialized_)
            return std::nullopt;
        return latest_snapshot_;
    }

    [[nodiscard]] std::optional<AccelerationSnapshot> acceleration_snapshot() const noexcept {
        const auto guard = std::scoped_lock{mutex_};
        return latest_acceleration_;
    }

private:
    [[nodiscard]] static Eigen::Vector3d
        convert_accelerometer(std::int16_t x, std::int16_t y, std::int16_t z) noexcept {
        return Eigen::Vector3d{
                   static_cast<double>(x), static_cast<double>(y), static_cast<double>(z)}
             / 32767.0 * 6.0;
    }

    [[nodiscard]] static Eigen::Vector3d
        convert_gyroscope(std::int16_t x, std::int16_t y, std::int16_t z) noexcept {
        return Eigen::Vector3d{
                   static_cast<double>(x), static_cast<double>(y), static_cast<double>(z)}
             / 32767.0 * 2000.0 / 180.0 * std::numbers::pi;
    }

    [[nodiscard]] static bool is_gyro_saturated(const Eigen::Vector3d& gyro_rad_per_sec) noexcept {
        return gyro_rad_per_sec.cwiseAbs().maxCoeff() >= 0.98 * 2000.0 / 180.0 * std::numbers::pi;
    }

    void reset_bias_window() {
        bias_count_ = 0;
        bias_sum_.setZero();
        bias_energy_ = 0.;
        bias_elapsed_s_ = 0.;
    }

    void update_stationary_bias(const Eigen::Vector3d& gyro, TimePoint time) {
        if (config_.stationary_bias_window_s <= 0.)
            return;
        const auto tick = static_cast<std::uint32_t>(time.time_since_epoch().count());
        const double dt = std::chrono::duration<double>{time - bias_last_time_}.count();
        bias_last_time_ = time;
        if (!temperature_stable_ || tick - temperature_tick_ > kTemperatureTimeoutTicks || dt <= 0.
            || dt > ImuLeverArm::kMaximumSampleInterval || !bias_accel_
            || std::abs(std::chrono::duration<double>{time - bias_accel_->sample_time}.count())
                   > .002
            || std::abs(bias_accel_->accel_g.norm() - 1.) > .04
            || (gyro - gyro_bias_).norm() > .08) {
            reset_bias_window();
            return;
        }
        if (!bias_count_)
            bias_reference_g_ = bias_accel_->accel_g;
        if ((bias_accel_->accel_g - bias_reference_g_).norm() > .04) {
            reset_bias_window();
            return;
        }
        bias_sum_ += gyro;
        bias_energy_ += (gyro - gyro_bias_).squaredNorm();
        ++bias_count_;
        bias_elapsed_s_ += dt;
        if (bias_elapsed_s_ < config_.stationary_bias_window_s)
            return;
        const Eigen::Vector3d mean = bias_sum_ / static_cast<double>(bias_count_);
        if (bias_energy_ < bias_count_ * .025 * .025
            && (mean - config_.gyro_bias_rad_per_sec).norm() < .0015)
            gyro_bias_ += .5 * (mean - gyro_bias_);
        reset_bias_window();
    }

    Eigen::Vector3d
        filter_gyro_body(const Eigen::Vector3d& gyro_rad_per_sec, TimePoint sample_time) noexcept {
        if (config_.gyro_filter_tau_s <= 0.0)
            return gyro_rad_per_sec;
        if (!gyro_filter_last_time_) {
            gyro_filter_last_time_ = sample_time;
            gyro_stage_ = filtered_gyro_body_ = gyro_rad_per_sec;
            return filtered_gyro_body_;
        }
        const double dt =
            std::chrono::duration<double>{sample_time - *gyro_filter_last_time_}.count();
        gyro_filter_last_time_ = sample_time;
        if (dt <= 0.0 || dt > ImuLeverArm::kMaximumSampleInterval) {
            gyro_stage_ = filtered_gyro_body_ = gyro_rad_per_sec;
            return filtered_gyro_body_;
        }
        const double alpha = dt / (config_.gyro_filter_tau_s + dt);
        gyro_stage_ += alpha * (gyro_rad_per_sec - gyro_stage_);
        if (config_.gyro_filter_stages == 1)
            filtered_gyro_body_ = gyro_stage_;
        else
            filtered_gyro_body_ += alpha * (gyro_stage_ - filtered_gyro_body_);
        return filtered_gyro_body_;
    }

    const Config config_;
    ImuLeverArm lever_arm_;

    mutable std::mutex mutex_;
    bool initialized_ = false;

    filter::ImuEkf ekf_;
    TimePoint ekf_state_time_;

    Eigen::Vector3d gyro_bias_ = Eigen::Vector3d::Zero();
    static constexpr std::uint32_t kTemperatureTimeoutTicks = 6'000'000U;
    bool temperature_stable_ = false;
    std::optional<std::uint32_t> stable_since_;
    std::uint32_t temperature_tick_ = 0;
    TimePoint bias_last_time_{};
    Eigen::Vector3d bias_reference_g_, bias_sum_ = Eigen::Vector3d::Zero();
    std::size_t bias_count_ = 0;
    double bias_elapsed_s_ = 0.;
    double bias_energy_ = 0.;

    Eigen::Vector3d gyro_stage_ = Eigen::Vector3d::Zero();
    std::optional<TimePoint> gyro_filter_last_time_;
    Eigen::Vector3d filtered_gyro_body_ = Eigen::Vector3d::Zero();

    struct AccelSample {
        Eigen::Vector3d accel_g;
        TimePoint sample_time;
    };
    std::optional<AccelSample> bias_accel_;
    std::optional<AccelSample> pending_accel_sample_;

    Snapshot latest_snapshot_;
    std::optional<AccelerationSnapshot> latest_acceleration_;
};

} // namespace rmcs_core::hardware::device
