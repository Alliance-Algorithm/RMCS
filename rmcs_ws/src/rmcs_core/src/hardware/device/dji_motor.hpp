#pragma once

#include <atomic>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <numbers>
#include <rclcpp/node.hpp>
#include <span>
#include <stdexcept>

#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rmcs_executor/component.hpp>

#include "hardware/device/can_packet.hpp"
#include "hardware/endian_promise.hpp"

namespace rmcs_core::hardware::device {
using rmcs_executor::Component;

enum class DjiMotorType : uint8_t {
    UNKNOWN = 0,
    GM6020 = 1,
    GM6020_VOLTAGE = 2,
    M3508 = 3,
    M2006 = 4
};

struct DjiMotorConfig {
    DjiMotorType motor_type;
    int encoder_zero_point;
    double reduction_ratio;
    bool reversed;
    bool multi_turn_angle_enabled;

    explicit DjiMotorConfig(DjiMotorType motor_type) {
        this->encoder_zero_point = 0.0;
        this->motor_type = motor_type;
        switch (motor_type) {
        case DjiMotorType::UNKNOWN:
        case DjiMotorType::GM6020:
        case DjiMotorType::GM6020_VOLTAGE: reduction_ratio = 1.0; break;
        case DjiMotorType::M3508: reduction_ratio = 3591.0 / 187.0; break;
        case DjiMotorType::M2006: reduction_ratio = 36.0; break;
        }
        this->reversed = false;
        this->multi_turn_angle_enabled = false;
    }

    DjiMotorConfig& set_encoder_zero_point(int value) { return encoder_zero_point = value, *this; }
    DjiMotorConfig& set_reduction_ratio(double value) { return reduction_ratio = value, *this; }
    DjiMotorConfig& reverse() { return reversed = true, *this; }
    DjiMotorConfig& enable_multi_turn_angle() { return multi_turn_angle_enabled = true, *this; }
};

class DjiMotor {
public:
    DjiMotor(
        Component& status_component, Component& command_component, const std::string& name_prefix) {
        encoder_zero_point_ = 0;
        last_raw_angle_ = 0;
        multi_turn_angle_enabled_ = false;

        raw_angle_to_angle_coefficient_ = angle_to_raw_angle_coefficient_ = 0.0;
        raw_current_to_torque_coefficient_ = torque_to_raw_current_coefficient_ = 0.0;

        status_component.register_output(name_prefix + "/reduction_ratio", reduction_ratio_, 0.0);
        status_component.register_output(name_prefix + "/max_torque", max_torque_, 0.0);

        status_component.register_output(name_prefix + "/angle", angle_, 0.0);
        status_component.register_output(name_prefix + "/velocity", velocity_, 0.0);
        status_component.register_output(name_prefix + "/torque", torque_, 0.0);
        status_component.register_output(name_prefix + "/online", online_, false);

        status_component.register_output(name_prefix + "/motor", motor_, this);

        command_component.register_input(name_prefix + "/control_torque", control_torque_);
    }
    DjiMotor(const DjiMotor&) = delete;
    DjiMotor& operator=(const DjiMotor&) = delete;

    void configure(const DjiMotorConfig& config) {
        encoder_zero_point_ = config.encoder_zero_point % raw_angle_max_;
        if (encoder_zero_point_ < 0)
            encoder_zero_point_ += raw_angle_max_;

        double sign = config.reversed ? -1 : 1;

        raw_angle_to_angle_coefficient_ =
            sign / config.reduction_ratio / raw_angle_max_ * 2 * std::numbers::pi;
        angle_to_raw_angle_coefficient_ = 1 / raw_angle_to_angle_coefficient_;

        raw_velocity_to_velocity_coefficient_ =
            sign / config.reduction_ratio / 60 * 2 * std::numbers::pi;
        velocity_to_raw_velocity_coefficient_ = 1 / raw_velocity_to_velocity_coefficient_;

        double torque_constant, raw_current_max, current_max;
        switch (config.motor_type) {
        case DjiMotorType::GM6020:
            torque_constant = 0.741;
            raw_current_max = 16384.0;
            current_max = 3.0;
            break;
        case DjiMotorType::GM6020_VOLTAGE:
            torque_constant = 0.741;
            raw_current_max = 25000.0;
            current_max = 3.0;
            break;
        case DjiMotorType::M3508:
            torque_constant = 0.3 * 187.0 / 3591.0;
            raw_current_max = 16384.0;
            current_max = 20.0;
            break;
        case DjiMotorType::M2006:
            torque_constant = 0.18 * 1.0 / 36.0;
            raw_current_max = 16384.0;
            current_max = 10.0;
            break;
        default: throw std::runtime_error{"Unknown motor type"};
        }

        raw_current_to_torque_coefficient_ =
            sign * config.reduction_ratio * torque_constant / raw_current_max * current_max;
        torque_to_raw_current_coefficient_ = 1 / raw_current_to_torque_coefficient_;

        *reduction_ratio_ = config.reduction_ratio;
        *max_torque_ = 1 * config.reduction_ratio * torque_constant * current_max;

        multi_turn_angle_enabled_ = config.multi_turn_angle_enabled;
        angle_multi_turn_ = 0;
    }

    void store_status(std::span<const std::byte> can_data) {
        if (can_data.size() != sizeof(CanPacket8)) [[unlikely]]
            return;
        can_data_.store(CanPacket8{can_data}, std::memory_order::relaxed);
        received_frames_.fetch_add(1, std::memory_order_relaxed);
    }

    void update() {
        // online：超过 kOnlineTimeoutTicks 个 update 周期没收到新帧就判掉线。
        // 不能用"本周期有没有新帧"，CAN 帧异步到达会和 1 kHz 的 tick 错拍，导致抖动。
        const auto frames = received_frames_.load(std::memory_order_relaxed);
        if (frames != last_received_frames_) {
            last_received_frames_ = frames;
            ticks_since_frame_ = 0;
        } else if (ticks_since_frame_ < kOnlineTimeoutTicks) {
            ticks_since_frame_++;
        }
        *online_ = ticks_since_frame_ < kOnlineTimeoutTicks;

        auto feedback = std::bit_cast<DjiMotorFeedback>(can_data_.load(std::memory_order::relaxed));
        int raw_angle = feedback.angle;

        // Angle unit: rad
        int angle = raw_angle - encoder_zero_point_;
        raw_angle_ = raw_angle;
        if (angle < 0)
            angle += raw_angle_max_;
        if (!multi_turn_angle_enabled_) {
            *angle_ = raw_angle_to_angle_coefficient_ * static_cast<double>(angle);
        } else {
            auto diff = (angle - angle_multi_turn_) % raw_angle_max_;
            if (diff <= -raw_angle_max_ / 2)
                diff += raw_angle_max_;
            else if (diff > raw_angle_max_ / 2)
                diff -= raw_angle_max_;
            angle_multi_turn_ += diff;
            *angle_ = raw_angle_to_angle_coefficient_ * static_cast<double>(angle_multi_turn_);
        }

        // Velocity unit: rad/s
        *velocity_ = raw_velocity_to_velocity_coefficient_ * static_cast<double>(feedback.velocity);

        // Torque unit: N*m
        *torque_ = raw_current_to_torque_coefficient_ * static_cast<double>(feedback.current);

        last_raw_angle_ = raw_angle;
    }

    CanPacket8::Quarter generate_command() const {
        double torque = *control_torque_;
        if (std::isnan(torque)) {
            return CanPacket8::Quarter{0};
        }

        double max_torque = (*motor_)->get_max_torque();
        torque = std::clamp(torque, -max_torque, max_torque);

        double current = std::round((*motor_)->torque_to_raw_current_coefficient_ * torque);
        const be_int16_t control_current = static_cast<int16_t>(current);

        return std::bit_cast<CanPacket8::Quarter>(control_current);
    }

    int calibrate_zero_point() {
        angle_multi_turn_ = 0;
        encoder_zero_point_ = last_raw_angle_;
        return encoder_zero_point_;
    }

    double get_angle() { return *angle_; }
    double get_velocity() { return *velocity_; }
    double get_torque() { return *torque_; }
    double get_max_torque() { return *max_torque_; }
    int get_raw_angle() const { return raw_angle_; }

private:
    struct alignas(uint64_t) DjiMotorFeedback {
        be_int16_t angle;
        be_int16_t velocity;
        be_int16_t current;
        uint8_t temperature;
        uint8_t unused;
    };

    struct alignas(uint64_t) DjiMotorCommand {
        be_int16_t control_current[4];
    };

    std::atomic<CanPacket8> can_data_{CanPacket8{uint64_t{0}}};

    int raw_angle_;
    static constexpr int raw_angle_max_ = 8192;
    int encoder_zero_point_, last_raw_angle_;

    bool multi_turn_angle_enabled_;
    int64_t angle_multi_turn_;

    double raw_angle_to_angle_coefficient_, angle_to_raw_angle_coefficient_;
    double raw_velocity_to_velocity_coefficient_, velocity_to_raw_velocity_coefficient_;
    double raw_current_to_torque_coefficient_, torque_to_raw_current_coefficient_;

    Component::OutputInterface<double> reduction_ratio_;
    Component::OutputInterface<double> max_torque_;

    Component::OutputInterface<double> angle_;
    Component::OutputInterface<double> velocity_;
    Component::OutputInterface<double> torque_;
    Component::OutputInterface<bool> online_;

    static constexpr uint32_t kOnlineTimeoutTicks = 100; // 1 kHz 下 = 100 ms
    std::atomic<uint32_t> received_frames_{0};
    uint32_t last_received_frames_ = 0;
    uint32_t ticks_since_frame_ = kOnlineTimeoutTicks;

    Component::OutputInterface<DjiMotor*> motor_;

    Component::InputInterface<double> control_torque_;
};

} // namespace rmcs_core::hardware::device
