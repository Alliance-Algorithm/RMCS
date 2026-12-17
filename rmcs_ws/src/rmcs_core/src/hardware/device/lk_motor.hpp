#pragma once

#include <algorithm>
#include <atomic>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <numbers>
#include <span>
#include <stdexcept>

#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rmcs_executor/component.hpp>

#include "hardware/device/can_packet.hpp"

#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>

namespace rmcs_core::hardware::device {
using rmcs_executor::Component;

enum class LKMotorType : uint8_t {
    UNKNOWN = 0,
    MF7015V210T = 1,
    MG4010E_i10V3 = 2,
    MG4010E_i36V3 = 3,
    MG8010E_i36 = 4,
    MHF7015 = 5,
    MG6012_i36 = 6,
    MG4005E_i10V3 = 7,
    MG5010E_i10V3 = 8,
    MG5010E_i36V3 = 9,
    MHF6015 = 10,
    MG4005_i10V2 = 11,
    MG8016E_i6V2 = 12
};

struct LKMotorConfig {
    LKMotorType motor_type;
    int encoder_zero_point; // 0~65535
    double gear_ratio;
    double reversed;
    bool multi_turn_angle_enabled;
    bool is_angle_zero_to_2pi;
    double iq;

    explicit LKMotorConfig(LKMotorType motor_type) {
        this->encoder_zero_point = 0;
        this->motor_type = motor_type;
        this->reversed = 1.0;
        this->multi_turn_angle_enabled = false;
        this->gear_ratio = 1.0;
        this->is_angle_zero_to_2pi = false;
        switch (motor_type) {
        case LKMotorType::UNKNOWN:
        case LKMotorType::MG4010E_i10V3:
        case LKMotorType::MG5010E_i10V3:
        case LKMotorType::MG4010E_i36V3:
        case LKMotorType::MG6012_i36:
        case LKMotorType::MG4005E_i10V3:
        case LKMotorType::MG5010E_i36V3:
        case LKMotorType::MG4005_i10V2:
        case LKMotorType::MG8016E_i6V2:
        case LKMotorType::MG8010E_i36: iq = 66.0 / 4096; break;
        case LKMotorType::MHF7015:
        case LKMotorType::MHF6015:
        case LKMotorType::MF7015V210T: iq = 33.0 / 4096; break;
        }
    }
    LKMotorConfig& set_encoder_zero_point(int value) { return encoder_zero_point = value, *this; }
    LKMotorConfig& set_gear_ratio(double value) { return gear_ratio = value, *this; }
    LKMotorConfig& reverse() { return reversed = -1.0, *this; }
    LKMotorConfig& enable_multi_turn_angle() { return multi_turn_angle_enabled = true, *this; }
    LKMotorConfig& enable_angle_zero_to_2pi() { return is_angle_zero_to_2pi = true, *this; }
};

class LKMotor {
public:
    LKMotor(
        Component& status_component, Component& command_component, const std::string& name_prefix)

    {
        encoder_zero_point_ = 0;
        last_raw_angle_ = 0;
        multi_turn_angle_enabled_ = false;

        raw_angle_to_angle_coefficient_ = angle_to_raw_angle_coefficient_ = 0.0;
        raw_current_to_torque_coefficient_ = torque_to_raw_current_coefficient_ = 0.0;

        status_component.register_output(name_prefix + "/gear_ratio", gear_ratio_, 0.0);
        status_component.register_output(name_prefix + "/max_torque", max_torque_, 0.0);
        status_component.register_output(name_prefix + "/rate_torque", rated_torque_, 0.0);

        status_component.register_output(name_prefix + "/angle", angle_, 0.0);
        status_component.register_output(name_prefix + "/velocity", velocity_, 0.0);
        status_component.register_output(name_prefix + "/torque", torque_, 0.0);
        status_component.register_output(name_prefix + "/raw_angle", raw_angle_, 0);
        status_component.register_output(name_prefix + "/online", online_, false);

        command_component.register_input(name_prefix + "/control_torque", control_torque_);
    }
    LKMotor(const LKMotor&) = delete;
    LKMotor& operator=(const LKMotor&) = delete;

    void configure(const LKMotorConfig& config) {
        using namespace rmcs_core::hardware::device;
        double torque_constant, rated_torque, max_torque;
        double reduction_ratio = 1.0;
        [[maybe_unused]] double rated_current;
        switch (config.motor_type) {
        case LKMotorType::MF7015V210T:
            torque_constant = 0.12;
            rated_current = 8.3;
            rated_torque = 1.0;
            max_torque = 2.0;
            LSB = 18000;
            break;
        case LKMotorType::MG4010E_i10V3:
            torque_constant = 0.07 * 10;
            reduction_ratio = 10.0;
            rated_current = 3.5;
            rated_torque = 2.5;
            max_torque = 4.5;
            LSB = 180000;
            break;
        case LKMotorType::MG4010E_i36V3:
            torque_constant = 2.58;
            reduction_ratio = 36.0;
            rated_current = 3.5;
            rated_torque = 9;
            max_torque = 18;
            LSB = 648000;
            break;
        case LKMotorType::MG8010E_i36:
            torque_constant = 0.15 * 36;
            reduction_ratio = 36.0;
            rated_current = 6.9;
            rated_torque = 35.0;
            max_torque = 45.0;
            LSB = 648000;
            break;
        case LKMotorType::MHF7015:
            torque_constant = 0.51;
            rated_current = 1.93;
            rated_torque = 0.99;
            max_torque = 2.42;
            LSB = 18000;
            break;
        case LKMotorType::MG6012_i36:
            torque_constant = 0.175 * 36.0;
            reduction_ratio = 36.0;
            rated_current = 4.0;
            rated_torque = 25.0;
            max_torque = 40.0;
            LSB = 648000;
            break;
        case LKMotorType::MG4005E_i10V3:
            torque_constant = 0.06 * 10.0;
            reduction_ratio = 10.0;
            rated_current = 1.8;
            rated_torque = 1.0;
            max_torque = 2.5;
            LSB = 648000;
            break;
        case LKMotorType::MG4005_i10V2:
            torque_constant = 0.06 * 10.0;
            reduction_ratio = 10.0;
            rated_current = 1.6;
            rated_torque = 1.0;
            max_torque = 2.5;
            LSB = 648000;
            break;
        case LKMotorType::MG5010E_i10V3:
            torque_constant = 0.1 * 10.0;
            reduction_ratio = 10.0;
            rated_current = 4.4;
            rated_torque = 4.0;
            max_torque = 20.0;
            LSB = 648000;
            break;
        case LKMotorType::MG5010E_i36V3:
            torque_constant = 0.1 * 36.0;
            reduction_ratio = 36.0;
            rated_current = 4.4;
            rated_torque = 13.0;
            max_torque = 70.0;
            LSB = 648000;
            break;
        case LKMotorType::MHF6015:
            torque_constant = 0.26;
            rated_current = 3.1;
            rated_torque = 0.82;
            max_torque = 3.0;
            LSB = 648000;
            break;
        case LKMotorType::MG8016E_i6V2:
            torque_constant = 2.9;
            reduction_ratio = 6.0;
            rated_current = 8.4;
            rated_torque = 12.0;
            max_torque = 45.0;
            LSB = 648000;
            break;
        default: throw std::runtime_error{"Unknown motor type"}; break;
        }

        encoder_zero_point_ = config.encoder_zero_point % encoder_resolution_;
        if (encoder_zero_point_ < 0)
            encoder_zero_point_ += encoder_resolution_;

        reverse = config.reversed;

        raw_angle_to_angle_coefficient_ =
            ((1.0 / encoder_resolution_) / config.gear_ratio) * 2.0 * std::numbers::pi;
        angle_to_raw_angle_coefficient_ = 1.0 / raw_angle_to_angle_coefficient_;

        // LK 协议反馈的速度是转子侧 deg/s，必须同时除以内部减速比和外部传动比
        raw_velocity_to_velocity_coefficient_ =
            1.0 / (reduction_ratio * config.gear_ratio) * (std::numbers::pi / 180);
        velocity_to_raw_velocity_coefficient_ = 1.0 / raw_velocity_to_velocity_coefficient_;

        raw_current_to_torque_coefficient_ = // 含有传动比
            1.0 * config.gear_ratio * torque_constant * config.iq;
        torque_to_raw_current_coefficient_ = 1.0 / raw_current_to_torque_coefficient_;

        *gear_ratio_ = config.gear_ratio;

        *max_torque_ = config.gear_ratio * max_torque;
        *rated_torque_ = config.gear_ratio * rated_torque;

        multi_turn_angle_enabled_ = config.multi_turn_angle_enabled;
        angle_zero_to_2pi_enabled_ = config.is_angle_zero_to_2pi;
        angle_multi_turn_ = 0;
        multi_turn_initialized_ = false;
    }

    void store_status(std::span<const std::byte> can_result) {
        if (can_result.size() != sizeof(CanPacket8)) [[unlikely]]
            return;

        uint8_t command_byte = std::to_integer<uint8_t>(can_result.front());
        if (command_byte == 0x9C || command_byte == 0xA4 || command_byte == 0xA1
            || command_byte == 0xAD) {
            can_result_.store(CanPacket8{can_result}, std::memory_order::relaxed);
            received_frames_.fetch_add(1, std::memory_order_relaxed);
        }
    }

    void update() {
        // online：超过 kOnlineTimeoutTicks 个 update 周期没收到新帧就判掉线。
        // 不能用"本周期有没有新帧"来判断 —— CAN 帧异步到达，和 1 kHz 的 tick
        // 不会精确对齐，那样 online 会在 0/1 之间抖动，导致控制器反复失能/使能。
        // 1 kHz 下 100 ticks = 100 ms，足够容忍抖动，又能及时发现掉线。
        const auto frames = received_frames_.load(std::memory_order_relaxed);
        if (frames != last_received_frames_) {
            last_received_frames_ = frames;
            ticks_since_frame_ = 0;
        } else if (ticks_since_frame_ < kOnlineTimeoutTicks) {
            ticks_since_frame_++;
        }
        *online_ = ticks_since_frame_ < kOnlineTimeoutTicks;

        auto feedback =
            std::bit_cast<LKMotorFeedback>(can_result_.load(std::memory_order::relaxed));
        int raw_angle = feedback.encoder;
        *raw_angle_ = feedback.encoder;
        int angle = raw_angle - encoder_zero_point_;
        if (angle < 0)
            angle += encoder_resolution_;
        if (!multi_turn_angle_enabled_) {
            if (!angle_zero_to_2pi_enabled_) {
                *angle_ =
                    reverse
                    * ((static_cast<double>(angle) <= encoder_resolution_ / 2.0)
                           ? (raw_angle_to_angle_coefficient_ * angle)
                           : (-2 * std::numbers::pi) + (raw_angle_to_angle_coefficient_ * angle));
            } else {
                *angle_ = reverse * raw_angle_to_angle_coefficient_ * static_cast<double>(angle);
            }
        } else {
            if (!multi_turn_initialized_) {
                angle_multi_turn_ = angle;
                if (angle_multi_turn_ > encoder_resolution_ / 2)
                    angle_multi_turn_ -= encoder_resolution_;
                multi_turn_initialized_ = true;
            } else {
                int diff = raw_angle - last_raw_angle_;
                if (diff <= -encoder_resolution_ / 2)
                    diff += encoder_resolution_;
                else if (diff > encoder_resolution_ / 2)
                    diff -= encoder_resolution_;
                angle_multi_turn_ += diff;
            }
            *angle_ =
                reverse * raw_angle_to_angle_coefficient_ * static_cast<double>(angle_multi_turn_);
        }

        // Velocity unit: rad/s
        *velocity_ = reverse * raw_velocity_to_velocity_coefficient_
                   * static_cast<double>(feedback.velocity);

        // Torque unit: N*m
        *torque_ =
            reverse * raw_current_to_torque_coefficient_ * static_cast<double>(feedback.current);

        last_raw_angle_ = raw_angle;
    }

    CanPacket8 generate_torque_command() {
        std::array<uint8_t, 8> result = {0};
        result[0] = 0xA1;
        double torque = reverse * (*control_torque_);
        if (std::isnan(torque)) {
            result[1] = 0X00;
            result[2] = 0X00;
            result[3] = 0X00;
            result[4] = 0X00;
            result[5] = 0X00;
            result[6] = 0X00;
            result[7] = 0X00;

            return CanPacket8{std::bit_cast<uint64_t>(result)};
        }
        double max_torque = *max_torque_;
        torque = std::clamp(torque, -max_torque, max_torque);
        double current = std::round(torque_to_raw_current_coefficient_ * torque);
        int16_t control_current = static_cast<int16_t>(current);
        auto control_current_bits = std::bit_cast<std::array<uint8_t, 2>>(control_current);
        std::copy(control_current_bits.begin(), control_current_bits.end(), result.begin() + 4);
        return CanPacket8{std::bit_cast<uint64_t>(result)};
    }

    static CanPacket8 lk_stop_command() { return CanPacket8{uint64_t{0x81}}; }
    static CanPacket8 lk_quest_command() { return CanPacket8{uint64_t{0x9C}}; }
    static CanPacket8 lk_enable_command() { return CanPacket8{uint64_t{0x88}}; }
    static CanPacket8 lk_close_command() { return CanPacket8{uint64_t{0x80}}; }
    static CanPacket8 lk_zero_torque_command() { return CanPacket8{uint64_t{0xA1}}; }

    int calibrate_zero_point() {
        encoder_zero_point_ = last_raw_angle_;
        angle_multi_turn_ = 0;
        multi_turn_initialized_ = true;
        *angle_ = 0.0;
        return encoder_zero_point_;
    }

    double get_angle() { return *angle_; }
    double get_velocity() { return *velocity_; }
    double get_torque() { return *torque_; }
    double get_max_torque() { return *max_torque_; }
    int get_raw_angle() { return *raw_angle_; }

private:
    struct alignas(uint64_t) LKMotorFeedback {
        uint8_t command;
        uint8_t temperature;
        int16_t current;
        int16_t velocity;
        uint16_t encoder;
    };

    std::atomic<CanPacket8> can_result_{CanPacket8{uint64_t{0}}};

    static constexpr int encoder_resolution_ = 1 << 16;
    int last_raw_angle_;
    uint32_t LSB;
    double reverse;
    int encoder_zero_point_;
    bool multi_turn_angle_enabled_, angle_zero_to_2pi_enabled_;
    bool multi_turn_initialized_;
    int64_t angle_multi_turn_;

    double raw_angle_to_angle_coefficient_, angle_to_raw_angle_coefficient_;
    double raw_velocity_to_velocity_coefficient_, velocity_to_raw_velocity_coefficient_;
    double raw_current_to_torque_coefficient_, torque_to_raw_current_coefficient_;

    Component::OutputInterface<double> gear_ratio_;
    Component::OutputInterface<double> max_torque_;
    Component::OutputInterface<double> rated_torque_;

    Component::OutputInterface<int> raw_angle_;
    Component::OutputInterface<bool> online_;

    static constexpr uint32_t kOnlineTimeoutTicks = 100; // 1 kHz 下 = 100 ms

    std::atomic<uint32_t> received_frames_{0};
    uint32_t last_received_frames_ = 0;
    uint32_t ticks_since_frame_ = kOnlineTimeoutTicks;   // 上电默认离线，收到第一帧才在线
    Component::OutputInterface<double> angle_;
    Component::OutputInterface<double> velocity_;
    Component::OutputInterface<double> torque_;

    Component::InputInterface<double> control_torque_;
    Component::InputInterface<double> control_velocity;
};

} // namespace rmcs_core::hardware::device
