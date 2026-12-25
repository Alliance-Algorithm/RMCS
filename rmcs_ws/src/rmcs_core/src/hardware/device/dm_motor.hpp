#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>

#include <rmcs_executor/component.hpp>
#include <rmcs_utility/normalize_angle.hpp>

#include "hardware/device/can_packet.hpp"

namespace rmcs_core::hardware::device {

class DMMotor {
public:
    enum class Type : uint8_t {
        kDM8009,
    };

    struct Config {
        explicit Config(Type type)
            : motor_type(type) {}

        Config& set_encoder_zero_point(int value) { return encoder_zero_point = value, *this; }
        Config& set_gear_ratio(double value) { return gear_ratio = value, *this; }
        Config& set_reversed() { return reversed = true, *this; }
        Config& enable_multi_turn_angle() { return multi_turn_angle_enabled = true, *this; }
        Config& enable_angle_zero_to_2pi() { return angle_zero_to_2pi_enabled = true, *this; }

        Type motor_type;
        int encoder_zero_point = kRawZeroPoint;
        double gear_ratio = 1.0;
        bool reversed = false;
        bool multi_turn_angle_enabled = false;
        bool angle_zero_to_2pi_enabled = false;
    };

    DMMotor(
        rmcs_executor::Component& status_component, rmcs_executor::Component& command_component,
        const std::string& name_prefix) {
        status_component.register_output(name_prefix + "/angle", angle_output_, 0.0);
        status_component.register_output(name_prefix + "/raw_angle", raw_angle_output_, 0);
        status_component.register_output(name_prefix + "/velocity", velocity_output_, 0.0);
        status_component.register_output(name_prefix + "/torque", torque_output_, 0.0);
        status_component.register_output(name_prefix + "/temperature", temperature_output_, 0.0);
        status_component.register_output(name_prefix + "/max_torque", max_torque_output_, 0.0);

        command_component.register_input(name_prefix + "/control_torque", control_torque_, false);
    }

    DMMotor(
        rmcs_executor::Component& status_component, rmcs_executor::Component& command_component,
        const std::string& name_prefix, const Config& config)
        : DMMotor(status_component, command_component, name_prefix) {
        configure(config);
    }

    DMMotor(const DMMotor&) = delete;
    DMMotor& operator=(const DMMotor&) = delete;
    DMMotor(DMMotor&&) = delete;
    DMMotor& operator=(DMMotor&&) = delete;

    void configure(const Config& config) {
        if (!std::isfinite(config.gear_ratio) || config.gear_ratio <= 0.0)
            throw std::invalid_argument{"DMMotor gear_ratio must be positive"};

        switch (config.motor_type) {
        case Type::kDM8009:
            p_max_ = 12.5;
            v_max_ = 25.0;
            t_max_ = 40.0;
            break;
        default: std::unreachable();
        }

        encoder_zero_point_ = std::clamp(config.encoder_zero_point, 0, kRawAngleMax);
        last_raw_angle_ = encoder_zero_point_;

        gear_ratio_ = config.gear_ratio;
        reversed_ = config.reversed;
        multi_turn_angle_enabled_ = config.multi_turn_angle_enabled;
        angle_zero_to_2pi_enabled_ = config.angle_zero_to_2pi_enabled;

        multi_turn_initialized_ = false;
        multi_turn_motor_angle_ = 0.0;

        max_torque_ = t_max_ * gear_ratio_;
        *max_torque_output_ = max_torque_;
    }

    void store_status(std::span<const std::byte> can_data) {
        if (can_data.size() != sizeof(CanPacket8)) [[unlikely]]
            return;

        can_packet_.store(CanPacket8{can_data}, std::memory_order::relaxed);
        feedback_received_.store(true, std::memory_order::release);
    }

    void update_status() {
        if (!feedback_received_.load(std::memory_order::acquire))
            return;

        const auto bytes =
            std::bit_cast<Bytes8>(can_packet_.load(std::memory_order::relaxed));

        motor_id_ = bytes[0] & 0x0Fu;
        state_ = static_cast<uint8_t>(bytes[0] >> 4);

        const uint32_t p_raw = (static_cast<uint32_t>(bytes[1]) << 8) | bytes[2];
        const uint32_t v_raw = (static_cast<uint32_t>(bytes[3]) << 4) | (bytes[4] >> 4);
        const uint32_t t_raw = (static_cast<uint32_t>(bytes[4] & 0x0Fu) << 8) | bytes[5];

        const double sign = reversed_ ? -1.0 : 1.0;
        const double wire_pos = raw_to_wire_angle(p_raw);
        const double zero_wire = raw_to_wire_angle(static_cast<uint32_t>(encoder_zero_point_));
        const double single_turn = rmcs_utility::normalize_angle(wire_pos - zero_wire);

        if (!multi_turn_angle_enabled_) {
            double signed_angle = sign * single_turn;
            if (angle_zero_to_2pi_enabled_ && signed_angle < 0.0)
                signed_angle += kTwoPi;
            angle_ = signed_angle / gear_ratio_;
        } else {
            if (!multi_turn_initialized_) {
                multi_turn_motor_angle_ = single_turn;
                multi_turn_initialized_ = true;
            } else {
                const double prev_wire =
                    raw_to_wire_angle(static_cast<uint32_t>(last_raw_angle_));
                multi_turn_motor_angle_ += rmcs_utility::normalize_angle(wire_pos - prev_wire);
            }
            angle_ = (sign * multi_turn_motor_angle_) / gear_ratio_;
        }

        last_raw_angle_ = static_cast<int>(p_raw);
        velocity_ = sign * uint_to_double(v_raw, -v_max_, v_max_, 12) / gear_ratio_;
        torque_ = sign * gear_ratio_ * uint_to_double(t_raw, -t_max_, t_max_, 12);

        mos_temperature_ = static_cast<double>(bytes[6]);
        coil_temperature_ = static_cast<double>(bytes[7]);
        temperature_ = coil_temperature_;

        *angle_output_ = angle();
        *raw_angle_output_ = last_raw_angle();
        *velocity_output_ = velocity();
        *torque_output_ = torque();
        *temperature_output_ = temperature();
    }

    int64_t calibrate_zero_point() {
        multi_turn_motor_angle_ = 0.0;
        multi_turn_initialized_ = false;
        encoder_zero_point_ = last_raw_angle_;
        return encoder_zero_point_;
    }

    int64_t last_raw_angle() const { return last_raw_angle_; }

    double angle() const { return angle_; }
    double velocity() const { return velocity_; }
    double torque() const { return torque_; }
    double max_torque() const { return max_torque_; }
    double temperature() const { return temperature_; }
    double mos_temperature() const { return mos_temperature_; }
    double coil_temperature() const { return coil_temperature_; }

    uint8_t state() const { return state_; }
    uint8_t motor_id() const { return motor_id_; }
    bool has_feedback() const { return feedback_received_.load(std::memory_order::acquire); }

    double control_torque() const {
        if (control_torque_.ready()) [[likely]]
            return *control_torque_;
        return 0.0;
    }

    constexpr static CanPacket8 generate_enable_command() {
        return std::bit_cast<CanPacket8>(Bytes8{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC});
    }

    constexpr static CanPacket8 generate_disable_command() {
        return std::bit_cast<CanPacket8>(Bytes8{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD});
    }

    constexpr static CanPacket8 generate_clear_error_command() {
        return std::bit_cast<CanPacket8>(Bytes8{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB});
    }

    CanPacket8 generate_torque_command(double control_torque) const {
        const double sign = reversed_ ? -1.0 : 1.0;
        const double wire_torque = std::isfinite(control_torque)
                                     ? std::clamp(sign * control_torque / gear_ratio_, -t_max_, t_max_)
                                     : 0.0;
        const uint32_t t_raw = double_to_uint(wire_torque, -t_max_, t_max_, 12);

        Bytes8 bytes{};
        bytes[6] = static_cast<uint8_t>((t_raw >> 8) & 0x0Fu);
        bytes[7] = static_cast<uint8_t>(t_raw);
        return std::bit_cast<CanPacket8>(bytes);
    }

    CanPacket8 generate_torque_command() const { return generate_torque_command(control_torque()); }

private:
    using Bytes8 = std::array<uint8_t, 8>;

    static constexpr double kTwoPi = 2.0 * std::numbers::pi;
    static constexpr int kRawAngleMax = 65535;
    static constexpr int kRawZeroPoint = 32767;

    double raw_to_wire_angle(uint32_t raw) const {
        return (static_cast<double>(raw) - static_cast<double>(kRawZeroPoint))
             * (2.0 * p_max_ / static_cast<double>(kRawAngleMax));
    }

    static uint32_t double_to_uint(double x, double lo, double hi, unsigned bits) {
        const uint32_t max_raw = (1u << bits) - 1u;
        if (!(x > lo))
            return 0;
        if (x >= hi)
            return max_raw;
        return static_cast<uint32_t>((x - lo) * static_cast<double>(max_raw) / (hi - lo));
    }

    static double uint_to_double(uint32_t raw, double lo, double hi, unsigned bits) {
        const uint32_t max_raw = (1u << bits) - 1u;
        return static_cast<double>(raw) * (hi - lo) / static_cast<double>(max_raw) + lo;
    }

    std::atomic<CanPacket8> can_packet_{CanPacket8{uint64_t{0}}};
    std::atomic<bool> feedback_received_{false};

    double gear_ratio_ = 1.0;
    bool reversed_ = false;
    bool multi_turn_angle_enabled_ = false;
    bool angle_zero_to_2pi_enabled_ = false;
    int encoder_zero_point_ = kRawZeroPoint;

    double p_max_ = 12.5;
    double v_max_ = 25.0;
    double t_max_ = 40.0;

    bool multi_turn_initialized_ = false;
    double multi_turn_motor_angle_ = 0.0;
    int last_raw_angle_ = kRawZeroPoint;

    uint8_t motor_id_ = 0;
    uint8_t state_ = 0;

    double angle_ = 0.0;
    double velocity_ = 0.0;
    double torque_ = 0.0;
    double max_torque_ = 0.0;
    double temperature_ = 0.0;
    double mos_temperature_ = 0.0;
    double coil_temperature_ = 0.0;

    rmcs_executor::Component::OutputInterface<double> angle_output_;
    rmcs_executor::Component::OutputInterface<int64_t> raw_angle_output_;
    rmcs_executor::Component::OutputInterface<double> velocity_output_;
    rmcs_executor::Component::OutputInterface<double> torque_output_;
    rmcs_executor::Component::OutputInterface<double> temperature_output_;
    rmcs_executor::Component::OutputInterface<double> max_torque_output_;

    rmcs_executor::Component::InputInterface<double> control_torque_;
};

} // namespace rmcs_core::hardware::device
