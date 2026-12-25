#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>

#include <rmcs_executor/component.hpp>
#include <rmcs_utility/normalize_angle.hpp>

#include "hardware/device/can_packet.hpp"

namespace rmcs_core::hardware::device {

// Protocol: docs/zh-cn/can-protocol_v0.1.1.md (HPM53M1 + G6618, built-in 50:1 gearbox).
// Wire quantities are output-shaft user coordinates; MIT t_ff is +/-10 Nm, feedback T is +/-200 Nm.
class JimiDynamic {
public:
    enum class Type : uint8_t {
        kG6618,
    };

    struct Config {
        explicit Config(Type type)
            : motor_type(type) {}

        Config& set_encoder_zero_point(int value) { return encoder_zero_point = value, *this; }
        Config& set_gear_ratio(double value) { return gear_ratio = value, *this; }
        Config& set_reversed() { return reversed = true, *this; }
        Config& enable_multi_turn_angle() { return multi_turn_angle_enabled = true, *this; }
        Config& enable_angle_zero_to_2pi() { return angle_zero_to_2pi_enabled = true, *this; }
        Config& set_node_id(uint8_t value) { return node_id = value, *this; }

        Type motor_type;
        int encoder_zero_point = kRawZeroPoint;
        double gear_ratio = 1.0; // Additional transmission after the built-in 50:1 gearbox.
        bool reversed = false;
        bool multi_turn_angle_enabled = false;
        bool angle_zero_to_2pi_enabled = false;
        uint8_t node_id = 1;
    };

    JimiDynamic(
        rmcs_executor::Component& status_component, rmcs_executor::Component& command_component,
        const std::string& name_prefix) {
        status_component.register_output(name_prefix + "/angle", angle_output_, kNan);
        status_component.register_output(name_prefix + "/raw_angle", raw_angle_output_, 0);
        status_component.register_output(name_prefix + "/velocity", velocity_output_, kNan);
        status_component.register_output(name_prefix + "/torque", torque_output_, kNan);
        status_component.register_output(name_prefix + "/temperature", temperature_output_, kNan);
        status_component.register_output(name_prefix + "/max_torque", max_torque_output_, 0.0);
        status_component.register_output(name_prefix + "/motor", motor_output_, this);

        command_component.register_input(name_prefix + "/control_torque", control_torque_, false);
        command_component.register_input(
            name_prefix + "/control_velocity", control_velocity_, false);
        command_component.register_input(name_prefix + "/control_angle", control_angle_, false);
    }

    JimiDynamic(
        rmcs_executor::Component& status_component, rmcs_executor::Component& command_component,
        const std::string& name_prefix, const Config& config)
        : JimiDynamic(status_component, command_component, name_prefix) {
        configure(config);
    }

    JimiDynamic(const JimiDynamic&) = delete;
    JimiDynamic& operator=(const JimiDynamic&) = delete;

    void configure(const Config& config) {
        if (!std::isfinite(config.gear_ratio) || config.gear_ratio <= 0.0)
            throw std::invalid_argument{"JimiDynamic gear_ratio must be positive"};

        double max_torque = 0.0;
        switch (config.motor_type) {
        case Type::kG6618:
            p_max_ = 12.5;
            v_max_ = 30.0;
            t_ff_max_ = 10.0;
            t_fb_max_ = 200.0;
            kp_max_ = 500.0;
            kd_max_ = 5.0;
            // Peak boost 30 A * kt(0.117 Nm/A) * reducer(50) = 175.5 Nm (protocol §7).
            max_torque = 175.5;
            break;
        default: std::unreachable();
        }

        // Protocol §2: node_id is 4-bit (0..15); out-of-range falls back to 1.
        node_id_ = (config.node_id > 15) ? uint8_t{1} : static_cast<uint8_t>(config.node_id & 0x0Fu);

        // POS_raw spans [-12.5, +12.5] rad across [0, 65535] (not a modular 2*pi revolution).
        encoder_zero_point_ = std::clamp(config.encoder_zero_point, 0, kRawAngleMax);
        last_raw_angle_ = encoder_zero_point_;

        gear_ratio_ = config.gear_ratio;
        reversed_ = config.reversed;
        multi_turn_angle_enabled_ = config.multi_turn_angle_enabled;
        angle_zero_to_2pi_enabled_ = config.angle_zero_to_2pi_enabled;

        multi_turn_initialized_ = false;
        multi_turn_motor_angle_ = 0.0;

        max_torque_ = max_torque * gear_ratio_;
        *max_torque_output_ = max_torque_;
        configured_.store(true, std::memory_order::release);
    }

    // Caller routes standard 8-byte CAN frames with get_feedback_id() (0x180 | node_id) here.
    void store_status(std::span<const std::byte> can_data) {
        if (can_data.size() != sizeof(CanPacket8)) [[unlikely]]
            return;

        const uint8_t rx_node = std::to_integer<uint8_t>(can_data[0]) & 0x0Fu;
        if (configured_.load(std::memory_order::acquire) && rx_node != node_id_) [[unlikely]]
            return;

        can_packet_.store(CanPacket8{can_data}, std::memory_order::relaxed);
        feedback_received_.store(true, std::memory_order::release);
    }

    void update_status() {
        if (!feedback_received_.load(std::memory_order::acquire)) {
            angle_ = kNan;
            velocity_ = kNan;
            torque_ = kNan;
            temperature_ = kNan;
            *angle_output_ = kNan;
            *velocity_output_ = kNan;
            *torque_output_ = kNan;
            *temperature_output_ = kNan;
            return;
        }

        const auto bytes =
            std::bit_cast<Bytes8>(can_packet_.load(std::memory_order::relaxed));

        rx_node_id_ = bytes[0] & 0x0Fu;
        state_ = static_cast<uint8_t>(bytes[0] >> 4);

        const uint32_t p_raw = (static_cast<uint32_t>(bytes[1]) << 8) | bytes[2];
        const uint32_t v_raw = (static_cast<uint32_t>(bytes[3]) << 4) | (bytes[4] >> 4);
        const uint32_t t_raw = (static_cast<uint32_t>(bytes[4] & 0x0Fu) << 8) | bytes[5];

        // Protocol §5: D6/D7 are clamped to 0..254 C when valid; 0xFF indicates open/invalid NTC.
        mos_temperature_ = (bytes[6] == 0xFFu) ? kNan : static_cast<double>(bytes[6]);
        rotor_temperature_ = (bytes[7] == 0xFFu) ? kNan : static_cast<double>(bytes[7]);
        temperature_ = std::isfinite(mos_temperature_) ? mos_temperature_ : rotor_temperature_;
        *temperature_output_ = temperature_;

        // Protocol §5 / §5.1: ERR == 0xF indicates invalid feedback, uncalibrated state, or fault
        // latch where POS/VEL/T may be dummy physical-zero (7F FF 7F F7 FF).
        if (state_ == 0x0Fu) {
            multi_turn_initialized_ = false;
            angle_ = kNan;
            velocity_ = kNan;
            torque_ = kNan;
            *angle_output_ = kNan;
            *velocity_output_ = kNan;
            *torque_output_ = kNan;
            return;
        }

        const double sign = reversed_ ? -1.0 : 1.0;
        const double wire_pos = raw_to_wire_angle(p_raw);
        const double zero_wire = zero_wire_angle();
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
        torque_ = sign * gear_ratio_ * uint_to_double(t_raw, -t_fb_max_, t_fb_max_, 12);

        *angle_output_ = angle_;
        *raw_angle_output_ = last_raw_angle();
        *velocity_output_ = velocity_;
        *torque_output_ = torque_;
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
    double rotor_temperature() const { return rotor_temperature_; }

    uint8_t state() const { return state_; }
    uint8_t node_id() const { return node_id_; }
    bool has_feedback() const { return feedback_received_.load(std::memory_order::acquire); }
    bool feedback_valid() const { return has_feedback() && state_ != 0x0Fu; }

    double control_torque() const {
        if (control_torque_.ready()) [[likely]]
            return *control_torque_;
        return kNan;
    }

    double control_velocity() const {
        if (control_velocity_.ready()) [[likely]]
            return *control_velocity_;
        return kNan;
    }

    double control_angle() const {
        if (control_angle_.ready()) [[likely]]
            return *control_angle_;
        return kNan;
    }

    // ---- Command encapsulation (protocol v0.1.1 §3, §4, §9, §11) ----

    constexpr static CanPacket8 enable_command() {
        return std::bit_cast<CanPacket8>(Bytes8{0xFC, 0, 0, 0, 0, 0, 0, 0});
    }
    constexpr static CanPacket8 close_command() {
        return std::bit_cast<CanPacket8>(Bytes8{0xFD, 0, 0, 0, 0, 0, 0, 0});
    }
    constexpr static CanPacket8 clear_error_command() {
        return std::bit_cast<CanPacket8>(Bytes8{0xFE, 0, 0, 0, 0, 0, 0, 0});
    }

    // MIT zero-torque frame (0x11N): releases output while keeping FOC enabled and polling status.
    // Echoes last valid raw position so firmware's 90-deg MIT entry check does not reject it.
    CanPacket8 generate_zero_torque_command() const {
        const uint32_t pr = feedback_valid() ? static_cast<uint32_t>(last_raw_angle_)
                                             : static_cast<uint32_t>(kRawZeroPoint);
        constexpr uint32_t vr = 0x7FFu; // 0.0 rad/s
        constexpr uint32_t tr = 0x7FFu; // 0.0 Nm
        return pack_mit_raw(pr, vr, 0u, 0u, tr);
    }

    CanPacket8 generate_torque_command(double control_torque) const {
        if (!feedback_valid() || !std::isfinite(control_torque))
            return generate_zero_torque_command();

        const double sign = reversed_ ? -1.0 : 1.0;
        const double wire_tff =
            std::clamp(sign * control_torque / gear_ratio_, -t_ff_max_, t_ff_max_);
        const uint32_t pr = static_cast<uint32_t>(last_raw_angle_);
        constexpr uint32_t vr = 0x7FFu;
        const uint32_t tr = double_to_uint(wire_tff, -t_ff_max_, t_ff_max_, 12);
        return pack_mit_raw(pr, vr, 0u, 0u, tr);
    }

    CanPacket8 generate_torque_command() const { return generate_torque_command(control_torque()); }

    // MIT command (0x11N): arguments use user coordinates; gains are Nm/rad and Nm/(rad/s).
    CanPacket8 generate_mit_command(
        double position, double velocity, double kp, double kd, double torque,
        double current_angle = kNan) const {
        const double current_pos = std::isfinite(current_angle) ? current_angle : angle_;
        if (!feedback_valid() || !std::isfinite(current_pos) || !std::isfinite(position)
            || !std::isfinite(velocity) || !std::isfinite(kp) || !std::isfinite(kd)
            || !std::isfinite(torque)) {
            return generate_zero_torque_command();
        }

        // Protocol §4.1: firmware rejects frames whose nearest-turn error exceeds 90 deg.
        constexpr double kMaxPosErr = 1.48; // ~84.8 deg
        const double pos_err = std::clamp(
            rmcs_utility::normalize_angle(position - current_pos), -kMaxPosErr, kMaxPosErr);
        const double clamped_pos = current_pos + pos_err;

        const double sign = reversed_ ? -1.0 : 1.0;
        const double zero_wire = zero_wire_angle();
        const double current_wire = raw_to_wire_angle(static_cast<uint32_t>(last_raw_angle_));
        const double raw_target_wire = sign * gear_ratio_ * clamped_pos + zero_wire;
        const double wire_pos =
            raw_target_wire + kTwoPi * std::round((current_wire - raw_target_wire) / kTwoPi);

        const double wire_vel = sign * gear_ratio_ * velocity;
        const double wire_kp = kp / (gear_ratio_ * gear_ratio_);
        const double wire_kd = kd / (gear_ratio_ * gear_ratio_);
        const double wire_tff = sign * torque / gear_ratio_;

        const uint32_t pr = double_to_uint(wire_pos, -p_max_, p_max_, 16);
        const uint32_t vr = double_to_uint(wire_vel, -v_max_, v_max_, 12);
        const uint32_t kr = double_to_uint(wire_kp, 0.0, kp_max_, 12);
        const uint32_t dr = double_to_uint(wire_kd, 0.0, kd_max_, 12);
        const uint32_t tr = double_to_uint(wire_tff, -t_ff_max_, t_ff_max_, 12);
        return pack_mit_raw(pr, vr, kr, dr, tr);
    }

    // Position-velocity mode (0x12N): single-turn target wrapped to [0, 2*pi), speed in [0.01, 30].
    CanPacket8 generate_position_velocity_command(double position, double velocity) const {
        Bytes8 out{};
        if (!std::isfinite(position)) {
            put_f32_le(out, 0, current_single_turn_wire_angle());
            put_f32_le(out, 4, 0.01f);
            return std::bit_cast<CanPacket8>(out);
        }

        const double speed = std::isfinite(velocity)
                               ? std::clamp(std::abs(gear_ratio_ * velocity), 0.01, v_max_)
                               : v_max_;
        put_f32_le(out, 0, static_cast<float>(position_to_single_turn_wire_angle(position)));
        put_f32_le(out, 4, static_cast<float>(speed));
        return std::bit_cast<CanPacket8>(out);
    }

    CanPacket8 generate_position_velocity_command() const {
        return generate_position_velocity_command(control_angle(), control_velocity());
    }

    // Velocity mode (0x13N): float32 LE rad/s; must be finite (protocol §4.3).
    CanPacket8 generate_velocity_command(double velocity) const {
        Bytes8 out{};
        const double sign = reversed_ ? -1.0 : 1.0;
        const float wire_vel =
            std::isfinite(velocity) ? static_cast<float>(sign * gear_ratio_ * velocity) : 0.0f;
        put_f32_le(out, 0, wire_vel);
        return std::bit_cast<CanPacket8>(out);
    }

    CanPacket8 generate_velocity_command() const {
        return generate_velocity_command(control_velocity());
    }

    // Force-position mode (0x14N): single-turn [0, 2*pi), speed [0.01, 100] rad/s, current_ratio
    // in [0, 1] (note §4.4: i_raw == 0 means NO extra current limit, not zero current).
    CanPacket8 generate_force_position_command(
        double position, double velocity, double current_ratio) const {
        Bytes8 out{};
        if (!std::isfinite(position) || !std::isfinite(velocity)
            || !std::isfinite(current_ratio)) {
            put_f32_le(out, 0, current_single_turn_wire_angle());
            put_u16_le(out, 4, 1u); // 0.01 rad/s
            put_u16_le(out, 6, 1u); // 0.0001 p.u. (~minimum current, NOT 0 which means unlimited)
            return std::bit_cast<CanPacket8>(out);
        }

        const double speed = std::clamp(std::abs(gear_ratio_ * velocity), 0.01, 100.0);
        const double ratio = std::clamp(current_ratio, 0.0, 1.0);
        const auto v_raw = static_cast<uint16_t>(std::round(speed * 100.0));
        const auto i_raw = static_cast<uint16_t>(std::round(ratio * 10000.0));

        put_f32_le(out, 0, static_cast<float>(position_to_single_turn_wire_angle(position)));
        put_u16_le(out, 4, v_raw);
        put_u16_le(out, 6, i_raw);
        return std::bit_cast<CanPacket8>(out);
    }

    uint16_t get_torque_command_id() const { return 0x110u | (node_id_ & 0x0Fu); }
    uint16_t get_mit_command_id() const { return 0x110u | (node_id_ & 0x0Fu); }
    uint16_t get_position_velocity_command_id() const { return 0x120u | (node_id_ & 0x0Fu); }
    uint16_t get_velocity_command_id() const { return 0x130u | (node_id_ & 0x0Fu); }
    uint16_t get_force_position_command_id() const { return 0x140u | (node_id_ & 0x0Fu); }
    uint16_t get_enable_id() const { return 0x150u | (node_id_ & 0x0Fu); }
    uint16_t get_close_id() const { return 0x160u | (node_id_ & 0x0Fu); }
    uint16_t get_clear_error_id() const { return 0x170u | (node_id_ & 0x0Fu); }
    uint16_t get_feedback_id() const { return 0x180u | (node_id_ & 0x0Fu); }
    uint8_t get_id() const { return node_id_; }

private:
    using Bytes8 = std::array<uint8_t, 8>;

    static constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
    static constexpr double kTwoPi = 2.0 * std::numbers::pi;
    static constexpr int kRawAngleMax = 65535;
    static constexpr int kRawZeroPoint = 32767; // 0x7FFF -> physical 0 rad in [-12.5, +12.5]

    static CanPacket8
        pack_mit_raw(uint32_t pr, uint32_t vr, uint32_t kr, uint32_t dr, uint32_t tr) {
        const Bytes8 bytes{
            static_cast<uint8_t>(pr >> 8),
            static_cast<uint8_t>(pr),
            static_cast<uint8_t>(vr >> 4),
            static_cast<uint8_t>(((vr & 0x0Fu) << 4) | ((kr >> 8) & 0x0Fu)),
            static_cast<uint8_t>(kr),
            static_cast<uint8_t>(dr >> 4),
            static_cast<uint8_t>(((dr & 0x0Fu) << 4) | ((tr >> 8) & 0x0Fu)),
            static_cast<uint8_t>(tr),
        };
        return std::bit_cast<CanPacket8>(bytes);
    }

    double raw_to_wire_angle(uint32_t raw) const {
        return (static_cast<double>(raw) - static_cast<double>(kRawZeroPoint))
             * (2.0 * p_max_ / static_cast<double>(kRawAngleMax));
    }

    double zero_wire_angle() const {
        return raw_to_wire_angle(static_cast<uint32_t>(encoder_zero_point_));
    }

    double position_to_single_turn_wire_angle(double position) const {
        const double sign = reversed_ ? -1.0 : 1.0;
        double wire_angle = std::fmod(sign * gear_ratio_ * position + zero_wire_angle(), kTwoPi);
        if (wire_angle < 0.0)
            wire_angle += kTwoPi;
        return wire_angle;
    }

    float current_single_turn_wire_angle() const {
        if (!feedback_valid())
            return 0.0f;
        double wire =
            std::fmod(raw_to_wire_angle(static_cast<uint32_t>(last_raw_angle_)), kTwoPi);
        if (wire < 0.0)
            wire += kTwoPi;
        return static_cast<float>(wire);
    }

    static void put_f32_le(Bytes8& out, std::size_t off, float value) {
        const uint32_t u = std::bit_cast<uint32_t>(value);
        out[off + 0] = static_cast<uint8_t>(u);
        out[off + 1] = static_cast<uint8_t>(u >> 8);
        out[off + 2] = static_cast<uint8_t>(u >> 16);
        out[off + 3] = static_cast<uint8_t>(u >> 24);
    }

    static void put_u16_le(Bytes8& out, std::size_t off, uint16_t value) {
        out[off + 0] = static_cast<uint8_t>(value);
        out[off + 1] = static_cast<uint8_t>(value >> 8);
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
    std::atomic<bool> configured_{false};

    double gear_ratio_ = 1.0;
    bool reversed_ = false;
    bool multi_turn_angle_enabled_ = false;
    bool angle_zero_to_2pi_enabled_ = false;
    int encoder_zero_point_ = kRawZeroPoint;

    double p_max_ = 12.5;
    double v_max_ = 30.0;
    double t_ff_max_ = 10.0;
    double t_fb_max_ = 200.0;
    double kp_max_ = 500.0;
    double kd_max_ = 5.0;

    bool multi_turn_initialized_ = false;
    double multi_turn_motor_angle_ = 0.0;
    int last_raw_angle_ = kRawZeroPoint;

    uint8_t node_id_ = 1;
    uint8_t rx_node_id_ = 0;
    uint8_t state_ = 0;

    double angle_ = kNan;
    double velocity_ = kNan;
    double torque_ = kNan;
    double max_torque_ = 0.0;
    double temperature_ = kNan;
    double mos_temperature_ = kNan;
    double rotor_temperature_ = kNan;

    rmcs_executor::Component::OutputInterface<double> angle_output_;
    rmcs_executor::Component::OutputInterface<int64_t> raw_angle_output_;
    rmcs_executor::Component::OutputInterface<double> velocity_output_;
    rmcs_executor::Component::OutputInterface<double> torque_output_;
    rmcs_executor::Component::OutputInterface<double> temperature_output_;
    rmcs_executor::Component::OutputInterface<double> max_torque_output_;
    rmcs_executor::Component::OutputInterface<JimiDynamic*> motor_output_;

    rmcs_executor::Component::InputInterface<double> control_torque_;
    rmcs_executor::Component::InputInterface<double> control_velocity_;
    rmcs_executor::Component::InputInterface<double> control_angle_;
};

using JimiDynamicType = JimiDynamic::Type;
using JimiDynamicConfig = JimiDynamic::Config;

} // namespace rmcs_core::hardware::device
