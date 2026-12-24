#pragma once

#include <atomic>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <string>
#include <utility>

#include <rmcs_executor/component.hpp>

#include "hardware/device/can_packet.hpp"

namespace rmcs_core::hardware::device {

class Encoder {
public:
    enum class Type : uint8_t {
        kOld,
        kKTH7823,
    };

    struct Config {
        explicit Config(Type type)
            : encoder_type(type) {}

        Config& set_encoder_zero_point(int value) { return encoder_zero_point = value, *this; }
        Config& set_gear_ratio(double value) { return gear_ratio = value, *this; }
        Config& set_reversed() { return reversed = true, *this; }
        Config& enable_multi_turn_angle() { return multi_turn_angle_enabled = true, *this; }
        Config& enable_angle_zero_to_2pi() { return angle_zero_to_2pi_enabled = true, *this; }

        Type encoder_type;
        int encoder_zero_point = 0;
        double gear_ratio = 1.0;
        bool reversed = false;
        bool multi_turn_angle_enabled = false;
        bool angle_zero_to_2pi_enabled = false;
    };

    Encoder(rmcs_executor::Component& status_component, const std::string& name_prefix) {
        status_component.register_output(name_prefix + "/angle", angle_output_, 0.0);
        status_component.register_output(name_prefix + "/raw_angle", raw_angle_output_, 0);
    }

    Encoder(
        rmcs_executor::Component& status_component, const std::string& name_prefix,
        const Config& config)
        : Encoder(status_component, name_prefix) {
        configure(config);
    }

    Encoder(const Encoder&) = delete;
    Encoder& operator=(const Encoder&) = delete;
    Encoder(Encoder&&) = delete;
    Encoder& operator=(Encoder&&) = delete;

    void configure(const Config& config) {
        multi_turn_encoder_count_ = 0;
        last_raw_angle_ = 0;
        type_ = config.encoder_type;

        switch (config.encoder_type) {
        case Type::kOld: raw_angle_modulus_ = 1 << 18; break;
        case Type::kKTH7823: raw_angle_modulus_ = 1 << 16; break;
        default: std::unreachable();
        }

        // Make sure raw_angle_modulus_ is a power of 2
        encoder_zero_point_ = config.encoder_zero_point & (raw_angle_modulus_ - 1);

        gear_ratio_ = config.gear_ratio;
        multi_turn_angle_enabled_ = config.multi_turn_angle_enabled;
        angle_zero_to_2pi_enabled_ = config.angle_zero_to_2pi_enabled;

        const double sign = config.reversed ? -1.0 : 1.0;
        status_angle_to_angle_coefficient_ =
            sign / (raw_angle_modulus_ * gear_ratio_) * 2 * std::numbers::pi;
    }

    void store_status(std::span<const std::byte> can_data) {
        if (can_data.size() != sizeof(CanPacket8)) [[unlikely]]
            return;

        can_packet_.store(CanPacket8{can_data}, std::memory_order::relaxed);
    }

    void update_status() {
        const auto raw_packet =
            std::bit_cast<uint64_t>(can_packet_.load(std::memory_order::relaxed));

        int raw_angle = 0;
        switch (type_) {
        case Type::kOld: raw_angle = static_cast<int>(raw_packet & 0x3FFFFu); break;
        case Type::kKTH7823: raw_angle = static_cast<int>((raw_packet >> 48) & 0xFFFFu); break;
        default: std::unreachable();
        }

        // Angle unit: rad
        int calibrated_raw_angle = raw_angle - encoder_zero_point_;
        if (calibrated_raw_angle < 0)
            calibrated_raw_angle += raw_angle_modulus_;
        if (!multi_turn_angle_enabled_) {
            if (!angle_zero_to_2pi_enabled_) {
                const double half_modulus = raw_angle_modulus_ / 2.0;
                angle_ = status_angle_to_angle_coefficient_
                       * (static_cast<double>(calibrated_raw_angle) <= half_modulus
                              ? static_cast<double>(calibrated_raw_angle)
                              : static_cast<double>(calibrated_raw_angle) - raw_angle_modulus_);
            } else {
                angle_ =
                    status_angle_to_angle_coefficient_ * static_cast<double>(calibrated_raw_angle);
            }
        } else {
            auto diff =
                (calibrated_raw_angle - multi_turn_encoder_count_) & (raw_angle_modulus_ - 1);
            if (diff > (raw_angle_modulus_ >> 1))
                diff -= raw_angle_modulus_;

            multi_turn_encoder_count_ += diff;
            angle_ =
                status_angle_to_angle_coefficient_ * static_cast<double>(multi_turn_encoder_count_);
        }
        last_raw_angle_ = raw_angle;

        *angle_output_ = angle();
        *raw_angle_output_ = last_raw_angle();
    }

    int64_t calibrate_zero_point() {
        multi_turn_encoder_count_ = 0;
        encoder_zero_point_ = last_raw_angle_;
        return encoder_zero_point_;
    }

    int64_t last_raw_angle() const { return last_raw_angle_; }

    double angle() const { return angle_; }

private:
    Type type_ = Type::kKTH7823;
    int raw_angle_modulus_ = 1 << 16;

    double gear_ratio_ = 1.0;
    bool multi_turn_angle_enabled_ = false;
    bool angle_zero_to_2pi_enabled_ = false;
    int encoder_zero_point_ = 0;

    double status_angle_to_angle_coefficient_ = 0.0;

    std::atomic<CanPacket8> can_packet_{CanPacket8{uint64_t{0}}};

    int64_t multi_turn_encoder_count_ = 0;
    int last_raw_angle_ = 0;

    double angle_ = 0.0;

    rmcs_executor::Component::OutputInterface<double> angle_output_;
    rmcs_executor::Component::OutputInterface<int64_t> raw_angle_output_;
};

} // namespace rmcs_core::hardware::device
