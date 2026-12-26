#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>

#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/game_stage.hpp>
#include <rmcs_msgs/robot_id.hpp>
#include <rmcs_msgs/serial_interface.hpp>
#include <rmcs_utility/crc/dji_crc.hpp>

#include "referee/command/field.hpp"
#include "referee/frame.hpp"

namespace rmcs_core::referee {
using namespace command;

class Command
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    Command()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , next_sent_(std::chrono::steady_clock::time_point::min())
        , interaction_next_sent_(std::chrono::steady_clock::time_point::min())
        , map_marker_next_sent_(std::chrono::steady_clock::time_point::min())
        , text_display_next_sent_(std::chrono::steady_clock::time_point::min()) {

        get_parameter_or("max_interaction_hz", max_interaction_hz_, max_interaction_hz_);
        max_interaction_hz_ = std::clamp(max_interaction_hz_, 1.0, 30.0);

        register_input("/predefined/timestamp", timestamp_, false);
        register_input("/referee/serial", serial_, false);
        register_input("/referee/id", robot_id_, false);
        register_input("/referee/game/stage", game_stage_, false);
        register_input("/referee/ally/base/hp", ally_base_hp_, false);

        register_input("/referee/command/interaction", interaction_field_, false);
        register_input("/referee/command/map_marker", map_marker_field_, false);
        register_input("/referee/command/text_display", text_display_field_, false);

        register_output("/referee/command/bandwidth_scale", bandwidth_scale_, 1.0);
    }

    void before_updating() override {
        if (!interaction_field_.ready())
            interaction_field_.bind_directly(empty_field_);
        if (!map_marker_field_.ready())
            map_marker_field_.bind_directly(empty_field_);
        if (!text_display_field_.ready())
            text_display_field_.bind_directly(empty_field_);
    }

    void update() override {
        if (!serial_.ready())
            return;

        using namespace std::chrono_literals;
        const auto now = timestamp_.ready() ? *timestamp_ : std::chrono::steady_clock::now();
        auto& serial = const_cast<rmcs_msgs::SerialInterface&>(*serial_);

        const double lambda = compute_logistics_scale();
        *bandwidth_scale_ = lambda;

        if (now < next_sent_)
            return;

        constexpr auto one_second = std::chrono::steady_clock::duration(1s);
        size_t data_length;
        if (now >= interaction_next_sent_ && !interaction_field_->empty()) {
            const auto interval_ns = static_cast<int64_t>(
                std::llround(1e9 / std::clamp(max_interaction_hz_, 1.0, 30.0)));
            interaction_next_sent_ = now + std::chrono::nanoseconds{interval_ns};
            frame_.body.command_id = 0x0301;
            data_length = interaction_field_->write(frame_.body.data);
        } else if (now >= map_marker_next_sent_ && !map_marker_field_->empty()) {
            map_marker_next_sent_ = now + (one_second / 1);   // 1hz max
            frame_.body.command_id = 0x0307;
            data_length = map_marker_field_->write(frame_.body.data);
        } else if (now >= text_display_next_sent_ && !text_display_field_->empty()) {
            text_display_next_sent_ = now + (one_second / 3); // 3hz max
            frame_.body.command_id = 0x0308;
            data_length = text_display_field_->write(frame_.body.data);
        } else {
            return;
        }

        // TODO(qzh): Assert data length.

        frame_.header.sof = sof_value;
        frame_.header.data_length = data_length;
        frame_.header.sequence = 0;
        rmcs_utility::dji_crc::append_crc8(frame_.header);

        auto frame_size =
            sizeof(frame_.header) + sizeof(frame_.body.command_id) + data_length + sizeof(uint16_t);
        rmcs_utility::dji_crc::append_crc16(&frame_, frame_size);

        serial.write(reinterpret_cast<std::byte*>(&frame_), frame_size);

        // RM 2027 protocol: effective bandwidth = round(base_bps * lambda).
        const double effective_bps = std::max(1.0, std::round(base_bandwidth_bps() * lambda));
        const auto byte_wait_ns = static_cast<int64_t>(
            std::llround(static_cast<double>(frame_size) * 1e9 / effective_bps));
        next_sent_ = now + std::chrono::nanoseconds{byte_wait_ns};
    }

private:
    static constexpr double kBaseMaxHp = 10000.0;
    static constexpr double kLogisticsDivisor = 20000.0;
    static constexpr double kStandardBandwidthBps = 3720.0;
    static constexpr double kHighBandwidthBps = 5120.0;

    double base_bandwidth_bps() const {
        if (!robot_id_.ready())
            return kStandardBandwidthBps;
        const auto armor_id = robot_id_->id();
        if (armor_id == rmcs_msgs::ArmorID::Sentry || armor_id == rmcs_msgs::ArmorID::Radar)
            return kHighBandwidthBps;
        return kStandardBandwidthBps;
    }

    double compute_logistics_scale() const {
        if (!game_stage_.ready() || *game_stage_ != rmcs_msgs::GameStage::STARTED)
            return 1.0;
        if (!ally_base_hp_.ready() || *ally_base_hp_ == 0)
            return 1.0;
        const double lost_hp =
            std::clamp(kBaseMaxHp - static_cast<double>(*ally_base_hp_), 0.0, kBaseMaxHp);
        return std::clamp(1.0 - lost_hp / kLogisticsDivisor, 0.5, 1.0);
    }

    InputInterface<std::chrono::steady_clock::time_point> timestamp_;
    InputInterface<rmcs_msgs::SerialInterface> serial_;
    InputInterface<rmcs_msgs::RobotId> robot_id_;
    InputInterface<rmcs_msgs::GameStage> game_stage_;
    InputInterface<uint16_t> ally_base_hp_;
    Frame frame_;

    double max_interaction_hz_ = 25.0;

    Field empty_field_;
    std::chrono::steady_clock::time_point next_sent_;

    InputInterface<Field> interaction_field_;
    std::chrono::steady_clock::time_point interaction_next_sent_;

    InputInterface<Field> map_marker_field_;
    std::chrono::steady_clock::time_point map_marker_next_sent_;

    InputInterface<Field> text_display_field_;
    std::chrono::steady_clock::time_point text_display_next_sent_;

    OutputInterface<double> bandwidth_scale_;
};

} // namespace rmcs_core::referee

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::referee::Command, rmcs_executor::Component)