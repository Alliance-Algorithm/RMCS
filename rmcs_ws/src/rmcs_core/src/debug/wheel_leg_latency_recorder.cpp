#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include <eigen3/Eigen/Core>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_utility/rclcpp/node_mixin.hpp>

#include "hardware/util/latency_trace.hpp"

namespace rmcs_core::debug {

/**
 * @brief Non-blocking 1 kHz latency trace recorder running at the end of every executor tick.
 *
 * Depends on WheelLeg, WheelLeg_command, RlBridge, and the active controller so rmcs_executor's
 * topological sort places it last in each 1 ms iteration. Pushes rows into the shared
 * LatencyTraceSink background writer without doing any disk I/O on the real-time thread.
 */
class WheelLegLatencyRecorder
    : public rmcs_executor::Component
    , public rclcpp::Node
    , public rmcs_utility::NodeMixin {
public:
    WheelLegLatencyRecorder()
        : Node{get_component_name(), node::options()} {
        register_input("/predefined/update_count", update_count_);
        register_input("/predefined/timestamp", timestamp_);
        register_input("/wheel_leg/diag/trace_sink", trace_sink_);
        register_input("/wheel_leg/diag/update_steady_ns", wheel_leg_update_ns_);
        register_input("/wheel_leg/diag/cmd_start_steady_ns", cmd_start_ns_);
        register_input("/wheel_leg/diag/cmd_end_steady_ns", cmd_end_ns_);
        register_input("/wheel_leg/diag/pd_applied_steady_ns", pd_applied_ns_, false);
        register_input("/wheel_leg/diag/pd_seq", pd_seq_, false);
        register_input("/wheel_leg/rl/observation_sequence", rl_obs_seq_, false);
        register_input("/wheel_leg/rl/action_seq", rl_action_seq_, false);
        register_input("/wheel_leg/rl/diag/obs_scheduled_ns", rl_obs_scheduled_ns_, false);
        register_input("/wheel_leg/rl/diag/submitted_steady_ns", rl_submitted_ns_, false);
        register_input("/wheel_leg/rl/diag/infer_start_steady_ns", rl_infer_start_ns_, false);
        register_input("/wheel_leg/rl/diag/infer_end_steady_ns", rl_infer_end_ns_, false);
        register_input("/wheel_leg/rl/diag/published_steady_ns", rl_published_ns_, false);
        register_input("/wheel_leg/imu/last_steady_ns", imu_last_rx_ns_);
        register_input("/chassis/control_enable", control_enable_, false);
        register_input("/wheel_leg/latency_id/phase", excite_phase_, false);
        register_input("/wheel_leg/latency_id/axis", excite_axis_, false);
        register_input("/wheel_leg/latency_id/excite_torque", excite_cmd_nm_, false);
        register_input("/wheel_leg/imu/angular_velocity", gyro_);
        register_input("/wheel_leg/state/gravity", gravity_, false);

        const std::array<std::string, 6> joints{
            "left_hip_joint",  "left_knee_joint", "right_hip_joint",
            "right_knee_joint", "left_wheel",     "right_wheel"};
        for (std::size_t i = 0; i < joints.size(); ++i) {
            const std::string p = "/wheel_leg/" + joints[i];
            register_input(p + "/control_torque", cmd_torque_[i], false);
            register_input(p + "/angle", angle_[i]);
            register_input(p + "/velocity", velocity_[i]);
            register_input(p + "/torque", torque_[i]);
            register_input(p + "/feedback_steady_ns", motor_rx_ns_[i]);
        }
    }

    ~WheelLegLatencyRecorder() override {
        if (trace_sink_.ready() && *trace_sink_)
            node::info("LatencyTraceSink finished: {}", (*trace_sink_)->drop_summary());
    }

    void update() override {
        if (!trace_sink_.ready() || !*trace_sink_)
            return;

        hardware::util::ExecutorTickTraceRow row{};
        row.tick = *update_count_;
        row.scheduled_ns = static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(timestamp_->time_since_epoch())
                .count());
        row.wheel_leg_update_ns = *wheel_leg_update_ns_;
        row.cmd_start_ns = *cmd_start_ns_;
        row.cmd_end_ns = *cmd_end_ns_;
        row.pd_applied_ns = pd_applied_ns_.ready() ? *pd_applied_ns_ : 0;
        row.pd_seq = pd_seq_.ready() ? *pd_seq_ : 0;
        row.rl_obs_seq = rl_obs_seq_.ready() ? *rl_obs_seq_ : 0;
        row.rl_action_seq = rl_action_seq_.ready() ? *rl_action_seq_ : 0;
        row.rl_obs_scheduled_ns = rl_obs_scheduled_ns_.ready() ? *rl_obs_scheduled_ns_ : 0;
        row.rl_submitted_ns = rl_submitted_ns_.ready() ? *rl_submitted_ns_ : 0;
        row.rl_infer_start_ns = rl_infer_start_ns_.ready() ? *rl_infer_start_ns_ : 0;
        row.rl_infer_end_ns = rl_infer_end_ns_.ready() ? *rl_infer_end_ns_ : 0;
        row.rl_published_ns = rl_published_ns_.ready() ? *rl_published_ns_ : 0;
        row.imu_last_rx_ns = *imu_last_rx_ns_;
        row.control_enable = (control_enable_.ready() && *control_enable_) ? 1 : 0;
        row.excite_phase = excite_phase_.ready() ? *excite_phase_ : 0;
        row.excite_axis = excite_axis_.ready() ? *excite_axis_ : -1;
        row.excite_cmd_nm = excite_cmd_nm_.ready() ? *excite_cmd_nm_ : 0.;
        for (std::size_t i = 0; i < 6; ++i) {
            row.cmd_torque[i] = cmd_torque_[i].ready() ? *cmd_torque_[i] : 0.;
            row.angle[i] = *angle_[i];
            row.velocity[i] = *velocity_[i];
            row.torque[i] = *torque_[i];
            row.motor_rx_ns[i] = *motor_rx_ns_[i];
        }
        row.gyro = {gyro_->x(), gyro_->y(), gyro_->z()};
        if (gravity_.ready())
            row.gravity = {gravity_->x(), gravity_->y(), gravity_->z()};

        (*trace_sink_)->push_executor_tick(row);
    }

private:
    InputInterface<std::size_t> update_count_;
    InputInterface<std::chrono::steady_clock::time_point> timestamp_;
    InputInterface<std::shared_ptr<hardware::util::LatencyTraceSink>> trace_sink_;
    InputInterface<std::uint64_t> wheel_leg_update_ns_, cmd_start_ns_, cmd_end_ns_;
    InputInterface<std::uint64_t> pd_applied_ns_, pd_seq_;
    InputInterface<std::size_t> rl_obs_seq_, rl_action_seq_;
    InputInterface<std::uint64_t> rl_obs_scheduled_ns_, rl_submitted_ns_, rl_infer_start_ns_,
        rl_infer_end_ns_, rl_published_ns_;
    InputInterface<std::uint64_t> imu_last_rx_ns_;
    InputInterface<bool> control_enable_;
    InputInterface<int> excite_phase_, excite_axis_;
    InputInterface<double> excite_cmd_nm_;
    InputInterface<Eigen::Vector3d> gyro_, gravity_;

    std::array<InputInterface<double>, 6> cmd_torque_, angle_, velocity_, torque_;
    std::array<InputInterface<std::uint64_t>, 6> motor_rx_ns_;
};

} // namespace rmcs_core::debug

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::debug::WheelLegLatencyRecorder, rmcs_executor::Component)
