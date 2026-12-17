#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace rmcs_core::controller::arm {

class ArmTestController final
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    ArmTestController()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true))
        , num_axis_(get_parameter("num_axis").as_int())
        , theta_(num_axis_)
        , lower_limit_(num_axis_)
        , upper_limit_(num_axis_)
        , target_(num_axis_) {
        if (num_axis_ <= 0)
            throw std::invalid_argument("Parameter 'num_axis' must be positive");

        register_output("/arm/enable_flag", enabled_, false);
        register_output("/arm/gripper/motor/control_torque", gripper_control_torque_, NAN);
        register_input("urdf_loaded", is_loaded_);
        register_input("/remote/switch/left", switch_left_);
        register_input("/remote/switch/right", switch_right_);
        register_input("/remote/joystick/left", joystick_left_);
        register_input("/remote/joystick/right", joystick_right_);

        for (int64_t i = 0; i < num_axis_; ++i) {
            const auto prefix = "/arm/joint_" + std::to_string(i + 1);
            register_input(prefix + "/theta", theta_[i]);
            register_input(prefix + "/lower_limit", lower_limit_[i]);
            register_input(prefix + "/upper_limit", upper_limit_[i]);
            register_output(prefix + "/target_theta", target_[i], 0.0);
        }

        step_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
            "/arm/test_step", rclcpp::QoS{10},
            [this](const std_msgs::msg::Float64MultiArray::ConstSharedPtr& msg) {
                if (msg->data.size() < 2)
                    return;
                const auto joint_id = static_cast<int64_t>(std::llround(msg->data[0]));
                const double delta = msg->data[1];
                if (joint_id < 1 || joint_id > num_axis_ || !std::isfinite(delta))
                    return;
                pending_delta_.store(std::clamp(delta, -0.5, 0.5), std::memory_order_relaxed);
                pending_joint_.store(joint_id - 1, std::memory_order_release);
            });
    }

    void update() override {
        // Enable in UP+UP (base/arm) or UP+MIDDLE (wrist) after seeing a disarmed state, with
        // URDF loaded and all joint feedback finite; any other combination cuts control.
        const auto left = *switch_left_;
        const auto right = *switch_right_;
        const bool mode_pos =
            (left == rmcs_msgs::Switch::UP && right == rmcs_msgs::Switch::UP);
        const bool mode_ori =
            (left == rmcs_msgs::Switch::UP && right == rmcs_msgs::Switch::MIDDLE);
        const bool switches_active = mode_pos || mode_ori;
        if (!switches_active)
            disarmed_seen_ = true;

        bool all_theta_finite = true;
        for (int64_t i = 0; i < num_axis_; ++i) {
            if (!std::isfinite(*theta_[i])) {
                all_theta_finite = false;
                break;
            }
        }

        *enabled_ = switches_active && disarmed_seen_ && *is_loaded_ && all_theta_finite;
        *gripper_control_torque_ = NAN;

        if (!*enabled_) {
            for (int64_t i = 0; i < num_axis_; ++i)
                *target_[i] = *theta_[i];
            pending_joint_.store(-1, std::memory_order_relaxed);
            last_enabled_ = false;
            return;
        }

        if (!last_enabled_) {
            char buf[256];
            int pos = std::snprintf(buf, sizeof(buf), "Enable latched target_theta(rad):");
            for (int64_t i = 0; i < num_axis_ && pos > 0 && pos < static_cast<int>(sizeof(buf));
                 ++i) {
                pos += std::snprintf(
                    buf + pos, sizeof(buf) - static_cast<std::size_t>(pos), " j%lld=%+.3f",
                    static_cast<long long>(i + 1), *target_[i]);
            }
            RCLCPP_INFO(get_logger(), "%s", buf);
        }
        last_enabled_ = true;

        auto apply_delta = [this](int64_t joint_idx, double delta) {
            if (joint_idx < 0 || joint_idx >= num_axis_ || !std::isfinite(*target_[joint_idx]))
                return;
            *target_[joint_idx] += delta;
            if (std::isfinite(*lower_limit_[joint_idx])
                && std::isfinite(*upper_limit_[joint_idx])) {
                *target_[joint_idx] = std::clamp(
                    *target_[joint_idx], *lower_limit_[joint_idx], *upper_limit_[joint_idx]);
            }
        };

        const int64_t idx = pending_joint_.exchange(-1, std::memory_order_acquire);
        if (idx >= 0 && idx < num_axis_ && std::isfinite(*target_[idx])) {
            const double delta = pending_delta_.load(std::memory_order_relaxed);
            apply_delta(idx, delta);
            RCLCPP_INFO(
                get_logger(), "Step joint_%lld by %+.3f rad -> target=%+.3f rad",
                static_cast<long long>(idx + 1), delta, *target_[idx]);
        }

        auto apply_stick = [&apply_delta](int64_t joint_idx, double stick, double step) {
            constexpr double kDeadband = 0.05;
            if (std::abs(stick) > kDeadband)
                apply_delta(joint_idx, step * stick);
        };
        if (mode_pos) {
            constexpr double kPosStep = 0.001;
            apply_stick(0, joystick_left_->y(), kPosStep);
            apply_stick(1, joystick_right_->x(), kPosStep);
            apply_stick(2, joystick_right_->y(), kPosStep);
            apply_stick(3, joystick_left_->x(), kPosStep);
        } else {
            constexpr double kOriStep = 0.002;
            apply_stick(4, joystick_left_->x(), kOriStep);
            apply_stick(5, joystick_left_->y(), kOriStep);
            apply_stick(6, joystick_right_->x(), kOriStep);
        }
    }

private:
    const int64_t num_axis_;
    std::atomic<int64_t> pending_joint_{-1};
    std::atomic<double> pending_delta_{0.0};
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr step_sub_;
    OutputInterface<bool> enabled_;
    OutputInterface<double> gripper_control_torque_;
    InputInterface<bool> is_loaded_;
    bool disarmed_seen_ = false;
    bool last_enabled_ = false;
    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<rmcs_msgs::Switch> switch_right_;
    InputInterface<Eigen::Vector2d> joystick_left_;
    InputInterface<Eigen::Vector2d> joystick_right_;
    std::vector<InputInterface<double>> theta_;
    std::vector<InputInterface<double>> lower_limit_;
    std::vector<InputInterface<double>> upper_limit_;
    std::vector<OutputInterface<double>> target_;
};

} // namespace rmcs_core::controller::arm

PLUGINLIB_EXPORT_CLASS(rmcs_core::controller::arm::ArmTestController, rmcs_executor::Component)
