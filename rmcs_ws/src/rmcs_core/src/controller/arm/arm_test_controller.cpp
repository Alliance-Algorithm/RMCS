#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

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
        , target_(num_axis_) {
        if (num_axis_ <= 0)
            throw std::invalid_argument("Parameter 'num_axis' must be positive");

        register_output("/arm/enable_flag", enabled_, false);
        register_output("/arm/gripper/motor/control_torque", gripper_control_torque_, NAN);
        register_input("/remote/switch/left", switch_left_);
        register_input("/remote/switch/right", switch_right_);

        for (int64_t i = 0; i < num_axis_; ++i) {
            const auto prefix = "/arm/joint_" + std::to_string(i + 1);
            register_input(prefix + "/theta", theta_[i]);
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
        // Enable only when both switches are up; any other combination cuts the control.
        const auto left = *switch_left_;
        const auto right = *switch_right_;
        *enabled_ = left == rmcs_msgs::Switch::UP && right == rmcs_msgs::Switch::UP;
        *gripper_control_torque_ = NAN;

        if (!*enabled_) {
            for (int64_t i = 0; i < num_axis_; ++i)
                *target_[i] = *theta_[i];
            pending_joint_.store(-1, std::memory_order_relaxed);
            return;
        }

        const int64_t idx = pending_joint_.exchange(-1, std::memory_order_acquire);
        if (idx >= 0 && idx < num_axis_ && std::isfinite(*target_[idx])) {
            const double delta = pending_delta_.load(std::memory_order_relaxed);
            *target_[idx] += delta;
            RCLCPP_INFO(
                get_logger(), "Step joint_%lld by %+.3f rad -> target=%+.3f rad",
                static_cast<long long>(idx + 1), delta, *target_[idx]);
        }
    }

private:
    const int64_t num_axis_;
    std::atomic<int64_t> pending_joint_{-1};
    std::atomic<double> pending_delta_{0.0};
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr step_sub_;
    OutputInterface<bool> enabled_;
    OutputInterface<double> gripper_control_torque_;
    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<rmcs_msgs::Switch> switch_right_;
    std::vector<InputInterface<double>> theta_;
    std::vector<OutputInterface<double>> target_;
};

} // namespace rmcs_core::controller::arm

PLUGINLIB_EXPORT_CLASS(rmcs_core::controller::arm::ArmTestController, rmcs_executor::Component)
