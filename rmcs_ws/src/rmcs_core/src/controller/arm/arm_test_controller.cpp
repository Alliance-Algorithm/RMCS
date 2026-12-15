#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>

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
    }

    void update() override {
        // Enable only when both switches are up; any other combination cuts the control.
        const auto left = *switch_left_;
        const auto right = *switch_right_;
        *enabled_ = left == rmcs_msgs::Switch::UP && right == rmcs_msgs::Switch::UP;
        *gripper_control_torque_ = NAN;

        for (int64_t i = 0; i < num_axis_; ++i)
            *target_[i] = *theta_[i];
    }

private:
    const int64_t num_axis_;
    OutputInterface<bool> enabled_;
    OutputInterface<double> gripper_control_torque_;
    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<rmcs_msgs::Switch> switch_right_;
    std::vector<InputInterface<double>> theta_;
    std::vector<OutputInterface<double>> target_;
};

} // namespace rmcs_core::controller::arm

PLUGINLIB_EXPORT_CLASS(rmcs_core::controller::arm::ArmTestController, rmcs_executor::Component)
