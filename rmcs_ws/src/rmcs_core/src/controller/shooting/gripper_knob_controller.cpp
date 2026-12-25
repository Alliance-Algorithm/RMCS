#include <cmath>
#include <cstdint>
#include <optional>

#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/gripper_mode.hpp>
#include <rmcs_msgs/switch.hpp>
#include <rmcs_utility/rclcpp/node_mixin.hpp>

namespace rmcs_core::controller::shooting {

class GripperKnobController
    : public rmcs_executor::Component
    , public rclcpp::Node
    , public rmcs_utility::NodeMixin {
public:
    GripperKnobController()
        : Node{get_component_name(), node::options()} {
        register_input("/remote/switch/left", switch_left_);
        register_input("/remote/switch/right", switch_right_);
        register_input("/shooting/gripper/angle", angle_);
        register_input("/shooting/gripper_mode", gripper_mode_);

        register_output("/shooting/gripper/control_torque", control_torque_, 0.0);
    }

    void update() override {
        using namespace rmcs_msgs;

        const auto switch_right = *switch_right_;
        const auto switch_left = *switch_left_;

        do {
            if (!initial_check_done_) {
                reset_all_controls();
                if (switch_left == Switch::DOWN && switch_right == Switch::DOWN) {
                    initial_check_done_ = true;
                }
                break;
            }

            if (switch_left == Switch::UNKNOWN || switch_right == Switch::UNKNOWN) {
                initial_check_done_ = false;
                reset_all_controls();
                break;
            }

            if (switch_left == Switch::DOWN && switch_right == Switch::DOWN) {
                reset_all_controls();
                break;
            }

            const auto mode = *gripper_mode_;
            if (!last_gripper_mode_.has_value()) {
                last_gripper_mode_ = mode;
            } else if (mode != *last_gripper_mode_) {
                const bool closing = (mode == GripperMode::Close);
                node::info("gripper {}", closing ? "closing" : "opening");
                start(closing ? close_torque_ : open_torque_);
                last_gripper_mode_ = mode;
            }

            if (torque_ != 0.0 && stalled()) {
                node::info("gripper stalled, torque released");
                torque_ = 0.0;
            }

            *control_torque_ = torque_;
        } while (false);
    }

private:
    void reset_all_controls() {
        last_gripper_mode_.reset();
        torque_ = 0.0;
        stall_count_ = 0;
        *control_torque_ = 0.0;
    }

    void start(double torque) {
        torque_ = torque;
        progress_angle_ = *angle_;
        stall_count_ = 0;
    }

    // 3508 速度通道低速时噪声很大，改看角度：
    // 连续 stall_ticks 个周期累计转不过 stall_angle 即为堵转
    bool stalled() {
        if (std::abs(*angle_ - progress_angle_) >= stall_angle_) {
            progress_angle_ = *angle_;
            stall_count_ = 0;
            return false;
        }
        return ++stall_count_ >= stall_ticks_;
    }

    const double close_torque_{node::param_or("close_torque", 0.15)};
    const double open_torque_{node::param_or("open_torque", -0.15)};
    const double stall_angle_{node::param_or("stall_angle", 0.3)};
    const int64_t stall_ticks_{node::param_or("stall_ticks", int64_t{250})};

    bool initial_check_done_ = false;
    std::optional<rmcs_msgs::GripperMode> last_gripper_mode_;
    double torque_ = 0.0;
    double progress_angle_ = 0.0;
    int64_t stall_count_ = 0;

    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<rmcs_msgs::Switch> switch_right_;
    InputInterface<double> angle_;
    InputInterface<rmcs_msgs::GripperMode> gripper_mode_;

    OutputInterface<double> control_torque_;
};

} // namespace rmcs_core::controller::shooting

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::shooting::GripperKnobController, rmcs_executor::Component)
