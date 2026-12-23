#include <string>

#include <eigen3/Eigen/Core>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/arm_mode.hpp>
#include <rmcs_msgs/chassis_mode.hpp>
#include <rmcs_msgs/gimbal_mode.hpp>
#include <rmcs_msgs/gripper_mode.hpp>
#include <rmcs_msgs/keyboard.hpp>
#include <rmcs_msgs/switch.hpp>
#include <rmcs_msgs/tank_mode.hpp>
#include <rmcs_utility/rclcpp/node_mixin.hpp>

namespace rmcs_core::controller::mode {

class TankModeController final
    : public rmcs_executor::Component
    , public rclcpp::Node
    , public rmcs_utility::NodeMixin {
public:
    TankModeController()
        : Node{get_component_name(), node::options()} {
        register_input("/remote/switch/left", switch_left_);
        register_input("/remote/switch/right", switch_right_);
        register_input("/remote/joystick/left", joystick_left_, false);
        register_input("/remote/joystick/right", joystick_right_, false);
        register_input("/remote/rotary_knob_switch", rotary_knob_switch_, false);
        register_input("/remote/keyboard", keyboard_, false);

        register_output(
            "/tank/priority_mode", priority_mode_, rmcs_msgs::PriorityMode::SHOOTING_PRIORITY);
        register_output("/chassis/control_mode", chassis_mode_, rmcs_msgs::ChassisMode::Yaw_Free);
        register_output("/gimbal/mode", gimbal_mode_, rmcs_msgs::GimbalMode::IMU);
        register_output("/arm/mode", arm_mode_, rmcs_msgs::ArmMode::None);
        register_output("/arm/gripper_mode", arm_gripper_mode_, rmcs_msgs::GripperMode::None);
        register_output("/shooting/gripper_mode", gripper_mode_, rmcs_msgs::GripperMode::None);
    }

    void before_updating() override {
        if (!joystick_left_.ready())
            joystick_left_.make_and_bind_directly(Eigen::Vector2d::Zero());
        if (!joystick_right_.ready())
            joystick_right_.make_and_bind_directly(Eigen::Vector2d::Zero());
        if (!keyboard_.ready())
            keyboard_.make_and_bind_directly(rmcs_msgs::Keyboard::zero());
        if (!rotary_knob_switch_.ready())
            rotary_knob_switch_.bind_directly(rmcs_msgs::Switch::UNKNOWN);
    }

    void update() override {
        using namespace rmcs_msgs;

        const auto switch_left = *switch_left_;
        const auto switch_right = *switch_right_;
        const auto rotary_knob_switch = *rotary_knob_switch_;
        const auto keyboard = *keyboard_;

        *priority_mode_ = priority_mode_state_;

        do {
            if (!initial_check_done_) {
                reset_modes();
                if (switch_left == Switch::DOWN && switch_right == Switch::DOWN) {
                    initial_check_done_ = true;
                }
                break;
            }

            if (switch_left == Switch::UNKNOWN || switch_right == Switch::UNKNOWN) {
                initial_check_done_ = false;
                reset_modes();
                break;
            }

            if (switch_left == Switch::DOWN && switch_right == Switch::DOWN) {
                reset_modes();
                break;
            }

            update_priority_mode(rotary_knob_switch);
            update_common_modes(switch_left, switch_right, keyboard);
            if (priority_mode_state_ == PriorityMode::SHOOTING_PRIORITY) {
                update_shooting_priority();
            } else {
                update_arm_priority(switch_left, switch_right, rotary_knob_switch, keyboard);
            }
        } while (false);

        last_switch_left_ = switch_left;
        last_switch_right_ = switch_right;
        last_rotary_knob_switch_ = rotary_knob_switch;
        last_keyboard_ = keyboard;
    }

private:
    void reset_modes() {
        using namespace rmcs_msgs;

        priority_mode_state_ = PriorityMode::SHOOTING_PRIORITY;
        chassis_mode_state_ = ChassisMode::Yaw_Free;
        gimbal_mode_state_ = GimbalMode::IMU;
        arm_mode_state_ = ArmMode::None;
        arm_gripper_mode_state_ = GripperMode::None;
        shooting_gripper_mode_state_ = GripperMode::None;

        *priority_mode_ = priority_mode_state_;
        *chassis_mode_ = chassis_mode_state_;
        *gimbal_mode_ = gimbal_mode_state_;
        *arm_mode_ = arm_mode_state_;
        *arm_gripper_mode_ = arm_gripper_mode_state_;
        *gripper_mode_ = shooting_gripper_mode_state_;
    }

    void update_priority_mode(rmcs_msgs::Switch rotary_knob_switch) {
        using namespace rmcs_msgs;

        if (last_rotary_knob_switch_ == Switch::MIDDLE) {
            if (rotary_knob_switch == Switch::UP) {
                priority_mode_state_ = PriorityMode::SHOOTING_PRIORITY;
            } else if (rotary_knob_switch == Switch::DOWN) {
                priority_mode_state_ = PriorityMode::ARM_PRIORITY;
            }
        }
        *priority_mode_ = priority_mode_state_;
    }

    void update_shooting_gripper_mode(
        rmcs_msgs::Switch switch_left, rmcs_msgs::Switch switch_right) {
        using namespace rmcs_msgs;

        if (switch_right == Switch::MIDDLE && last_switch_left_ == Switch::MIDDLE
            && switch_left == Switch::DOWN) {
            shooting_gripper_mode_state_ = shooting_gripper_mode_state_ == GripperMode::None
                                             ? GripperMode::Close
                                             : GripperMode::None;
        }
        *gripper_mode_ = shooting_gripper_mode_state_;
    }

    void update_common_modes(
        rmcs_msgs::Switch switch_left, rmcs_msgs::Switch switch_right,
        const rmcs_msgs::Keyboard& keyboard) {
        using namespace rmcs_msgs;

        if (switch_left == Switch::MIDDLE && last_switch_right_ == Switch::MIDDLE
            && switch_right == Switch::DOWN) {
            chassis_mode_state_ =
                chassis_mode_state_ != ChassisMode::SPIN ? ChassisMode::SPIN : ChassisMode::Flow;
        }

        if (switch_left == Switch::MIDDLE) {
            if (last_switch_right_ != Switch::UP && switch_right == Switch::UP) {
                gimbal_mode_state_ =
                    gimbal_mode_state_ == GimbalMode::IMU ? GimbalMode::ENCODER : GimbalMode::IMU;
            }
        } else if (!last_keyboard_.e && keyboard.e) {
            gimbal_mode_state_ =
                gimbal_mode_state_ == GimbalMode::IMU ? GimbalMode::ENCODER : GimbalMode::IMU;
        } else if (!last_keyboard_.c && keyboard.c && gimbal_mode_state_ == GimbalMode::ENCODER) {
            gimbal_mode_state_ = GimbalMode::IMU;
        }

        *chassis_mode_ = chassis_mode_state_;
        *gimbal_mode_ = gimbal_mode_state_;
    }

    void update_shooting_priority() {
        using namespace rmcs_msgs;

        arm_mode_state_ = ArmMode::None;
        arm_gripper_mode_state_ = GripperMode::None;

        *arm_mode_ = arm_mode_state_;
        *arm_gripper_mode_ = arm_gripper_mode_state_;
        *gripper_mode_ = shooting_gripper_mode_state_;
    }

    void update_arm_priority(
        rmcs_msgs::Switch switch_left, rmcs_msgs::Switch switch_right,
        rmcs_msgs::Switch rotary_knob_switch, const rmcs_msgs::Keyboard& keyboard) {
        using namespace rmcs_msgs;

        if (switch_left == Switch::UP && switch_right == Switch::UP) {
            if (last_switch_left_ != Switch::UP || last_switch_right_ != Switch::UP) {
                arm_mode_state_ = ArmMode::DT7_Control_Position;
            }
        } else if (switch_left == Switch::UP && switch_right == Switch::MIDDLE) {
            if (last_switch_left_ != Switch::UP || last_switch_right_ != Switch::MIDDLE) {
                arm_mode_state_ = ArmMode::DT7_Control_Orientation;
            }
        } else if (switch_left == Switch::UP && switch_right == Switch::DOWN) {
            if (last_switch_left_ != Switch::UP || last_switch_right_ != Switch::DOWN) {
                arm_mode_state_ = ArmMode::Auto_Mining;
            }
        } else if (switch_left == Switch::DOWN && switch_right == Switch::MIDDLE) {
            arm_mode_state_ = ArmMode::None;
            if (joystick_right_->y() > 0.8) {
                arm_gripper_mode_state_ = GripperMode::Open;
            } else if (joystick_right_->y() < -0.8) {
                arm_gripper_mode_state_ = GripperMode::Close;
            }
        } else if (switch_left == Switch::DOWN && switch_right == Switch::UP) {
            if (rotary_knob_switch != last_rotary_knob_switch_
                && (rotary_knob_switch == Switch::UP || rotary_knob_switch == Switch::DOWN)) {
                arm_mode_state_ = ArmMode::Auto_Up_Two_Stairs;
            }
            if (keyboard.g && !last_keyboard_.g) {
                if (!keyboard.shift && !keyboard.ctrl) {
                    arm_mode_state_ = ArmMode::Auto_Walk;
                } else if (keyboard.shift && !keyboard.ctrl) {
                    arm_mode_state_ = ArmMode::Auto_Down_Stairs;
                }
            }
            if (keyboard.b && !last_keyboard_.b) {
                if (!keyboard.shift && !keyboard.ctrl) {
                    arm_mode_state_ = ArmMode::Auto_Up_Two_Stairs;
                } else if (keyboard.shift && !keyboard.ctrl) {
                    arm_mode_state_ = ArmMode::Auto_Up_One_Stairs;
                } else if (!keyboard.shift && keyboard.ctrl) {
                    arm_mode_state_ = ArmMode::Auto_Up_Compensation;
                }
            }
            if (keyboard.w && !last_keyboard_.w) {
                arm_mode_state_ = ArmMode::Auto_Spin;
            }
            if (keyboard.e && !last_keyboard_.e) {
                if (!keyboard.shift && keyboard.ctrl) {
                    arm_mode_state_ = ArmMode::Calibration;
                } else if (keyboard.shift && !keyboard.ctrl) {
                    arm_mode_state_ = ArmMode::Yaw_Close;
                }
            }
            if (keyboard.a && !last_keyboard_.a) {
                if (!keyboard.shift && keyboard.ctrl) {
                    arm_mode_state_ = ArmMode::Auto_Extract_LF;
                } else if (!keyboard.ctrl && keyboard.shift) {
                    arm_mode_state_ = ArmMode::Auto_Storage_LF;
                }
            }
            if (keyboard.s && !last_keyboard_.s) {
                if (!keyboard.shift && keyboard.ctrl) {
                    arm_mode_state_ = ArmMode::Auto_Extract_LB;
                } else if (!keyboard.ctrl && keyboard.shift) {
                    arm_mode_state_ = ArmMode::Auto_Storage_LB;
                }
            }
            if (keyboard.d && !last_keyboard_.d) {
                if (!keyboard.shift && keyboard.ctrl) {
                    arm_mode_state_ = ArmMode::Auto_Extract_RB;
                } else if (!keyboard.ctrl && keyboard.shift) {
                    arm_mode_state_ = ArmMode::Auto_Storage_RB;
                }
            }
            if (keyboard.f && !last_keyboard_.f) {
                if (!keyboard.shift && keyboard.ctrl) {
                    arm_mode_state_ = ArmMode::Auto_Extract_RF;
                } else if (!keyboard.ctrl && keyboard.shift) {
                    arm_mode_state_ = ArmMode::Auto_Storage_RF;
                }
            }
            if (keyboard.c && !last_keyboard_.c) {
                if (!keyboard.shift && !keyboard.ctrl) {
                    if (chassis_type_ == "lunar_rover") {
                        arm_mode_state_ = ArmMode::Auto_Five_Mine;
                    } else if (chassis_type_ == "climber") {
                        arm_mode_state_ = ArmMode::Auto_Three_Mine_First;
                    }
                } else if (!keyboard.ctrl && keyboard.shift && chassis_type_ == "climber") {
                    arm_mode_state_ = ArmMode::Auto_Three_Mine_Second;
                }
            }
            if (keyboard.z && !last_keyboard_.z) {
                if (!keyboard.shift && !keyboard.ctrl) {
                    arm_gripper_mode_state_ = GripperMode::Open;
                } else if (keyboard.shift && keyboard.ctrl) {
                    arm_gripper_mode_state_ = GripperMode::Calibrate;
                }
            }
            if (keyboard.x && !last_keyboard_.x) {
                arm_gripper_mode_state_ = GripperMode::Close;
            }
            if (keyboard.r && !last_keyboard_.r) {
                arm_mode_state_ = ArmMode::Custome;
            }
        } else {
            arm_mode_state_ = ArmMode::None;
        }

        update_shooting_gripper_mode(switch_left, switch_right);

        *arm_mode_ = arm_mode_state_;
        *arm_gripper_mode_ = arm_gripper_mode_state_;
    }

    const std::string chassis_type_{node::param_or<std::string>("chassis_type", "")};

    rmcs_msgs::PriorityMode priority_mode_state_ = rmcs_msgs::PriorityMode::SHOOTING_PRIORITY;
    rmcs_msgs::ChassisMode chassis_mode_state_ = rmcs_msgs::ChassisMode::Yaw_Free;
    rmcs_msgs::GimbalMode gimbal_mode_state_ = rmcs_msgs::GimbalMode::IMU;
    rmcs_msgs::ArmMode arm_mode_state_ = rmcs_msgs::ArmMode::None;
    rmcs_msgs::GripperMode arm_gripper_mode_state_ = rmcs_msgs::GripperMode::None;
    rmcs_msgs::GripperMode shooting_gripper_mode_state_ = rmcs_msgs::GripperMode::None;
    bool initial_check_done_ = false;

    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<rmcs_msgs::Switch> switch_right_;
    InputInterface<Eigen::Vector2d> joystick_left_;
    InputInterface<Eigen::Vector2d> joystick_right_;
    InputInterface<rmcs_msgs::Switch> rotary_knob_switch_;
    InputInterface<rmcs_msgs::Keyboard> keyboard_;

    rmcs_msgs::Switch last_switch_left_ = rmcs_msgs::Switch::UNKNOWN;
    rmcs_msgs::Switch last_switch_right_ = rmcs_msgs::Switch::UNKNOWN;
    rmcs_msgs::Switch last_rotary_knob_switch_ = rmcs_msgs::Switch::UNKNOWN;
    rmcs_msgs::Keyboard last_keyboard_ = rmcs_msgs::Keyboard::zero();

    OutputInterface<rmcs_msgs::PriorityMode> priority_mode_;
    OutputInterface<rmcs_msgs::ChassisMode> chassis_mode_;
    OutputInterface<rmcs_msgs::GimbalMode> gimbal_mode_;
    OutputInterface<rmcs_msgs::ArmMode> arm_mode_;
    OutputInterface<rmcs_msgs::GripperMode> arm_gripper_mode_;
    OutputInterface<rmcs_msgs::GripperMode> gripper_mode_;
};

} // namespace rmcs_core::controller::mode

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rmcs_core::controller::mode::TankModeController, rmcs_executor::Component)
