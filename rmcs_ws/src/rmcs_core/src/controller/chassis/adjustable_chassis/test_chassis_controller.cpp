#include <array>
#include <cmath>
#include <eigen3/Eigen/Dense>
#include <rclcpp/node.hpp>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/chassis_mode.hpp>
#include <rmcs_msgs/keyboard.hpp>
#include <rmcs_msgs/switch.hpp>
#include "test_lift_controller.hpp"

namespace rmcs_core::controller::chassis {

class TestChassisController
    : public rmcs_executor::Component
    , public rclcpp::Node {
    using Climber = adjustable::ClimberController;

public:
    TestChassisController()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true))
        , climber_(get_climber_config()) {
        register_input("/remote/joystick/right", joystick_right_);
        register_input("/remote/joystick/left", joystick_left_);
        register_input("/remote/switch/right", switch_right_);
        register_input("/remote/switch/left", switch_left_);
        register_input("/remote/keyboard", keyboard_);
        

        // 升降电机的接口
        const std::array<std::string, 4> lift_prefixes{
            "/chassis/lift/master_left_front",
            "/chassis/lift/master_left_back",
            "/chassis/lift/master_right_back",
            "/chassis/lift/master_right_front",
        };

        for (std::size_t i = 0; i < lifts_.size(); ++i) {
            const auto& prefix = lift_prefixes[i];
            auto& lift = lifts_[i];

            register_input(prefix + "/zero_applied", lift.zero_applied);

            register_input(prefix + "/angle", lift.angle);
            register_input(prefix + "/velocity", lift.velocity);
            register_input(prefix + "/torque", lift.torque);
            register_input(prefix + "/feedback_valid", lift.feedback_valid);

            register_output(prefix + "/target_angle", lift.target_angle, NAN);
            register_output(prefix + "/zero_request", lift.zero_request, false);
        }

        
        register_output("/chassis/control_power_limit", chassis_control_power_limit_, 120.0);
        register_output("/chassis/control_velocity", chassis_control_velocity_);

        register_output("/move_speed_limit", speed_limit_, 3.0);
    }
    void update() override {
        using namespace rmcs_msgs;
        static bool initial_check_done_ = false;

        auto switch_right = *switch_right_;
        auto switch_left  = *switch_left_;

        if (!initial_check_done_) {
            reset_motor();
            if (switch_left == Switch::DOWN && switch_right == Switch::DOWN) {
                initial_check_done_ = true;
            }
            return;
        }

        if (switch_left == Switch::UNKNOWN || switch_right == Switch::UNKNOWN) {
            // 失联后必须重新双下才能恢复控制。
            initial_check_done_ = false;
            reset_motor();
            return;
        }

        if (switch_left == Switch::DOWN && switch_right == Switch::DOWN) {
            reset_motor();
            return;
        }

        if (climber_.enabled() && !climber_.homed()) {
            chassis_control_velocity_->vector << NAN, NAN, NAN;
            *chassis_control_power_limit_ = 0.0;
            climber_.set_state(Climber::State::HOMING);
            update_climber();
            return;
        }

        mode_selection();
        update_climber();

        if (chassis_mode_ != rmcs_msgs::ChassisMode::None) {
            auto move               = *joystick_left_;
            double angular_velocity = angular_velocity_limit_ * 0.3 * joystick_right_->y();

            chassis_control_velocity_->vector << (move * *speed_limit_), angular_velocity;
        } else {
            chassis_control_velocity_->vector << NAN, NAN, NAN;
        }
        *chassis_control_power_limit_ = power_limit_;
    }

private:
    enum class SpeedGear : uint8_t { High, Medium, Low };

    Climber::Config get_climber_config() const {
        Climber::Config config;
        if (!get_parameter("lift.enabled").as_bool())
            return config;

        const auto directions = get_parameter("lift.down_directions").as_double_array();
        for (std::size_t i = 0; i < config.down_directions.size(); ++i)
            config.down_directions[i] = directions.at(i);

        config.max_extension_angle = get_parameter("lift.master_extend_travel").as_double();
        config.stall_speed = get_parameter("lift.stall_speed").as_double();
        config.stall_torque = get_parameter("lift.stall_torque").as_double();
        config.stall_time = get_parameter("lift.stall_time").as_double();
        config.position_tolerance = get_parameter("lift.position_tolerance").as_double();
        return config;
    }

    void update_climber() {
        Climber::Input input;
        for (std::size_t i = 0; i < lifts_.size(); ++i) {
            const auto& lift = lifts_[i];
            input.angle[i] = *lift.angle;
            input.velocity[i] = *lift.velocity;
            input.torque[i] = *lift.torque;
            input.feedback_valid[i] = *lift.feedback_valid;
            input.zero_applied[i] = *lift.zero_applied;
        }

        const auto output = climber_.update(input);
        for (std::size_t i = 0; i < lifts_.size(); ++i) {
            *lifts_[i].target_angle = output.target_angle[i];
            *lifts_[i].zero_request = output.zero_request[i];
        }
    }

    void mode_selection() {
        auto switch_right   = *switch_right_;
        auto switch_left    = *switch_left_;
        auto joystick_right = *joystick_right_;
        auto keyboard       = *keyboard_;
        using namespace rmcs_msgs;
        if (switch_left == Switch::MIDDLE && (switch_right == Switch::MIDDLE)) {

            chassis_mode_ = ChassisMode::Flow;
            set_speed_gear(SpeedGear::High);

            climber_.set_state(Climber::State::NORMAL_DRIVE);

        } else if (switch_left == Switch::MIDDLE && switch_right == Switch::UP) {

            chassis_mode_ = ChassisMode::Flow;
            set_speed_gear(SpeedGear::High);

            climber_.start_climb();

        } else if (switch_left == Switch::UP && switch_right == Switch::UP) {

            chassis_mode_ = ChassisMode::Flow;
            set_speed_gear(SpeedGear::High);

            climber_.set_state(Climber::State::RAISE_FRONT_WHEELS);

        } else if (switch_left == Switch::UP && switch_right == Switch::MIDDLE) {

            chassis_mode_ = ChassisMode::Flow;
            set_speed_gear(SpeedGear::High);

            climber_.set_state(Climber::State::RETRACT_ALL);

        } else if (switch_left == Switch::MIDDLE && switch_right == Switch::DOWN) {

            if (joystick_right.x() > 0.8) {
                chassis_mode_ = rmcs_msgs::ChassisMode::None;
            } else if (joystick_right.x() < -0.8) {
                chassis_mode_ = ChassisMode::Flow;
                set_speed_gear(SpeedGear::High);
            }

        } else if (switch_left == Switch::DOWN && switch_right == Switch::UP) {

            chassis_mode_ = ChassisMode::Flow;
            if (keyboard.c) {
                if (!keyboard.shift && !keyboard.ctrl) {
                    set_speed_gear(SpeedGear::High);
                }
                if (keyboard.shift && !keyboard.ctrl) {
                    set_speed_gear(SpeedGear::Medium);
                }
                if (!keyboard.shift && keyboard.ctrl) {
                    set_speed_gear(SpeedGear::Low);
                }
            }

        } else {
            chassis_mode_ = rmcs_msgs::ChassisMode::None;
        }
    }

    void set_speed_gear(SpeedGear gear) {
        switch (gear) {
        case SpeedGear::Medium: *speed_limit_ = 2.0; break;
        case SpeedGear::Low: *speed_limit_ = 0.8; break;
        case SpeedGear::High:
        default: *speed_limit_ = 3.0; break;
        }
    }

    void reset_motor() {
        *chassis_control_velocity_    = {NAN, NAN, NAN};
        *chassis_control_power_limit_ = 0.0;

        for (auto& lift : lifts_) {
            *lift.target_angle = NAN;
            *lift.zero_request = false;
        }
    }

    Climber climber_;
    
    InputInterface<Eigen::Vector2d> joystick_right_;
    InputInterface<Eigen::Vector2d> joystick_left_;
    InputInterface<rmcs_msgs::Switch> switch_right_;
    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<rmcs_msgs::Keyboard> keyboard_;

    // 电机参数注册
    struct LiftMotor {
        InputInterface<double> angle;
        InputInterface<double> velocity;
        InputInterface<double> torque;
        InputInterface<bool> feedback_valid;
        InputInterface<bool> zero_applied;

        OutputInterface<double> target_angle;
        OutputInterface<bool> zero_request;
    };
    std::array<LiftMotor, 4> lifts_;

    rmcs_msgs::ChassisMode chassis_mode_ = rmcs_msgs::ChassisMode::None;

    OutputInterface<rmcs_description::BaseLink::DirectionVector> chassis_control_velocity_;
    
    OutputInterface<double> chassis_control_power_limit_;
    OutputInterface<double> speed_limit_;

    static constexpr double power_limit_ = 120.0;
    double angular_velocity_limit_ = 10.0;
};
} // namespace rmcs_core::controller::chassis
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::chassis::TestChassisController,
    rmcs_executor::Component)
