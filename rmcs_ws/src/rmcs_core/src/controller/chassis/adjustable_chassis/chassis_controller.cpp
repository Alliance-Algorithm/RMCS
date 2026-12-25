#include "controller/pid/pid_calculator.hpp"
#include "test_lift_controller.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <string>

#include <eigen3/Eigen/Geometry>
#include <rclcpp/node.hpp>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/chassis_mode.hpp>
#include <rmcs_msgs/switch.hpp>
#include <rmcs_msgs/tank_mode.hpp>
#include <rmcs_utility/rclcpp/node_mixin.hpp>

namespace rmcs_core::controller::chassis {

class TankChassisController
    : public rmcs_executor::Component
    , public rclcpp::Node
    , public rmcs_utility::NodeMixin {
public:
    TankChassisController()
        : Node{get_component_name(), node::options()}
        , climber_(get_climber_config()) {

        following_velocity_controller_.output_max = +angular_velocity_max_;
        following_velocity_controller_.output_min = -angular_velocity_max_;

        register_input("/remote/joystick/right", joystick_right_);
        register_input("/remote/joystick/left", joystick_left_);
        register_input("/remote/switch/right", switch_right_);
        register_input("/remote/switch/left", switch_left_);
        register_input("/tank/priority_mode", priority_mode_);
        register_input("/chassis/control_mode", chassis_control_mode_);

        register_input("/gimbal/yaw/angle", gimbal_yaw_angle_, false);

        register_input("/chassis/yaw_imu_velocity", chassis_yaw_velocity_imu_, false);

        const std::array<std::string, 4> lift_prefixes{
            "/chassis/lift/left_front",
            "/chassis/lift/left_back",
            "/chassis/lift/right_back",
            "/chassis/lift/right_front",
        };
        for (std::size_t i = 0; i < lifts_.size(); ++i) {
            const auto& prefix = lift_prefixes[i];
            auto& lift = lifts_[i];

            register_input(prefix + "/angle", lift.angle);
            register_input(prefix + "/velocity", lift.velocity);
            register_input(prefix + "/torque", lift.torque);

            register_output(prefix + "/target_angle", lift.target_angle, kNaN);
        }

        register_output("/chassis/control_velocity", chassis_control_velocity_);
        register_output("/chassis/control_power_limit", chassis_control_power_limit_, power_limit_);
        register_output("/move_speed_limit", speed_limit_, translational_velocity_max_);
    }

    void before_updating() override {
        if (!gimbal_yaw_angle_.ready()) {
            gimbal_yaw_angle_.make_and_bind_directly(0.0);
            node::warn("Failed to fetch \"/gimbal/yaw/angle\". Set to 0.0.");
        }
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

            if (climber_.enabled() && !climber_.homed()) {
                *chassis_control_velocity_ = {kNaN, kNaN, kNaN};
                *chassis_control_power_limit_ = 0.0;
                climber_.set_state(Climber::State::HOMING);
                update_climber();
                break;
            }

            mode_selection(switch_left, switch_right);
            apply_climber_state();
            update_climber();
            update_velocity_control();
        } while (false);

        last_switch_left_ = switch_left;
    }

private:
    using Climber = adjustable::ClimberController;

    Climber::Config get_climber_config() const {
        Climber::Config config;
        if (!node::param_or("lift.enabled", false))
            return config;

        const auto directions = get_parameter("lift.down_directions").as_double_array();
        for (std::size_t i = 0; i < config.down_directions.size(); ++i)
            config.down_directions[i] = directions.at(i);

        config.max_extension_angle = has_parameter("lift.master_extend_travel")
                                       ? get_parameter("lift.master_extend_travel").as_double()
                                       : node::param_or("lift.front_retract_travel", 0.0);
        config.stall_speed = get_parameter("lift.stall_speed").as_double();
        config.stall_torque = get_parameter("lift.stall_torque").as_double();
        config.stall_time = get_parameter("lift.stall_time").as_double();
        config.position_tolerance = get_parameter("lift.position_tolerance").as_double();
        return config;
    }

    void apply_climber_state() {
        switch (climber_step_) {
        case 0: climber_.set_state(Climber::State::NORMAL_DRIVE); break;
        case 1: climber_.start_climb(); break;
        case 2: climber_.set_state(Climber::State::RAISE_FRONT_WHEELS); break;
        case 3: climber_.set_state(Climber::State::RETRACT_ALL); break;
        default: climber_.set_state(Climber::State::NORMAL_DRIVE); break;
        }
    }

    void update_climber() {
        Climber::Input input;
        for (std::size_t i = 0; i < lifts_.size(); ++i) {
            const auto& lift = lifts_[i];
            input.angle[i] = *lift.angle;
            input.velocity[i] = *lift.velocity;
            input.torque[i] = *lift.torque;
        }

        const auto output = climber_.update(input);
        for (std::size_t i = 0; i < lifts_.size(); ++i) {
            *lifts_[i].target_angle = output.target_angle[i];
        }
    }

    void mode_selection(rmcs_msgs::Switch switch_left, rmcs_msgs::Switch switch_right) {
        using namespace rmcs_msgs;

        const auto mode = *chassis_control_mode_;
        if (mode == ChassisMode::SPIN && chassis_mode_ != ChassisMode::SPIN) {
            spinning_forward_ = !spinning_forward_;
        }

        if (*priority_mode_ == PriorityMode::SHOOTING_PRIORITY) {
            if (switch_right == Switch::DOWN && last_switch_left_ == Switch::MIDDLE
                && switch_left == Switch::UP) {
                climber_step_ = (climber_step_ + 1) % kClimberStepCount;
                apply_climber_state();
                node::info("Climber step -> {} ({}).", climber_step_, climber_.state_str());
            }
        }

        if (mode != ChassisMode::Flow && chassis_mode_ == ChassisMode::Flow) {
            following_velocity_controller_.reset();
        }

        update_spin_stuck_watchdog(mode);
        chassis_mode_ = mode;
    }

    void reset_all_controls() {
        chassis_mode_ = rmcs_msgs::ChassisMode::Yaw_Free;
        *chassis_control_velocity_ = {kNaN, kNaN, kNaN};
        *chassis_control_power_limit_ = 0.0;

        climber_step_ = 0;
        climber_.reset();
        for (auto& lift : lifts_) {
            *lift.target_angle = kNaN;
        }

        spin_stuck_count_ = 0;
        spin_reverse_cooldown_ = 0;
        following_velocity_controller_.reset();
    }

    void update_spin_stuck_watchdog(rmcs_msgs::ChassisMode mode) {
        constexpr auto kSpinStuckConfirmTicks = std::size_t{300};
        constexpr auto kSpinReverseCooldownTicks = std::size_t{1000};
        constexpr auto kSpinStuckAngularVelocityRatio = double{0.2};

        using rmcs_msgs::ChassisMode;

        if (spin_reverse_cooldown_ > 0) {
            --spin_reverse_cooldown_;
            spin_stuck_count_ = 0;
            return;
        }

        if (mode != ChassisMode::SPIN || !chassis_yaw_velocity_imu_.ready()) {
            spin_stuck_count_ = 0;
            return;
        }

        const auto expected = 0.6 * angular_velocity_max_;
        if (std::abs(*chassis_yaw_velocity_imu_) >= kSpinStuckAngularVelocityRatio * expected) {
            spin_stuck_count_ = 0;
            return;
        }

        if (++spin_stuck_count_ < kSpinStuckConfirmTicks)
            return;

        spinning_forward_ = !spinning_forward_;
        spin_reverse_cooldown_ = kSpinReverseCooldownTicks;
        spin_stuck_count_ = 0;

        node::warn("Spin stuck detected, reverse spinning direction.");
    }

    void update_velocity_control() {
        const auto translational_velocity = update_translational_velocity_control();
        const auto angular_velocity = update_angular_velocity_control();

        chassis_control_velocity_->vector << translational_velocity, angular_velocity;
        *chassis_control_power_limit_ = power_limit_;
    }

    Eigen::Vector2d update_translational_velocity_control() {
        if (chassis_mode_ == rmcs_msgs::ChassisMode::None) {
            return Eigen::Vector2d::Zero();
        }

        Eigen::Vector2d translational_velocity =
            Eigen::Rotation2Dd{*gimbal_yaw_angle_} * (*joystick_left_);

        if (translational_velocity.norm() > 1.0)
            translational_velocity.normalize();

        translational_velocity *= *speed_limit_;

        return translational_velocity;
    }

    double update_angular_velocity_control() {
        double angular_velocity = 0.0;

        using namespace rmcs_msgs;
        switch (chassis_mode_) {
        case ChassisMode::Yaw_Free: break;

        case ChassisMode::Flow: {
            const double err = std::remainder(*gimbal_yaw_angle_, 2.0 * std::numbers::pi);
            angular_velocity = following_velocity_controller_.update(err);
        } break;

        case ChassisMode::SPIN:
            angular_velocity =
                0.6 * (spinning_forward_ ? angular_velocity_max_ : -angular_velocity_max_);
            break;

        default: break;
        }

        return angular_velocity;
    }

    static constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
    static constexpr double power_limit_ = 120.0;
    static constexpr std::size_t kClimberStepCount = 4;

    const double translational_velocity_max_{node::param_or("translational_velocity_max", 3.0)};
    const double angular_velocity_max_{node::param_or("angular_velocity_max", 10.0)};

    Climber climber_;
    std::size_t climber_step_ = 0;

    struct LiftMotor {
        InputInterface<double> angle;
        InputInterface<double> velocity;
        InputInterface<double> torque;

        OutputInterface<double> target_angle;
    };
    std::array<LiftMotor, 4> lifts_;

    InputInterface<Eigen::Vector2d> joystick_right_;
    InputInterface<Eigen::Vector2d> joystick_left_;
    InputInterface<rmcs_msgs::Switch> switch_right_;
    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<rmcs_msgs::PriorityMode> priority_mode_;
    InputInterface<rmcs_msgs::ChassisMode> chassis_control_mode_;

    bool initial_check_done_ = false;
    rmcs_msgs::Switch last_switch_left_ = rmcs_msgs::Switch::UNKNOWN;

    InputInterface<double> gimbal_yaw_angle_;
    InputInterface<double> chassis_yaw_velocity_imu_;

    rmcs_msgs::ChassisMode chassis_mode_ = rmcs_msgs::ChassisMode::Yaw_Free;
    bool spinning_forward_ = true;

    std::size_t spin_stuck_count_ = 0;
    std::size_t spin_reverse_cooldown_ = 0;

    pid::PidCalculator following_velocity_controller_{
        node::param_or("following_velocity_kp", 8.0),
        node::param_or("following_velocity_ki", 0.0),
        node::param_or("following_velocity_kd", 0.0),
    };

    OutputInterface<rmcs_description::BaseLink::DirectionVector> chassis_control_velocity_;
    OutputInterface<double> chassis_control_power_limit_;
    OutputInterface<double> speed_limit_;
};

} // namespace rmcs_core::controller::chassis

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::chassis::TankChassisController, rmcs_executor::Component)
