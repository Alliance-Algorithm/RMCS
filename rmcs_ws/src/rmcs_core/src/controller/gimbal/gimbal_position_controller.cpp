#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <utility>

#include <eigen3/Eigen/Dense>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/mouse.hpp>
#include <rmcs_msgs/switch.hpp>

#include "controller/pid/pid_calculator.hpp"

namespace rmcs_core::controller::gimbal {

class GimbalPositionController
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    GimbalPositionController()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true))
        , logger_(get_logger())
        , enable_tolerance_(get_parameter_or("enable_tolerance", 0.01)) {

        register_input("/remote/joystick/left", joystick_left_);
        register_input("/remote/switch/left", switch_left_);
        register_input("/remote/switch/right", switch_right_);
        register_input("/remote/mouse", mouse_, false);

        register_input("/tf", tf_, false);
        register_input("/auto_aim/should_control", auto_aim_should_control_, false);
        register_input("/auto_aim/control_direction", auto_aim_control_direction_, false);

        init_axis(yaw_, "yaw", -31.4, 31.4);
        init_axis(pitch_, "pitch", -3.0, 3.0);
    }

    void before_updating() override {
        if (!mouse_.ready())
            mouse_.make_and_bind_directly(rmcs_msgs::Mouse::zero());
        if (!auto_aim_should_control_.ready())
            auto_aim_should_control_.make_and_bind_directly(false);
        if (!auto_aim_control_direction_.ready())
            auto_aim_control_direction_.make_and_bind_directly(Eigen::Vector3d::Constant(nan_));
        yaw_.bind_optional_inputs(nan_);
        pitch_.bind_optional_inputs(nan_);
    }

    void update() override {
        using namespace rmcs_msgs;

        const auto switch_left = *switch_left_;
        const auto switch_right = *switch_right_;
        if (switch_left == Switch::UNKNOWN || switch_right == Switch::UNKNOWN
            || switch_right == Switch::DOWN) {
            reset_all_controls();
            return;
        }

        if (!*yaw_.online || !*pitch_.online) {
            if (!online_warned_) {
                RCLCPP_WARN(
                    logger_, "gimbal motors not reporting data (yaw=%d, pitch=%d)",
                    static_cast<int>(*yaw_.online), static_cast<int>(*pitch_.online));
                online_warned_ = true;
            }
            reset_all_controls();
            return;
        }
        online_warned_ = false;

        if (!ensure_enabled()) {
            reset_all_controls();
            return;
        }

        const auto now = std::chrono::steady_clock::now();
        const bool auto_aim_requested = mouse_->right || switch_right == Switch::UP;
        const auto auto_aim_targets =
            auto_aim_requested ? resolve_auto_aim_targets() : std::nullopt;
        const bool auto_aim_active = auto_aim_targets.has_value();

        if (auto_aim_active != last_auto_aim_active_) {
            yaw_.target_velocity_init = false;
            pitch_.target_velocity_init = false;
            last_auto_aim_active_ = auto_aim_active;
        }

        double yaw_desired = 0.0;
        double pitch_desired = 0.0;
        if (auto_aim_targets) {
            std::tie(yaw_desired, pitch_desired) = *auto_aim_targets;
        } else {
            const auto joystick = *joystick_left_;
            yaw_desired = yaw_.target + joystick.y() * yaw_.step;
            pitch_desired = pitch_.target - joystick.x() * pitch_.step;
        }

        yaw_.update(yaw_desired, auto_aim_active, now, logger_);
        pitch_.update(pitch_desired, auto_aim_active, now, logger_);
    }

private:
    struct Axis {
        std::string name;
        double min_angle = 0.0;
        double max_angle = 0.0;
        double step = 0.0015;
        double ff_gain = 0.0;
        double velocity_filter_alpha = 0.15;
        bool use_imu_velocity = false;
        double friction_comp = 0.0;
        double friction_comp_deadband = 0.15;
        double max_total_torque = 3.0;
        int log_period_ticks = 200;
        double gravity_comp = 0.0;

        double target = nan_;
        double target_velocity = 0.0;
        double last_target = 0.0;
        double velocity_filtered = 0.0;
        double last_angle = 0.0;
        std::chrono::steady_clock::time_point last_time{};
        bool velocity_init = false;
        bool target_velocity_init = false;
        int log_tick = 0;

        pid::PidCalculator angle_pid;
        pid::PidCalculator velocity_pid;

        InputInterface<double> angle;
        InputInterface<double> velocity_imu;
        InputInterface<bool> online;
        OutputInterface<double> control_torque;
        OutputInterface<double> control_angle;

        void bind_optional_inputs(double fallback) {
            if (!velocity_imu.ready())
                velocity_imu.make_and_bind_directly(fallback);
        }

        bool within_enable_range(double tolerance) const {
            return *angle >= min_angle - tolerance && *angle <= max_angle + tolerance;
        }

        void reset_filters() {
            angle_pid.reset();
            velocity_pid.reset();
            velocity_init = false;
            target_velocity_init = false;
            velocity_filtered = 0.0;
        }

        void reset() {
            target = nan_;
            *control_torque = nan_;
            *control_angle = nan_;
            reset_filters();
        }

        void update(
            double desired_target, bool auto_aim_active, std::chrono::steady_clock::time_point now,
            const rclcpp::Logger& logger) {
            target = std::clamp(desired_target, min_angle, max_angle);
            *control_angle = target;

            if (velocity_init) {
                const double dt = std::chrono::duration<double>(now - last_time).count();
                if (dt > 1e-4 && dt < 0.1) {
                    const double raw = (*angle - last_angle) / dt;
                    velocity_filtered += velocity_filter_alpha * (raw - velocity_filtered);
                }
            } else {
                velocity_filtered = 0.0;
                velocity_init = true;
            }
            last_angle = *angle;
            last_time = now;

            if (auto_aim_active) {
                target_velocity = 0.0;
                target_velocity_init = false;
            } else if (target_velocity_init) {
                const double raw = (target - last_target) / kControlPeriod;
                target_velocity += kTargetVelocityFilterAlpha * (raw - target_velocity);
            } else {
                target_velocity = 0.0;
                target_velocity_init = true;
            }
            last_target = target;

            const bool imu_active = use_imu_velocity && std::isfinite(*velocity_imu);
            const double feedback_velocity = imu_active ? *velocity_imu : velocity_filtered;

            const double velocity_setpoint =
                angle_pid.update(target - *angle) + ff_gain * target_velocity;
            const double pid_torque = velocity_pid.update(velocity_setpoint - feedback_velocity);

            double total_torque = pid_torque;
            if (friction_comp > 0.0 && std::abs(velocity_setpoint) > friction_comp_deadband)
                total_torque += std::copysign(friction_comp, velocity_setpoint);
            if (gravity_comp != 0.0)
                total_torque += gravity_comp * std::cos(*angle);
            total_torque = std::clamp(total_torque, -max_total_torque, max_total_torque);
            *control_torque = total_torque;

            if (log_period_ticks > 0 && ++log_tick >= log_period_ticks) {
                log_tick = 0;
                RCLCPP_INFO(
                    logger,
                    "[%-5s] aa=%d imu=%d err=%+.3f tgt=%+.3f act=%+.3f vel=%+.2f vsp=%+.2f "
                    "trq=%+.3f fric=%+.3f",
                    name.c_str(), static_cast<int>(auto_aim_active), static_cast<int>(imu_active),
                    target - *angle, target, *angle, feedback_velocity, velocity_setpoint,
                    total_torque, total_torque - pid_torque);
            }
        }
    };

    std::optional<std::pair<double, double>> resolve_auto_aim_targets() const {
        if (!tf_.ready() || !*auto_aim_should_control_ || !auto_aim_control_direction_->allFinite()
            || auto_aim_control_direction_->squaredNorm() <= 1e-8) {
            return std::nullopt;
        }

        const auto dir_yaw = fast_tf::cast<rmcs_description::YawLink>(
            rmcs_description::OdomImu::DirectionVector{auto_aim_control_direction_->normalized()},
            *tf_);
        const double xy_norm = std::hypot(dir_yaw->x(), dir_yaw->y());
        if (xy_norm <= 1e-6)
            return std::nullopt;

        const double yaw_target = *yaw_.angle + std::atan2(dir_yaw->y(), dir_yaw->x());
        const double pitch_target = -std::atan2(dir_yaw->z(), xy_norm);
        return std::make_pair(yaw_target, pitch_target);
    }

    void init_axis(Axis& axis, const std::string& name, double default_min, double default_max) {
        axis.name = name;
        axis.min_angle = get_parameter_or(name + "_min_angle", default_min);
        axis.max_angle = get_parameter_or(name + "_max_angle", default_max);
        axis.step = get_parameter_or(name + "_step", 0.0015);
        axis.ff_gain = get_parameter_or(name + "_target_velocity_ff_gain", 0.0);
        axis.velocity_filter_alpha = get_parameter_or(name + "_velocity_filter_alpha", 0.15);
        axis.use_imu_velocity = get_parameter_or(name + "_use_imu_velocity", false);
        axis.friction_comp = get_parameter_or(name + "_friction_comp", 0.0);
        axis.friction_comp_deadband = get_parameter_or(name + "_friction_comp_deadband", 0.15);
        axis.log_period_ticks = static_cast<int>(get_parameter_or(name + "_log_period_ms", 200.0));
        axis.gravity_comp = get_parameter_or(name + "_gravity_comp", 0.0);

        const double max_velocity = get_parameter_or(name + "_max_velocity", 1.5);
        const double max_torque = get_parameter_or(name + "_max_torque", 0.3);
        axis.max_total_torque = get_parameter_or(name + "_max_total_torque", max_torque);

        axis.angle_pid = configure_pid(name + "_angle_", 10.0, 0.0, max_velocity);
        axis.velocity_pid = configure_pid(name + "_velocity_", 4.0, 0.0, max_torque);

        register_input("/gimbal/" + name + "/angle", axis.angle);
        register_input("/gimbal/" + name + "/velocity_imu", axis.velocity_imu, false);
        register_input("/gimbal/" + name + "/online", axis.online);
        register_output("/gimbal/" + name + "/control_torque", axis.control_torque, nan_);
        register_output("/gimbal/" + name + "/control_angle", axis.control_angle, nan_);
    }

    pid::PidCalculator configure_pid(
        const std::string& prefix, double default_kp, double default_ki, double max_output) {
        auto pid = pid::make_pid_calculator(*this, prefix, default_kp, default_ki, 0.0);
        pid.output_min = -max_output;
        pid.output_max = max_output;
        if (pid.ki > 0.0 && !has_parameter(prefix + "integral_max")) {
            const double limit = max_output / pid.ki;
            pid.integral_min = -limit;
            pid.integral_max = limit;
        }
        return pid;
    }

    bool ensure_enabled() {
        if (!std::isnan(yaw_.target))
            return true;

        if (!yaw_.within_enable_range(enable_tolerance_)
            || !pitch_.within_enable_range(enable_tolerance_)) {
            if (!limit_warned_) {
                RCLCPP_ERROR(
                    logger_,
                    "gimbal far out of limits at enable: yaw=%.2f in [%.2f, %.2f], "
                    "pitch=%.2f in [%.2f, %.2f]",
                    *yaw_.angle, yaw_.min_angle, yaw_.max_angle, *pitch_.angle, pitch_.min_angle,
                    pitch_.max_angle);
                limit_warned_ = true;
            }
            return false;
        }
        limit_warned_ = false;

        yaw_.target = std::clamp(*yaw_.angle, yaw_.min_angle, yaw_.max_angle);
        pitch_.target = std::clamp(*pitch_.angle, pitch_.min_angle, pitch_.max_angle);
        yaw_.reset_filters();
        pitch_.reset_filters();

        if (yaw_.target != *yaw_.angle || pitch_.target != *pitch_.angle)
            RCLCPP_WARN(
                logger_,
                "gimbal enabled slightly out of range, target clamped: yaw %.2f -> %.2f, "
                "pitch %.2f -> %.2f",
                *yaw_.angle, yaw_.target, *pitch_.angle, pitch_.target);
        else
            RCLCPP_INFO(
                logger_, "gimbal enabled at yaw=%.2f rad, pitch=%.2f rad", *yaw_.angle,
                *pitch_.angle);

        return true;
    }

    void reset_all_controls() {
        if (!std::isnan(yaw_.target))
            RCLCPP_INFO(logger_, "gimbal disabled");
        last_auto_aim_active_ = false;
        yaw_.reset();
        pitch_.reset();
    }

    static constexpr double nan_ = std::numeric_limits<double>::quiet_NaN();
    static constexpr double kControlPeriod = 1.0 / 1000.0;
    static constexpr double kTargetVelocityFilterAlpha = 0.25;

    rclcpp::Logger logger_;
    const double enable_tolerance_;

    Axis yaw_;
    Axis pitch_;
    bool limit_warned_ = false;
    bool online_warned_ = false;
    bool last_auto_aim_active_ = false;

    InputInterface<Eigen::Vector2d> joystick_left_;
    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<rmcs_msgs::Switch> switch_right_;
    InputInterface<rmcs_msgs::Mouse> mouse_;

    InputInterface<rmcs_description::Tf> tf_;
    InputInterface<bool> auto_aim_should_control_;
    InputInterface<Eigen::Vector3d> auto_aim_control_direction_;
};

} // namespace rmcs_core::controller::gimbal

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::gimbal::GimbalPositionController, rmcs_executor::Component)
