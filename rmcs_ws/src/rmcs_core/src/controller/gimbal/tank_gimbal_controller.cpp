#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

#include <eigen3/Eigen/Geometry>
#include <rclcpp/node.hpp>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/gimbal_mode.hpp>
#include <rmcs_msgs/keyboard.hpp>
#include <rmcs_msgs/switch.hpp>
#include <rmcs_utility/normalize_angle.hpp>
#include <rmcs_utility/rclcpp/node_mixin.hpp>

#include "controller/pid/pid_calculator.hpp"

namespace rmcs_core::controller::gimbal {

using namespace rmcs_description;

class TankGimbalController
    : public rmcs_executor::Component
    , public rclcpp::Node
    , public rmcs_utility::NodeMixin {
public:
    TankGimbalController()
        : Node{get_component_name(), node::options()}
        , top_yaw_angle_pid_{pid::make_pid_calculator(*this, "top_yaw_angle_", 10.0, 0.0, 0.0)}
        , top_yaw_velocity_pid_{pid::make_pid_calculator(*this, "top_yaw_velocity_", 5.0, 0.0, 0.0)}
        , bottom_yaw_angle_pid_{pid::make_pid_calculator(*this, "bottom_yaw_angle_", 8.0, 0.0, 0.0)}
        , bottom_yaw_velocity_pid_{
              pid::make_pid_calculator(*this, "bottom_yaw_velocity_", 2.0, 0.0, 0.0)}
        , pitch_angle_pid_{pid::make_pid_calculator(*this, "pitch_angle_", 15.0, 0.0, 0.0)}
        , pitch_velocity_pid_{pid::make_pid_calculator(*this, "pitch_velocity_", 6.0, 0.0, 0.0)} {

        register_input("/remote/joystick/right", joystick_right_);
        register_input("/remote/switch/left", switch_left_);
        register_input("/remote/switch/right", switch_right_);
        register_input("/remote/mouse/velocity", mouse_velocity_, false);
        register_input("/remote/keyboard", keyboard_, false);

        register_input("/tf", tf_, false);

        register_input("/gimbal/top_yaw/angle", top_yaw_angle_);
        register_input("/gimbal/top_yaw/velocity", top_yaw_velocity_);
        register_input("/gimbal/bottom_yaw/angle", bottom_yaw_angle_);
        register_input("/gimbal/bottom_yaw/velocity", bottom_yaw_velocity_);
        register_input("/gimbal/pitch/angle", pitch_angle_);
        register_input("/gimbal/pitch/velocity", pitch_velocity_);

        register_input("/gimbal/yaw/velocity_imu", gimbal_yaw_velocity_imu_);
        register_input("/gimbal/pitch/velocity_imu", gimbal_pitch_velocity_imu_);
        register_input("/chassis/yaw_imu_velocity", chassis_yaw_velocity_imu_, false);

        register_output("/gimbal/mode", gimbal_mode_, rmcs_msgs::GimbalMode::IMU);
        register_output("/gimbal/yaw/angle", yaw_angle_, 0.0);
        register_output("/gimbal/yaw/velocity", yaw_velocity_, 0.0);
        register_output("/gimbal/yaw/control_angle_error", yaw_angle_error_, kNaN);
        register_output("/gimbal/pitch/control_angle_error", pitch_angle_error_, kNaN);

        register_output("/gimbal/top_yaw/control_torque", top_yaw_control_torque_, kNaN);
        register_output("/gimbal/bottom_yaw/control_torque", bottom_yaw_control_torque_, kNaN);
        register_output("/gimbal/pitch/control_torque", pitch_control_torque_, kNaN);
    }

    void before_updating() override {
        if (!mouse_velocity_.ready())
            mouse_velocity_.make_and_bind_directly(Eigen::Vector2d::Zero());
        if (!keyboard_.ready())
            keyboard_.make_and_bind_directly(rmcs_msgs::Keyboard::zero());
        if (!chassis_yaw_velocity_imu_.ready()) {
            node::info("Failed to fetch \"/chassis/yaw_imu_velocity\", fallback to NaN.");
            chassis_yaw_velocity_imu_.bind_directly(kNaN);
        }
    }

    void update() override {
        using namespace rmcs_msgs;

        update_combined_yaw_status();

        const auto switch_left = *switch_left_;
        const auto switch_right = *switch_right_;
        const auto keyboard = *keyboard_;

        do {
            if ((switch_left == Switch::UNKNOWN || switch_right == Switch::UNKNOWN)
                || (switch_left == Switch::DOWN && switch_right == Switch::DOWN)) {
                reset_all_control();
                break;
            }

            if (switch_left == rmcs_msgs::Switch::MIDDLE) {
                if (last_switch_right_ != rmcs_msgs::Switch::UP
                    && switch_right == rmcs_msgs::Switch::UP) {
                    gimbal_mode_state_ = gimbal_mode_state_ == GimbalMode::IMU ? GimbalMode::ENCODER
                                                                               : GimbalMode::IMU;
                }
            } else if (!last_keyboard_.e && keyboard.e) {
                gimbal_mode_state_ =
                    gimbal_mode_state_ == GimbalMode::IMU ? GimbalMode::ENCODER : GimbalMode::IMU;
            } else if (
                !last_keyboard_.c && keyboard.c && gimbal_mode_state_ == GimbalMode::ENCODER) {
                gimbal_mode_state_ = GimbalMode::IMU;
            }

            const auto mode = gimbal_mode_state_;
            *gimbal_mode_ = mode;

            if (mode != last_gimbal_mode_) {
                reset_pids();
                imu_yaw_target_ = kNaN;
                imu_pitch_target_ = kNaN;
                encoder_top_yaw_target_ = kNaN;
                encoder_pitch_target_ = kNaN;
            }

            if (mode == GimbalMode::IMU) {
                update_imu_mode();
            } else {
                update_encoder_mode();
            }

            last_gimbal_mode_ = mode;
        } while (false);

        last_keyboard_ = keyboard;
        last_switch_left_ = switch_left;
        last_switch_right_ = switch_right;
    }

private:
    void update_combined_yaw_status() {
        double yaw_angle = rmcs_utility::normalize_angle(*top_yaw_angle_ + *bottom_yaw_angle_);
        if (yaw_angle < 0.0)
            yaw_angle += kTwoPi;
        *yaw_angle_ = yaw_angle;
        *yaw_velocity_ = *top_yaw_velocity_ + *bottom_yaw_velocity_;
    }

    void reset_pids() {
        top_yaw_angle_pid_.reset();
        top_yaw_velocity_pid_.reset();
        bottom_yaw_angle_pid_.reset();
        bottom_yaw_velocity_pid_.reset();
        pitch_angle_pid_.reset();
        pitch_velocity_pid_.reset();
    }

    void reset_all_control() {
        reset_pids();

        gimbal_mode_state_ = rmcs_msgs::GimbalMode::IMU;
        last_gimbal_mode_ = rmcs_msgs::GimbalMode::IMU;
        *gimbal_mode_ = rmcs_msgs::GimbalMode::IMU;

        imu_yaw_target_ = kNaN;
        imu_pitch_target_ = kNaN;
        encoder_top_yaw_target_ = kNaN;
        encoder_pitch_target_ = kNaN;
        *yaw_angle_error_ = kNaN;
        *pitch_angle_error_ = kNaN;

        *top_yaw_control_torque_ = kNaN;
        *bottom_yaw_control_torque_ = kNaN;
        *pitch_control_torque_ = kNaN;
    }

    void update_imu_mode() {
        if (!tf_.ready()) {
            *yaw_angle_error_ = kNaN;
            *pitch_angle_error_ = kNaN;
            *top_yaw_control_torque_ = kNaN;
            *bottom_yaw_control_torque_ = kNaN;
            *pitch_control_torque_ = kNaN;
            return;
        }

        const auto yaw_forward =
            fast_tf::cast<OdomImu>(YawLink::DirectionVector{Eigen::Vector3d::UnitX()}, *tf_);
        if (!yaw_forward->allFinite() || std::hypot(yaw_forward->x(), yaw_forward->y()) <= kEps) {
            *yaw_angle_error_ = kNaN;
            *top_yaw_control_torque_ = kNaN;
            *bottom_yaw_control_torque_ = kNaN;
        } else {
            const double current_yaw = std::atan2(yaw_forward->y(), yaw_forward->x());
            if (std::isnan(imu_yaw_target_)) {
                imu_yaw_target_ = current_yaw;
            } else {
                const double yaw_shift = imu_joystick_sensitivity_ * joystick_right_->y()
                                       + imu_mouse_sensitivity_ * mouse_velocity_->y();
                imu_yaw_target_ = rmcs_utility::normalize_angle(imu_yaw_target_ + yaw_shift);
            }

            const double yaw_error = rmcs_utility::normalize_angle(imu_yaw_target_ - current_yaw);
            *yaw_angle_error_ = yaw_error;

            // Top yaw (fast axis): directly closes total yaw error with gimbal IMU velocity.
            *top_yaw_control_torque_ = top_yaw_velocity_pid_.update(
                top_yaw_angle_pid_.update(yaw_error) - *gimbal_yaw_velocity_imu_);

            // Bottom yaw (follow axis): absorbs total error + top yaw angle to recenter top yaw.
            const double bottom_error = rmcs_utility::normalize_angle(*top_yaw_angle_ + yaw_error);
            const double bottom_vel_imu = std::isfinite(*chassis_yaw_velocity_imu_)
                                            ? (*chassis_yaw_velocity_imu_ + *bottom_yaw_velocity_)
                                            : *bottom_yaw_velocity_;
            *bottom_yaw_control_torque_ = bottom_yaw_velocity_pid_.update(
                bottom_yaw_angle_pid_.update(bottom_error) - bottom_vel_imu);
        }

        const auto pitch_forward =
            fast_tf::cast<OdomImu>(PitchLink::DirectionVector{Eigen::Vector3d::UnitX()}, *tf_);
        const double pitch_xy = std::hypot(pitch_forward->x(), pitch_forward->y());
        if (!pitch_forward->allFinite() || pitch_xy <= kEps) {
            *pitch_angle_error_ = kNaN;
            *pitch_control_torque_ = kNaN;
            return;
        }

        // Pitch convention: level is 0, pitching upward is negative, downward is positive.
        const double current_pitch = -std::atan2(pitch_forward->z(), pitch_xy);
        const double pitch_offset = current_pitch - *pitch_angle_;
        const double world_pitch_min = pitch_min_angle_ + pitch_offset;
        const double world_pitch_max = pitch_max_angle_ + pitch_offset;
        if (std::isnan(imu_pitch_target_)) {
            imu_pitch_target_ = std::clamp(current_pitch, world_pitch_min, world_pitch_max);
        } else {
            const double pitch_shift = -imu_joystick_sensitivity_ * joystick_right_->x()
                                     + imu_mouse_sensitivity_ * mouse_velocity_->x();
            imu_pitch_target_ =
                std::clamp(imu_pitch_target_ + pitch_shift, world_pitch_min, world_pitch_max);
        }

        const double pitch_error = imu_pitch_target_ - current_pitch;
        *pitch_angle_error_ = pitch_error;
        *pitch_control_torque_ = pitch_velocity_pid_.update(
            pitch_angle_pid_.update(pitch_error) - *gimbal_pitch_velocity_imu_);
    }

    void update_encoder_mode() {
        *yaw_angle_error_ = kNaN;
        *pitch_angle_error_ = kNaN;

        if (std::isnan(encoder_top_yaw_target_)) {
            encoder_top_yaw_target_ =
                std::clamp(*top_yaw_angle_, top_yaw_min_angle_, top_yaw_max_angle_);
        } else {
            const double yaw_shift = encoder_joystick_sensitivity_ * joystick_right_->y()
                                   + encoder_mouse_sensitivity_ * mouse_velocity_->y();
            encoder_top_yaw_target_ = std::clamp(
                encoder_top_yaw_target_ + yaw_shift, top_yaw_min_angle_, top_yaw_max_angle_);
        }

        if (std::isnan(encoder_pitch_target_)) {
            encoder_pitch_target_ = std::clamp(*pitch_angle_, pitch_min_angle_, pitch_max_angle_);
        } else {
            const double pitch_shift = -encoder_joystick_sensitivity_ * joystick_right_->x()
                                     + encoder_mouse_pitch_sensitivity_ * mouse_velocity_->x();
            encoder_pitch_target_ = std::clamp(
                encoder_pitch_target_ + pitch_shift, pitch_min_angle_, pitch_max_angle_);
        }

        // Bottom yaw holds fixed encoder angle; top yaw & pitch track encoder targets precisely.
        const double bottom_error =
            rmcs_utility::normalize_angle(encoder_bottom_yaw_target_angle_ - *bottom_yaw_angle_);
        *bottom_yaw_control_torque_ = bottom_yaw_velocity_pid_.update(
            bottom_yaw_angle_pid_.update(bottom_error) - *bottom_yaw_velocity_);

        *top_yaw_control_torque_ = top_yaw_velocity_pid_.update(
            top_yaw_angle_pid_.update(encoder_top_yaw_target_ - *top_yaw_angle_)
            - *top_yaw_velocity_);

        *pitch_control_torque_ = pitch_velocity_pid_.update(
            pitch_angle_pid_.update(encoder_pitch_target_ - *pitch_angle_) - *pitch_velocity_);
    }

    static constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
    static constexpr double kTwoPi = 2.0 * std::numbers::pi;
    static constexpr double kEps = 1e-9;

    const double top_yaw_min_angle_{node::param_or("top_yaw_min_angle", -0.71)};
    const double top_yaw_max_angle_{node::param_or("top_yaw_max_angle", 0.70)};
    const double pitch_min_angle_{node::param_or("pitch_min_angle", -0.42)};
    const double pitch_max_angle_{node::param_or("pitch_max_angle", 0.22)};
    const double encoder_bottom_yaw_target_angle_{
        node::param_or("encoder_bottom_yaw_target_angle", 0.0)};

    const double imu_joystick_sensitivity_{node::param_or("imu_joystick_sensitivity", 0.006)};
    const double imu_mouse_sensitivity_{node::param_or("imu_mouse_sensitivity", 0.5)};
    const double encoder_joystick_sensitivity_{
        node::param_or("encoder_joystick_sensitivity", 0.006 * 0.02)};
    const double encoder_mouse_sensitivity_{
        node::param_or("encoder_mouse_sensitivity", 0.5 * 0.114)};
    const double encoder_mouse_pitch_sensitivity_{
        node::param_or("encoder_mouse_pitch_sensitivity", 0.5 * 0.095)};

    double imu_yaw_target_ = kNaN;
    double imu_pitch_target_ = kNaN;
    double encoder_top_yaw_target_ = kNaN;
    double encoder_pitch_target_ = kNaN;

    pid::PidCalculator top_yaw_angle_pid_, top_yaw_velocity_pid_;
    pid::PidCalculator bottom_yaw_angle_pid_, bottom_yaw_velocity_pid_;
    pid::PidCalculator pitch_angle_pid_, pitch_velocity_pid_;

    InputInterface<Eigen::Vector2d> joystick_right_;
    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<rmcs_msgs::Switch> switch_right_;
    InputInterface<Eigen::Vector2d> mouse_velocity_;
    InputInterface<rmcs_msgs::Keyboard> keyboard_;

    InputInterface<Tf> tf_;

    InputInterface<double> top_yaw_angle_, top_yaw_velocity_;
    InputInterface<double> bottom_yaw_angle_, bottom_yaw_velocity_;
    InputInterface<double> pitch_angle_, pitch_velocity_;

    InputInterface<double> gimbal_yaw_velocity_imu_, gimbal_pitch_velocity_imu_;
    InputInterface<double> chassis_yaw_velocity_imu_;

    rmcs_msgs::Keyboard last_keyboard_ = rmcs_msgs::Keyboard::zero();
    rmcs_msgs::Switch last_switch_left_ = rmcs_msgs::Switch::UNKNOWN;
    rmcs_msgs::Switch last_switch_right_ = rmcs_msgs::Switch::UNKNOWN;
    rmcs_msgs::GimbalMode gimbal_mode_state_ = rmcs_msgs::GimbalMode::IMU;
    rmcs_msgs::GimbalMode last_gimbal_mode_ = rmcs_msgs::GimbalMode::IMU;

    OutputInterface<rmcs_msgs::GimbalMode> gimbal_mode_;
    OutputInterface<double> yaw_angle_, yaw_velocity_;
    OutputInterface<double> yaw_angle_error_, pitch_angle_error_;
    OutputInterface<double> top_yaw_control_torque_;
    OutputInterface<double> bottom_yaw_control_torque_;
    OutputInterface<double> pitch_control_torque_;
};

} // namespace rmcs_core::controller::gimbal

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::gimbal::TankGimbalController, rmcs_executor::Component)
