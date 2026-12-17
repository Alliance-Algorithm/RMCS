#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include <eigen3/Eigen/Dense>
#include <rclcpp/node.hpp>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_utility/eigen_structured_bindings.hpp>

#include "controller/chassis/omni_wheel_allocator.hpp"
#include "controller/chassis/traction_controller.hpp"
#include "controller/pid/matrix_pid_calculator.hpp"
#include "controller/pid/pid_calculator.hpp"

namespace rmcs_core::controller::chassis {

class OmniWheelController
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    OmniWheelController()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true))
        , slip_enabled_(get_parameter_or("slip_observer.enabled", false))
        , observation_only_(get_parameter_or("slip_observer.observation_only", true))
        , observer_(observer_config(), wheel_radius_, span_)
        , traction_(traction_config())
        , translational_velocity_pid_calculator_(10.0, 0.0, 0.0)
        , angular_velocity_pid_calculator_(5.0, 0.0, 0.0)
        , wheel_velocity_pid_(0.8, 0.0, 0.0) {
        register_input("/chassis/control_velocity", chassis_control_velocity_);
        register_input("/chassis/control_power_limit", power_limit_);
        register_input("/chassis/imu/sample", imu_, false);
        constexpr std::array names = {"left_front", "left_back", "right_back", "right_front"};
        for (size_t i = 0; i < wheels_.size(); ++i) {
            const std::string prefix = std::string{"/chassis/"} + names[i] + "_wheel/";
            auto& wheel = wheels_[i];
            register_input(prefix + "velocity", wheel.velocity);
            register_input(prefix + "torque", wheel.feedback, false);
            // Older providers only expose the common limit through the left-front motor.
            register_input(prefix + "max_torque", wheel.max_torque, i == 0);
            register_output(prefix + "control_torque", wheel.command, 0.0);
            register_output(prefix + "traction_ratio", wheel.ratio, 1.0);
        }
        register_output("/chassis/slip/diagonal_13", diagonal_13_, nan_);
        register_output("/chassis/slip/diagonal_24", diagonal_24_, nan_);
        register_output("/chassis/slip/translation_x", translation_x_, nan_);
        register_output("/chassis/slip/translation_y", translation_y_, nan_);
    }

    void before_updating() override {
        if (!slip_enabled_)
            return;
        if (!imu_.ready()
            || !std::ranges::all_of(wheels_, [](const auto& w) { return w.feedback.ready(); })) {
            RCLCPP_WARN(
                get_logger(),
                "Missing chassis IMU or wheel torque feedback. Using fixed traction limits.");
            slip_enabled_ = false;
        } else {
            RCLCPP_INFO(
                get_logger(), "IMU slip observer in %s mode",
                observation_only_ ? "observation" : "traction control");
        }
    }

    void update() override {
        Eigen::Vector4d velocities, limits;
        for (int i = 0; i < 4; ++i) {
            velocities[i] = *wheels_[i].velocity;
            const auto& limit = wheels_[i].max_torque;
            limits[i] = limit.ready() ? *limit : *wheels_.front().max_torque;
        }
        if (!chassis_control_velocity_->vector.allFinite() || !velocities.allFinite()
            || !limits.allFinite() || limits.minCoeff() <= 0.0 || !(*power_limit_ >= 0.0)) {
            reset_all_controls();
            return;
        }

        Eigen::Vector4d ratio = Eigen::Vector4d::Ones();
        if (slip_enabled_) {
            Eigen::Vector4d feedback;
            for (int i = 0; i < 4; ++i)
                feedback[i] = *wheels_[i].feedback;
            const auto slip = observer_.update(*imu_, velocities, std::chrono::steady_clock::now());
            ratio = traction_.update(slip, feedback);
            publish_slip(slip, ratio);
            if (observation_only_)
                ratio.setOnes();
        }
        limits = limits.cwiseMin(ratio * (friction_coefficient_ * mass_ * g_ * wheel_radius_ / 4));

        const auto chassis_velocity = omni_wheel_odometry(velocities, wheel_radius_, span_);
        const auto demand = calculate_chassis_control_torque(chassis_velocity);
        const auto pid = calculate_wheel_pid_torques(velocities, chassis_velocity);
        const auto commands = OmniWheelAllocator::allocate(
            velocities, demand.torque, demand.lambda, pid, limits, *power_limit_);
        for (int i = 0; i < 4; ++i)
            *wheels_[i].command = commands[i];
    }

private:
    struct Wheel {
        InputInterface<double> velocity, feedback, max_torque;
        OutputInterface<double> command, ratio;
    };

    struct ChassisControlTorque {
        Eigen::Vector2d torque;
        Eigen::Vector2d lambda;
    };

    Eigen::Vector3d vector_parameter(const std::string& name) {
        const auto v = get_parameter_or(name, std::vector<double>{0., 0., 0.});
        if (v.size() != 3)
            throw std::invalid_argument(name + " requires three components");
        return {v[0], v[1], v[2]};
    }

    SlipObserver::Config observer_config() {
        SlipObserver::Config c;
        c.imu_position = vector_parameter("slip_observer.imu_position");
        c.gyro_bias = vector_parameter("slip_observer.gyro_bias");
        c.accel_bias = vector_parameter("slip_observer.accel_bias");
        c.window_ms = get_parameter_or("slip_observer.window_ms", c.window_ms);
        c.gyro_filter_cutoff =
            get_parameter_or("slip_observer.gyro_filter_cutoff", c.gyro_filter_cutoff);
        c.accel_filter_cutoff =
            get_parameter_or("slip_observer.accel_filter_cutoff", c.accel_filter_cutoff);
        return c;
    }

    TractionController::Config traction_config() {
        TractionController::Config c;
        c.rotation_slip_enter =
            get_parameter_or("slip_observer.rotation_slip_enter", c.rotation_slip_enter);
        c.rotation_slip_exit =
            get_parameter_or("slip_observer.rotation_slip_exit", c.rotation_slip_exit);
        c.translation_slip_enter =
            get_parameter_or("slip_observer.translation_slip_enter", c.translation_slip_enter);
        c.translation_slip_exit =
            get_parameter_or("slip_observer.translation_slip_exit", c.translation_slip_exit);
        c.confirm_time_ms = get_parameter_or("slip_observer.confirm_time_ms", c.confirm_time_ms);
        c.recovery_time_ms = get_parameter_or("slip_observer.recovery_time_ms", c.recovery_time_ms);
        c.min_traction_ratio =
            get_parameter_or("slip_observer.min_traction_ratio", c.min_traction_ratio);
        c.decrease_rate = get_parameter_or("slip_observer.decrease_rate", c.decrease_rate);
        c.recovery_rate = get_parameter_or("slip_observer.recovery_rate", c.recovery_rate);
        return c;
    }

    void publish_slip(const SlipObserver::Result& slip, const Eigen::Vector4d& ratio) {
        *diagonal_13_ = slip.gyro_valid ? slip.diagonal.x() : nan_;
        *diagonal_24_ = slip.gyro_valid ? slip.diagonal.y() : nan_;
        *translation_x_ = slip.translation_valid ? slip.translation.x() : nan_;
        *translation_y_ = slip.translation_valid ? slip.translation.y() : nan_;
        for (int i = 0; i < 4; ++i)
            *wheels_[i].ratio = ratio[i];
    }

    void reset_all_controls() {
        for (auto& wheel : wheels_)
            *wheel.command = 0.0;
        observer_.reset();
        traction_.reset();
        publish_slip({}, Eigen::Vector4d::Ones());
        translational_velocity_pid_calculator_.reset();
        angular_velocity_pid_calculator_.reset();
        wheel_velocity_pid_.reset();
    }

    ChassisControlTorque calculate_chassis_control_torque(const Eigen::Vector3d& chassis_velocity) {
        ChassisControlTorque result;

        Eigen::Vector3d err = chassis_control_velocity_->vector - chassis_velocity;
        Eigen::Vector2d translational_torque =
            (-std::numbers::sqrt2 / 4 * wheel_radius_) * mass_
            * translational_velocity_pid_calculator_.update(err.head<2>());
        result.torque.x() = translational_torque.norm();
        result.torque.y() = (-std::numbers::sqrt2 / 4 * wheel_radius_)
                          * (moment_of_inertia_ / span_)
                          * angular_velocity_pid_calculator_.update(err[2]);

        Eigen::Vector2d translational_torque_direction;
        if (result.torque.x() > 0)
            translational_torque_direction = translational_torque / result.torque.x();
        else
            translational_torque_direction = Eigen::Vector2d::UnitX();
        auto& [x, y] = translational_torque_direction;
        result.lambda = {-x + y, -x - y};

        return result;
    }

    Eigen::Vector4d calculate_wheel_pid_torques(
        const Eigen::Vector4d& wheel_velocities, const Eigen::Vector3d& chassis_velocity) {
        const auto& [x, y, z] = chassis_velocity;
        Eigen::Vector4d wheel_control_velocity = {
            -x + y + span_ * z,
            -x - y + span_ * z,
            +x - y + span_ * z,
            +x + y + span_ * z,
        };
        wheel_control_velocity *= -1 / (std::numbers::sqrt2 * wheel_radius_);
        return wheel_velocity_pid_.update(wheel_control_velocity - wheel_velocities);
    }

    static constexpr double nan_ = std::numeric_limits<double>::quiet_NaN();
    static constexpr double g_ = 9.81;
    static constexpr double mass_ = 22.0;
    static constexpr double moment_of_inertia_ = 4.08;
    static constexpr double chassis_radius_x_ = 0.2, chassis_radius_y_ = 0.2;
    static constexpr double span_ = chassis_radius_x_ + chassis_radius_y_;
    static constexpr double wheel_radius_ = 0.07;
    static constexpr double friction_coefficient_ = 0.6;

    std::array<Wheel, 4> wheels_;
    InputInterface<rmcs_description::BaseLink::DirectionVector> chassis_control_velocity_;
    InputInterface<double> power_limit_;
    InputInterface<rmcs_msgs::ChassisImuSample> imu_;
    OutputInterface<double> diagonal_13_, diagonal_24_, translation_x_, translation_y_;
    bool slip_enabled_;
    const bool observation_only_;
    SlipObserver observer_;
    TractionController traction_;

    pid::MatrixPidCalculator<2> translational_velocity_pid_calculator_;
    pid::PidCalculator angular_velocity_pid_calculator_;
    pid::MatrixPidCalculator<4> wheel_velocity_pid_;
};

} // namespace rmcs_core::controller::chassis

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::chassis::OmniWheelController, rmcs_executor::Component)
