#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>
#include <rclcpp/node.hpp>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/chassis_imu_sample.hpp>
#include <rmcs_utility/eigen_structured_bindings.hpp>
#include <rmcs_utility/ring_buffer.hpp>

#include "controller/chassis/qcp_solver.hpp"
#include "controller/pid/matrix_pid_calculator.hpp"
#include "controller/pid/pid_calculator.hpp"

namespace rmcs_core::controller::chassis {
namespace {

// Wheels are always ordered LF, LB, RB, RF. Keep the wheel-only projection independent of the IMU.
Eigen::Vector3d omni_wheel_odometry(const Eigen::Vector4d& w, double wheel_radius, double span) {
    return (-std::numbers::sqrt2 * wheel_radius / 4.0)
         * Eigen::Vector3d{-w[0] - w[1] + w[2] + w[3], w[0] - w[1] - w[2] + w[3], w.sum() / span};
}

class SlipObserver {
    using BoardTime = rmcs_msgs::BoardClock::time_point;

public:
    struct Config {
        Eigen::Vector3d imu_position = Eigen::Vector3d::Zero(); // Centre to IMU, body axes, m
        Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();    // rad/s
        Eigen::Vector3d accel_bias = Eigen::Vector3d::Zero();   // m/s²
        double window_ms = 50.0;
        double gyro_filter_cutoff = 40.0;
        double accel_filter_cutoff = 30.0;
    };

    struct Result {
        Eigen::Vector2d diagonal = Eigen::Vector2d::Zero();     // Mean slip of LF/RB and LB/RF, m/s
        Eigen::Vector2d translation = Eigen::Vector2d::Zero();  // Change in slip, body axes, m/s
        double dt = 0.0;
        bool gyro_valid = false;
        bool translation_valid = false;
    };

    SlipObserver(const Config& config, double wheel_radius, double span)
        : config_(config)
        , wheel_radius_(wheel_radius)
        , span_(span) {
        if (!(config.window_ms >= 10 && config.window_ms <= 200))
            throw std::invalid_argument("Slip observer window must be between 10 and 200 ms");
    }

    void reset() {
        window_.clear();
        filtered_.setZero();
        result_ = {};
    }

    Result update(const rmcs_msgs::ChassisImuSample& imu, const Eigen::Vector4d& velocities) {
        const double offset = seconds(imu.accel_timestamp - imu.gyro_timestamp);
        if (!imu.gyro_valid || !imu.accel_valid || std::abs(offset) > 0.005
            || !(std::abs(imu.orientation.squaredNorm() - 1.0) < 0.01)
            || imu.gyro_body.cwiseAbs().maxCoeff() >= 0.98 * 2000 * std::numbers::pi / 180
            || imu.accel_body.cwiseAbs().maxCoeff() >= 0.98 * 6 * 9.81) {
            reset();
            return result_;
        }

        if (const auto* last = window_.peek_back()) {
            const auto da = imu.accel_timestamp - last->stamp;
            const auto dg = imu.gyro_timestamp - last_gyro_;
            if (da < da.zero() || dg < dg.zero() || da > timeout_ || dg > timeout_) {
                reset();
                return result_;
            }
            if (da == da.zero() || dg == dg.zero()) {
                result_.dt = 0.0;
                return result_;
            }
        }

        last_gyro_ = imu.gyro_timestamp;
        const Eigen::Vector4d& w = velocities;

        const auto* last = window_.peek_back();
        const double dt = last ? seconds(imu.accel_timestamp - last->stamp) : 0.0;
        const Eigen::Vector3d gyro = imu.gyro_body - config_.gyro_bias;
        const Eigen::Vector2d diagonal =
            (wheel_radius_ / 2.0) * Eigen::Vector2d{w[0] + w[2], w[1] + w[3]}
            + Eigen::Vector2d::Constant(span_ / std::numbers::sqrt2 * gyro.z());
        result_.diagonal += gain(dt, config_.gyro_filter_cutoff) * (diagonal - result_.diagonal);
        result_.gyro_valid = true;
        result_.dt = dt;

        // Evaluate orientation at the accelerometer timestamp, not the executor tick.
        Eigen::Quaterniond dq;
        dq.w() = 1.0;
        dq.vec() = 0.5 * offset * gyro;
        const Eigen::Quaterniond q = (imu.orientation * dq).normalized();

        // Express both measurements at the IMU point in the same inertial frame. This also
        // compensates tangential and centripetal acceleration without differentiating the gyro.
        Eigen::Vector3d body_velocity = omni_wheel_odometry(w, wheel_radius_, span_);
        body_velocity.z() = 0.0;
        const Eigen::Vector3d velocity = q * (body_velocity + gyro.cross(config_.imu_position));
        const Eigen::Vector3d accel =
            q * (imu.accel_body - config_.accel_bias) - 9.81 * Eigen::Vector3d::UnitZ();

        Frame frame{
            imu.accel_timestamp, velocity.head<2>(), accel.head<2>(), Eigen::Vector2d::Zero()};
        if (last)
            frame.integral = last->integral + 0.5 * dt * (last->accel + frame.accel);
        if (!window_.push_back(std::move(frame))) {
            reset();
            return result_;
        }
        update_translation(*window_.peek_back(), q);
        return result_;
    }

private:
    struct Frame {
        BoardTime stamp;
        Eigen::Vector2d velocity;
        Eigen::Vector2d accel;
        Eigen::Vector2d integral;
    };

    static double seconds(auto duration) { return std::chrono::duration<double>(duration).count(); }

    static double gain(double dt, double hz) {
        return dt == 0.0 ? 1.0 : -std::expm1(-2.0 * std::numbers::pi * hz * dt);
    }

    void update_translation(const Frame& frame, const Eigen::Quaterniond& q) {
        const auto start = frame.stamp
                         - std::chrono::duration_cast<BoardTime::duration>(
                               std::chrono::duration<double, std::milli>{config_.window_ms});
        auto frames = window_.readable_view();
        while (frames.size() > 2 && frames[1].stamp <= start) {
            window_.pop_front([](const Frame&) noexcept {});
            frames = window_.readable_view();
        }
        const auto& a = frames.front();
        if (a.stamp > start || frames.size() < 2)
            return;
        const auto& b = frames[1];
        const double fraction = seconds(start - a.stamp) / seconds(b.stamp - a.stamp);
        const Eigen::Vector2d innovation =
            (frame.velocity - frame.integral) - (a.velocity - a.integral)
            - fraction * ((b.velocity - a.velocity) - (b.integral - a.integral));
        // Filter the residual, so the two sides of the comparison have identical phase delay.
        const double k =
            result_.translation_valid ? gain(result_.dt, config_.accel_filter_cutoff) : 1.0;
        filtered_ += k * (innovation - filtered_);
        result_.translation =
            (q.conjugate() * Eigen::Vector3d{filtered_.x(), filtered_.y(), 0.0}).head<2>();
        result_.translation_valid = true;
    }

    static constexpr auto timeout_ = std::chrono::milliseconds{10};
    const Config config_;
    const double wheel_radius_, span_;
    Result result_;
    BoardTime last_gyro_{};
    Eigen::Vector2d filtered_ = Eigen::Vector2d::Zero();
    rmcs_utility::RingBuffer<Frame> window_{256}; // 200 ms at 1 kHz plus interpolation samples
};

class TractionController {
public:
    struct Config {
        double rotation_slip_enter = 0.15;    // Diagonal mean wheel speed error, m/s
        double rotation_slip_exit = 0.06;
        double translation_slip_enter = 0.12; // Change in translation slip over the window, m/s
        double translation_slip_exit = 0.05;
        double confirm_time_ms = 15.0;
        double recovery_time_ms = 100.0;
        double min_traction_ratio = 0.3;
        double decrease_rate = 15.0;
        double recovery_rate = 1.5;
    };

    explicit TractionController(const Config& config)
        : config_(config) {}

    void reset() {
        ratio_.setOnes();
        states_ = {};
    }

    Eigen::Vector4d update(const SlipObserver::Result& slip, const Eigen::Vector4d& torque) {
        if (!slip.gyro_valid) {
            reset();
            return ratio_;
        }
        if (slip.dt <= 0.0)
            return ratio_;

        // Project the short-window innovation onto each driven direction. When the window
        // is not ready, the gyro alone can distinguish only the two diagonals.
        const double x = slip.translation_valid ? slip.translation.x() : 0.0;
        const double y = slip.translation_valid ? slip.translation.y() : 0.0;
        const Eigen::Vector4d projected =
            Eigen::Vector4d{x - y, x + y, -x + y, -x - y} / std::numbers::sqrt2;
        const double translation_speed = std::hypot(x, y);
        for (int i = 0; i < 4; ++i) {
            const double diagonal = slip.diagonal[i % 2];
            const double u = diagonal + projected[i];
            const bool driving_slip = torque[i] * u > 0.0;
            // A diagonal average and a translation estimate can cancel at the other wheel.
            const auto exceeds = [&](double rotation, double translation) {
                return (std::abs(diagonal) > rotation || translation_speed > translation)
                    && std::abs(u) > std::min(rotation, translation / std::numbers::sqrt2);
            };
            auto& state = states_[i];
            const bool high = driving_slip
                           && exceeds(config_.rotation_slip_enter, config_.translation_slip_enter);
            const bool low = !driving_slip
                          || !exceeds(config_.rotation_slip_exit, config_.translation_slip_exit);
            if (!state.slipping) {
                state.confirm_ms = high ? state.confirm_ms + slip.dt * 1000 : 0.0;
                if (state.confirm_ms >= config_.confirm_time_ms)
                    state.slipping = true;
            }
            if (low) {
                state.slipping = false;
                state.confirm_ms = 0.0;
                state.stable_ms += slip.dt * 1000;
            } else {
                state.stable_ms = 0.0;
            }
            if (state.slipping)
                ratio_[i] = std::max(
                    config_.min_traction_ratio, ratio_[i] - config_.decrease_rate * slip.dt);
            else if (state.stable_ms >= config_.recovery_time_ms)
                ratio_[i] = std::min(1.0, ratio_[i] + config_.recovery_rate * slip.dt);
        }
        return ratio_;
    }

private:
    struct State {
        double confirm_ms = 0.0;
        double stable_ms = 0.0;
        bool slipping = false;
    };

    const Config config_;
    std::array<State, 4> states_{};
    Eigen::Vector4d ratio_ = Eigen::Vector4d::Ones();
};

// Wheel order is LF, LB, RB, RF. Demand is translation magnitude and signed yaw torque.
Eigen::Vector4d allocate_wheel_torques(
    const Eigen::Vector4d& velocities, const Eigen::Vector2d& demand, const Eigen::Vector2d& lambda,
    const Eigen::Vector4d& pid, const Eigen::Vector4d& limits, double power_limit) {
    constexpr double k1 = 2.958580e+00, k2 = 3.082190e-03, no_load_power = 2.7;
    constexpr double epsilon = 1e-8;

    // Boost mode can request unlimited power. Keep the QCP finite using the box upper bound.
    const double losses = k2 * velocities.squaredNorm() - no_load_power;
    const double power_bound = k1 * limits.squaredNorm() + velocities.cwiseAbs().dot(limits);
    const double budget = std::min(power_limit - losses, power_bound);
    auto excess = [&](const Eigen::Vector4d& torque) {
        return k1 * torque.squaredNorm() + velocities.dot(torque) - budget;
    };
    auto feasible = [&](const Eigen::Vector4d& torque) {
        return torque.allFinite() && (torque.cwiseAbs() - limits).maxCoeff() <= epsilon
            && excess(torque) <= epsilon;
    };

    // Find the largest feasible step along a ray. Scaling the entire PID vector preserves
    // the wheel-speed correction's null space. This also covers one-dimensional commands.
    auto along_ray = [&](const Eigen::Vector4d& start, Eigen::Vector4d step) {
        double scale = 1.0;
        for (int i = 0; i < 4; ++i) {
            if (step[i] > 0.0)
                scale = std::min(scale, (limits[i] - start[i]) / step[i]);
            else if (step[i] < 0.0)
                scale = std::min(scale, (-limits[i] - start[i]) / step[i]);
        }
        step *= std::max(0.0, scale);
        const double a = k1 * step.squaredNorm();
        const double b = (velocities + 2 * k1 * start).dot(step);
        const double c = excess(start);
        if (a > 0.0 && a + b + c > 0.0) {
            // If no root exists, try the minimum-power point and validate the final command.
            const double root = std::sqrt(std::max(0.0, b * b - 4 * a * c));
            const double fraction = b > 0.0 ? -2 * c / (b + root) : (root - b) / (2 * a);
            step *= std::clamp(fraction, 0.0, 1.0);
        }
        return (start + step).eval();
    };

    const Eigen::Vector4d bias = along_ray(Eigen::Vector4d::Zero(), pid);
    const Eigen::Vector4d translation{lambda.x(), lambda.y(), -lambda.x(), -lambda.y()};
    const Eigen::Vector4d requested = (translation * demand.x()).array() + demand.y();
    if (feasible(bias + requested))
        return bias + requested;

    if (demand.x() > 0.0 && demand.y() != 0.0) {
        const double sign = std::copysign(1.0, demand.y());
        std::vector<QcpSolver::HalfPlaneConstraint> planes;
        planes.reserve(9);
        planes.push_back({0.0, -1.0, 0.0}); // Never reverse the requested yaw.
        for (int i = 0; i < 4; ++i) {
            planes.push_back({translation[i], sign, limits[i] - bias[i]});
            planes.push_back({-translation[i], -sign, limits[i] + bias[i]});
        }
        const Eigen::Vector4d gradient = velocities + 2 * k1 * bias;
        const Eigen::Vector2d result = QcpSolver::solve(
            {1.0, 1.0}, {demand.x(), std::abs(demand.y())}, planes,
            {k1 * translation.squaredNorm(), 0.0, 4 * k1, translation.dot(gradient),
             sign * gradient.sum(), excess(bias)});
        const Eigen::Vector4d torque =
            (bias + result.x() * translation).array() + sign * result.y();
        if (result.allFinite() && result.minCoeff() >= -epsilon
            && (result - demand.cwiseAbs()).maxCoeff() <= epsilon && feasible(torque))
            return torque;
    }

    // Clipping can collapse the polygon to a line or point. Preserve the requested ratio.
    const Eigen::Vector4d fallback = along_ray(bias, requested);
    return feasible(fallback) ? fallback : Eigen::Vector4d::Zero();
}

} // namespace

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
        if (std::isnan(chassis_control_velocity_->vector[0])) {
            reset_all_controls();
            return;
        }

        Eigen::Vector4d ratio = Eigen::Vector4d::Ones();
        if (slip_enabled_) {
            Eigen::Vector4d feedback;
            for (int i = 0; i < 4; ++i)
                feedback[i] = *wheels_[i].feedback;
            const auto slip = observer_.update(*imu_, velocities);
            ratio = traction_.update(slip, feedback);
            publish_slip(slip, ratio);
            if (observation_only_)
                ratio.setOnes();
        }
        limits = limits.cwiseMin(ratio * (friction_coefficient_ * mass_ * g_ * wheel_radius_ / 4));

        const auto chassis_velocity = omni_wheel_odometry(velocities, wheel_radius_, span_);
        const auto demand = calculate_chassis_control_torque(chassis_velocity);
        const auto pid = calculate_wheel_pid_torques(velocities, chassis_velocity);
        const auto commands = allocate_wheel_torques(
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
