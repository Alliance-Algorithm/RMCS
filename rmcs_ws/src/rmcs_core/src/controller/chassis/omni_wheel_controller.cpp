#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <numbers>
#include <optional>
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

// All wheel vectors follow this order. Opposite wheels are two indices apart.
constexpr std::array kWheelNames = {"left_front", "left_back", "right_back", "right_front"};
constexpr int kWheelCount = kWheelNames.size();
constexpr double kGravity = 9.81;
constexpr double kWheelRadius = 0.07;
constexpr double kChassisRadiusX = 0.2, kChassisRadiusY = 0.2;
constexpr double kSpan = kChassisRadiusX + kChassisRadiusY;

// Wheel odometry stays independent of the IMU. The third component is yaw rate.
Eigen::Vector3d calculate_chassis_velocity(const Eigen::Vector4d& wheel_velocities) {
    const auto& [lf, lb, rb, rf] = wheel_velocities;
    return (-std::numbers::sqrt2 * kWheelRadius / kWheelCount)
         * Eigen::Vector3d{-lf - lb + rb + rf, lf - lb - rb + rf, wheel_velocities.sum() / kSpan};
}

// Unscaled translation terms in the inverse kinematics, before applying the motor sign.
Eigen::Vector4d project_translation(double x, double y) { return {-x + y, -x - y, x - y, x + y}; }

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

    explicit SlipObserver(const Config& config)
        : config_(config) {
        if (!(config.window_ms >= 10 && config.window_ms <= 200))
            throw std::invalid_argument("Slip observer window must be between 10 and 200 ms");
    }

    void reset() {
        window_.clear();
        filtered_world_slip_.setZero();
        result_ = {};
    }

    Result update(
        const rmcs_msgs::ChassisImuSample& imu, const Eigen::Vector4d& wheel_velocities,
        const Eigen::Vector3d& chassis_velocity) {
        const double offset = seconds(imu.accel_timestamp - imu.gyro_timestamp);
        if (invalid_sample(imu, offset)) {
            reset();
            return result_;
        }

        const auto* last = window_.peek_back();
        result_.dt = 0.0;
        if (last) {
            const auto accel_dt = imu.accel_timestamp - last->accel_stamp;
            const auto gyro_dt = imu.gyro_timestamp - last->gyro_stamp;
            if (invalid_interval(accel_dt) || invalid_interval(gyro_dt)) {
                reset();
                return result_;
            }
            // A repeated sample must not advance the traction timers.
            if (accel_dt == accel_dt.zero() || gyro_dt == gyro_dt.zero())
                return result_;
            result_.dt = seconds(accel_dt);
        }

        const Eigen::Vector3d gyro = imu.gyro_body - config_.gyro_bias;
        update_diagonal(wheel_velocities, gyro.z());

        // Align the gyro attitude to the accelerometer timestamp.
        Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
        rotation.vec() = 0.5 * offset * gyro;
        const Eigen::Quaterniond body_to_world = (imu.orientation * rotation).normalized();

        auto frame = make_frame(imu, chassis_velocity, gyro, body_to_world);
        if (last)
            frame.integral = last->integral + 0.5 * result_.dt * (last->accel + frame.accel);
        if (!window_.push_back(std::move(frame))) {
            reset();
            return result_;
        }
        update_translation(body_to_world);
        return result_;
    }

private:
    struct Frame {
        BoardTime accel_stamp, gyro_stamp;
        Eigen::Vector2d velocity;
        Eigen::Vector2d accel;
        Eigen::Vector2d integral = Eigen::Vector2d::Zero(); // Integrated acceleration, m/s
    };

    static double seconds(auto duration) { return std::chrono::duration<double>(duration).count(); }

    static bool invalid_sample(const rmcs_msgs::ChassisImuSample& imu, double offset) {
        // Reject measurements within 2% of either sensor's full scale.
        constexpr double gyro_limit = 0.98 * 2000 * std::numbers::pi / 180;
        constexpr double accel_limit = 0.98 * 6 * kGravity;
        return !imu.gyro_valid || !imu.accel_valid || std::abs(offset) > 0.005
            || !(std::abs(imu.orientation.squaredNorm() - 1.0) < 0.01)
            || imu.gyro_body.cwiseAbs().maxCoeff() >= gyro_limit
            || imu.accel_body.cwiseAbs().maxCoeff() >= accel_limit;
    }

    static bool invalid_interval(BoardTime::duration dt) {
        return dt < dt.zero() || dt > std::chrono::milliseconds{10};
    }

    static double filter_gain(double dt, double hz) {
        return dt == 0.0 ? 1.0 : -std::expm1(-2.0 * std::numbers::pi * hz * dt);
    }

    void update_diagonal(const Eigen::Vector4d& wheel_velocities, double yaw_rate) {
        // Averaging opposite wheels cancels translation. Remove the yaw measured by the gyro.
        const auto& [lf, lb, rb, rf] = wheel_velocities;
        const Eigen::Vector2d diagonal =
            (kWheelRadius / 2.0) * Eigen::Vector2d{lf + rb, lb + rf}
            + Eigen::Vector2d::Constant(kSpan / std::numbers::sqrt2 * yaw_rate);
        const double gain = filter_gain(result_.dt, config_.gyro_filter_cutoff);
        result_.diagonal += gain * (diagonal - result_.diagonal);
        result_.gyro_valid = true;
    }

    Frame make_frame(
        const rmcs_msgs::ChassisImuSample& imu, const Eigen::Vector3d& chassis_velocity,
        const Eigen::Vector3d& gyro, const Eigen::Quaterniond& body_to_world) const {
        // Compare both measurements at the IMU position in world axes. This accounts for
        // tangential and centripetal acceleration without differentiating the gyro.
        const Eigen::Vector3d center_velocity{chassis_velocity.x(), chassis_velocity.y(), 0.0};
        const Eigen::Vector3d velocity =
            body_to_world * (center_velocity + gyro.cross(config_.imu_position));
        const Eigen::Vector3d accel = body_to_world * (imu.accel_body - config_.accel_bias)
                                    - kGravity * Eigen::Vector3d::UnitZ();
        return {imu.accel_timestamp, imu.gyro_timestamp, velocity.head<2>(), accel.head<2>()};
    }

    void update_translation(const Eigen::Quaterniond& body_to_world) {
        auto frames = window_.readable_view();
        const auto& current = frames.back();
        const auto window = std::chrono::duration<double, std::milli>{config_.window_ms};
        const auto start =
            current.accel_stamp - std::chrono::duration_cast<BoardTime::duration>(window);

        // Keep the two samples bracketing the start of the observation window.
        while (frames.size() > 2 && frames[1].accel_stamp <= start) {
            window_.pop_front([](const Frame&) noexcept {});
            frames = window_.readable_view();
        }
        if (frames.size() < 2 || frames.front().accel_stamp > start)
            return;

        // Slip changes by the difference between wheel and IMU velocity changes.
        const auto& before = frames.front();
        const auto& after = frames[1];
        const double fraction =
            seconds(start - before.accel_stamp) / seconds(after.accel_stamp - before.accel_stamp);
        const Eigen::Vector2d residual_change =
            (after.velocity - before.velocity) - (after.integral - before.integral);
        const Eigen::Vector2d slip_change = (current.velocity - current.integral)
                                          - (before.velocity - before.integral)
                                          - fraction * residual_change;

        // Filter the difference so wheel and IMU measurements have the same phase delay.
        const double gain =
            result_.translation_valid ? filter_gain(result_.dt, config_.accel_filter_cutoff) : 1.0;
        filtered_world_slip_ += gain * (slip_change - filtered_world_slip_);
        const Eigen::Vector3d world_slip{filtered_world_slip_.x(), filtered_world_slip_.y(), 0.0};
        result_.translation = (body_to_world.conjugate() * world_slip).head<2>();
        result_.translation_valid = true;
    }

    const Config config_;
    Result result_;
    Eigen::Vector2d filtered_world_slip_ = Eigen::Vector2d::Zero();
    rmcs_utility::RingBuffer<Frame> window_{256}; // 200 ms at 1 kHz plus interpolation samples
};

class TractionController {
public:
    struct Config {
        double rotation_slip_enter = 0.15;        // Diagonal mean wheel speed error, m/s
        double rotation_slip_exit = 0.06;
        double translation_slip_enter = 0.12;     // Change in translation slip over the window, m/s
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

        // Until the window fills, only the diagonal averages are available.
        const double x = slip.translation_valid ? slip.translation.x() : 0.0;
        const double y = slip.translation_valid ? slip.translation.y() : 0.0;
        const Eigen::Vector4d projected = -project_translation(x, y) / std::numbers::sqrt2;
        const double translation_speed = std::hypot(x, y);
        for (int i = 0; i < kWheelCount; ++i) {
            const double diagonal = slip.diagonal[i % 2];
            const double wheel_slip = diagonal + projected[i];
            const bool driving_slip = torque[i] * wheel_slip > 0.0;

            // Check the combined slip too, since the two contributions can cancel at one wheel.
            const auto exceeds = [&](double rotation_limit, double translation_limit) {
                const bool slipping =
                    std::abs(diagonal) > rotation_limit || translation_speed > translation_limit;
                const double wheel_limit =
                    std::min(rotation_limit, translation_limit / std::numbers::sqrt2);
                return driving_slip && slipping && std::abs(wheel_slip) > wheel_limit;
            };
            const bool above_enter =
                exceeds(config_.rotation_slip_enter, config_.translation_slip_enter);
            const bool below_exit =
                !exceeds(config_.rotation_slip_exit, config_.translation_slip_exit);
            update_wheel(i, above_enter, below_exit, slip.dt);
        }
        return ratio_;
    }

private:
    struct WheelState {
        double confirm_ms = 0.0;
        double stable_ms = 0.0;
        bool slipping = false;
    };

    void update_wheel(int i, bool above_enter, bool below_exit, double dt) {
        auto& state = states_[i];
        const double dt_ms = dt * 1000;
        if (!state.slipping) {
            state.confirm_ms = above_enter ? state.confirm_ms + dt_ms : 0.0;
            state.slipping = state.confirm_ms >= config_.confirm_time_ms;
        }

        // Between thresholds, keep a confirmed slip active and reset the recovery timer.
        if (below_exit) {
            state.slipping = false;
            state.confirm_ms = 0.0;
            state.stable_ms += dt_ms;
        } else {
            state.stable_ms = 0.0;
        }

        auto& ratio = ratio_[i];
        if (state.slipping)
            ratio = std::max(config_.min_traction_ratio, ratio - config_.decrease_rate * dt);
        else if (state.stable_ms >= config_.recovery_time_ms)
            ratio = std::min(1.0, ratio + config_.recovery_rate * dt);
    }

    const Config config_;
    std::array<WheelState, kWheelCount> states_{};
    Eigen::Vector4d ratio_ = Eigen::Vector4d::Ones();
};

struct ChassisTorque {
    double translation; // Magnitude along the requested direction
    double yaw;         // Signed torque common to all wheels
    Eigen::Vector4d translation_weights;
};

class WheelTorqueAllocator {
public:
    WheelTorqueAllocator(
        const Eigen::Vector4d& velocities, const Eigen::Vector4d& limits, double power_limit)
        : velocities_(velocities)
        , limits_(limits) {
        // Boost mode allows unlimited power. The motor limits give the solver a finite bound.
        const double losses = k2_ * velocities.squaredNorm() - no_load_power_;
        const double power_bound = k1_ * limits.squaredNorm() + velocities.cwiseAbs().dot(limits);
        power_budget_ = std::min(power_limit - losses, power_bound);
    }

    Eigen::Vector4d allocate(const ChassisTorque& demand, const Eigen::Vector4d& wheel_pid) const {
        // Scale the whole PID correction to preserve its zero net chassis torque.
        const auto bias = limit_along_ray(Eigen::Vector4d::Zero(), wheel_pid);
        const Eigen::Vector4d requested =
            (demand.translation_weights * demand.translation).array() + demand.yaw;
        if (feasible(bias + requested))
            return bias + requested;

        if (demand.translation > 0.0 && demand.yaw != 0.0) {
            if (auto torque = solve_combined(demand, bias))
                return *torque;
        }

        // Single-axis requests and degenerate feasible regions use proportional scaling.
        const auto fallback = limit_along_ray(bias, requested);
        return feasible(fallback) ? fallback : Eigen::Vector4d::Zero();
    }

private:
    double excess_power(const Eigen::Vector4d& torque) const {
        return k1_ * torque.squaredNorm() + velocities_.dot(torque) - power_budget_;
    }

    bool feasible(const Eigen::Vector4d& torque) const {
        return torque.allFinite() && (torque.cwiseAbs() - limits_).maxCoeff() <= epsilon_
            && excess_power(torque) <= epsilon_;
    }

    Eigen::Vector4d limit_along_ray(const Eigen::Vector4d& start, Eigen::Vector4d step) const {
        double scale = 1.0;
        for (int i = 0; i < kWheelCount; ++i) {
            if (step[i] > 0.0)
                scale = std::min(scale, (limits_[i] - start[i]) / step[i]);
            else if (step[i] < 0.0)
                scale = std::min(scale, (-limits_[i] - start[i]) / step[i]);
        }
        step *= std::max(0.0, scale);

        // Excess power at start + t * step is a*t² + b*t + c.
        const double a = k1_ * step.squaredNorm();
        const double b = (velocities_ + 2 * k1_ * start).dot(step);
        const double c = excess_power(start);
        if (a > 0.0 && a + b + c > 0.0) {
            // If no root exists, try the minimum-power point and validate the final command.
            const double root = std::sqrt(std::max(0.0, b * b - 4 * a * c));
            const double fraction = b > 0.0 ? -2 * c / (b + root) : (root - b) / (2 * a);
            step *= std::clamp(fraction, 0.0, 1.0);
        }
        return start + step;
    }

    std::optional<Eigen::Vector4d>
        solve_combined(const ChassisTorque& demand, const Eigen::Vector4d& bias) const {
        // Solve for nonnegative translation and yaw magnitudes, preserving the yaw direction.
        const double yaw_sign = std::copysign(1.0, demand.yaw);
        const auto& weights = demand.translation_weights;
        std::vector<QcpSolver::HalfPlaneConstraint> planes;
        planes.reserve(1 + 2 * kWheelCount);
        planes.push_back({0.0, -1.0, 0.0});
        for (int i = 0; i < kWheelCount; ++i) {
            planes.push_back({weights[i], yaw_sign, limits_[i] - bias[i]});
            planes.push_back({-weights[i], -yaw_sign, limits_[i] + bias[i]});
        }

        // Substitute torque = bias + x * weights + y * yaw_sign into the power model.
        // Opposite wheels have opposite weights, so the xy term vanishes.
        const Eigen::Vector4d gradient = velocities_ + 2 * k1_ * bias;
        const QcpSolver::QuadraticConstraint power_constraint{
            .a = k1_ * weights.squaredNorm(),
            .b = 0.0,
            .c = kWheelCount * k1_,
            .d = weights.dot(gradient),
            .e = yaw_sign * gradient.sum(),
            .f = excess_power(bias),
        };
        const Eigen::Vector2d maximum{demand.translation, std::abs(demand.yaw)};
        const auto result =
            QcpSolver::solve({1.0, 1.0}, {maximum.x(), maximum.y()}, planes, power_constraint);
        Eigen::Vector4d torque = (bias + result.x() * weights).array() + yaw_sign * result.y();
        if (result.allFinite() && result.minCoeff() >= -epsilon_
            && (result - maximum).maxCoeff() <= epsilon_ && feasible(torque))
            return torque;
        return std::nullopt;
    }

    static constexpr double k1_ = 2.958580e+00, k2_ = 3.082190e-03, no_load_power_ = 2.7;
    static constexpr double epsilon_ = 1e-8;

    const Eigen::Vector4d velocities_;
    const Eigen::Vector4d limits_;
    double power_budget_;
};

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
        , observer_(observer_config())
        , traction_(traction_config())
        , translational_velocity_pid_calculator_(10.0, 0.0, 0.0)
        , angular_velocity_pid_calculator_(5.0, 0.0, 0.0)
        , wheel_velocity_pid_(0.8, 0.0, 0.0) {
        register_input("/chassis/control_velocity", chassis_control_velocity_);
        register_input("/chassis/control_power_limit", power_limit_);
        register_input("/chassis/imu/sample", imu_, false);
        for (int i = 0; i < kWheelCount; ++i) {
            const std::string prefix = std::string{"/chassis/"} + kWheelNames[i] + "_wheel/";
            auto& wheel = wheels_[i];
            register_input(prefix + "velocity", wheel.velocity);
            register_input(prefix + "torque", wheel.feedback, false);
            // Older providers only expose the common limit through the left-front motor.
            register_input(prefix + "max_torque", wheel.max_torque, i == 0);
            register_output(prefix + "control_torque", wheel.command, 0.0);
        }
    }

    void before_updating() override {
        if (!slip_enabled_)
            return;
        const bool feedback_ready =
            std::ranges::all_of(wheels_, [](const Wheel& wheel) { return wheel.feedback.ready(); });
        if (!imu_.ready() || !feedback_ready) {
            RCLCPP_WARN(
                get_logger(),
                "Missing chassis IMU or wheel torque feedback. Using fixed traction limits.");
            slip_enabled_ = false;
        }
    }

    void update() override {
        if (std::isnan(chassis_control_velocity_->vector[0])) {
            reset_all_controls();
            return;
        }

        Eigen::Vector4d wheel_velocities;
        for (int i = 0; i < kWheelCount; ++i)
            wheel_velocities[i] = *wheels_[i].velocity;

        const auto chassis_velocity = calculate_chassis_velocity(wheel_velocities);
        const auto limits = calculate_torque_limits(wheel_velocities, chassis_velocity);
        const auto demand = calculate_chassis_control_torque(chassis_velocity);
        const auto wheel_pid = calculate_wheel_pid_torques(wheel_velocities, chassis_velocity);

        const WheelTorqueAllocator allocator(wheel_velocities, limits, *power_limit_);
        const auto commands = allocator.allocate(demand, wheel_pid);
        for (int i = 0; i < kWheelCount; ++i)
            *wheels_[i].command = commands[i];
    }

private:
    struct Wheel {
        InputInterface<double> velocity, feedback, max_torque;
        OutputInterface<double> command;
    };

    Eigen::Vector3d vector_parameter(const std::string& name) const {
        const auto values = get_parameter_or(name, std::vector<double>{0., 0., 0.});
        if (values.size() != 3)
            throw std::invalid_argument(name + " requires three components");
        return {values[0], values[1], values[2]};
    }

    SlipObserver::Config observer_config() const {
        SlipObserver::Config config;
        config.imu_position = vector_parameter("slip_observer.imu_position");
        config.gyro_bias = vector_parameter("slip_observer.gyro_bias");
        config.accel_bias = vector_parameter("slip_observer.accel_bias");
        get_parameter("slip_observer.window_ms", config.window_ms);
        get_parameter("slip_observer.gyro_filter_cutoff", config.gyro_filter_cutoff);
        get_parameter("slip_observer.accel_filter_cutoff", config.accel_filter_cutoff);
        return config;
    }

    TractionController::Config traction_config() const {
        TractionController::Config config;
        get_parameter("slip_observer.rotation_slip_enter", config.rotation_slip_enter);
        get_parameter("slip_observer.rotation_slip_exit", config.rotation_slip_exit);
        get_parameter("slip_observer.translation_slip_enter", config.translation_slip_enter);
        get_parameter("slip_observer.translation_slip_exit", config.translation_slip_exit);
        get_parameter("slip_observer.confirm_time_ms", config.confirm_time_ms);
        get_parameter("slip_observer.recovery_time_ms", config.recovery_time_ms);
        get_parameter("slip_observer.min_traction_ratio", config.min_traction_ratio);
        get_parameter("slip_observer.decrease_rate", config.decrease_rate);
        get_parameter("slip_observer.recovery_rate", config.recovery_rate);
        return config;
    }

    void reset_all_controls() {
        for (auto& wheel : wheels_)
            *wheel.command = 0.0;
        observer_.reset();
        traction_.reset();
        translational_velocity_pid_calculator_.reset();
        angular_velocity_pid_calculator_.reset();
        wheel_velocity_pid_.reset();
    }

    Eigen::Vector4d calculate_torque_limits(
        const Eigen::Vector4d& wheel_velocities, const Eigen::Vector3d& chassis_velocity) {
        Eigen::Vector4d motor_limits;
        for (int i = 0; i < kWheelCount; ++i) {
            const auto& limit = wheels_[i].max_torque;
            motor_limits[i] = limit.ready() ? *limit : *wheels_.front().max_torque;
        }

        Eigen::Vector4d ratio = Eigen::Vector4d::Ones();
        if (slip_enabled_) {
            Eigen::Vector4d feedback;
            for (int i = 0; i < kWheelCount; ++i)
                feedback[i] = *wheels_[i].feedback;
            const auto slip = observer_.update(*imu_, wheel_velocities, chassis_velocity);
            ratio = traction_.update(slip, feedback);
            if (observation_only_)
                ratio.setOnes();
        }

        constexpr double friction_limit =
            friction_coefficient_ * mass_ * kGravity * kWheelRadius / kWheelCount;
        return motor_limits.cwiseMin(ratio * friction_limit);
    }

    ChassisTorque calculate_chassis_control_torque(const Eigen::Vector3d& chassis_velocity) {
        const Eigen::Vector3d error = chassis_control_velocity_->vector - chassis_velocity;
        constexpr double torque_scale = -std::numbers::sqrt2 / kWheelCount * kWheelRadius;
        const Eigen::Vector2d translation =
            torque_scale * mass_ * translational_velocity_pid_calculator_.update(error.head<2>());
        const double yaw = torque_scale * (moment_of_inertia_ / kSpan)
                         * angular_velocity_pid_calculator_.update(error.z());

        const double magnitude = translation.norm();
        Eigen::Vector2d direction = Eigen::Vector2d::UnitX();
        if (magnitude > 0.0)
            direction = translation / magnitude;
        return {magnitude, yaw, project_translation(direction.x(), direction.y())};
    }

    Eigen::Vector4d calculate_wheel_pid_torques(
        const Eigen::Vector4d& wheel_velocities, const Eigen::Vector3d& chassis_velocity) {
        const auto& [x, y, yaw_rate] = chassis_velocity;
        Eigen::Vector4d expected = project_translation(x, y).array() + kSpan * yaw_rate;
        expected *= -1 / (std::numbers::sqrt2 * kWheelRadius);
        return wheel_velocity_pid_.update(expected - wheel_velocities);
    }

    static constexpr double mass_ = 22.0;
    static constexpr double moment_of_inertia_ = 4.08;
    static constexpr double friction_coefficient_ = 0.6;

    std::array<Wheel, kWheelCount> wheels_;
    InputInterface<rmcs_description::BaseLink::DirectionVector> chassis_control_velocity_;
    InputInterface<double> power_limit_;
    InputInterface<rmcs_msgs::ChassisImuSample> imu_;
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
