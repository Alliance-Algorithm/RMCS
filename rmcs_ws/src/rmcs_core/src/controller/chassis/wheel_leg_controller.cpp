#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>

#include <eigen3/Eigen/Geometry>
#include <rclcpp/node.hpp>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/chassis_mode.hpp>
#include <rmcs_msgs/wheel_leg_rl_state.hpp>
#include <rmcs_utility/rclcpp/node_mixin.hpp>

#include "wheel_leg/air_tuck.hpp"
#include "wheel_leg/joint_control.hpp"
#include "wheel_leg/jump.hpp"
#include "wheel_leg/recovery.hpp"
#include "wheel_leg/recovery_yaw.hpp"
#include "wheel_leg/step_up.hpp"
#include "wheel_leg/support_observer.hpp"

namespace rmcs_core::controller::chassis {

class WheelLegController
    : public rmcs_executor::Component
    , public rclcpp::Node
    , public rmcs_utility::NodeMixin {
public:
    WheelLegController()
        : Node{get_component_name(), node::options()}
        , leg_pd_(read_leg_pd())
        , jump_leg_pd_(read_jump_leg_pd(leg_pd_))
        , jump_pd_ramp_up_s_(node::param_or("jump_pd_ramp_up_s", 0.10))
        , jump_pd_ramp_down_s_(node::param_or("jump_pd_ramp_down_s", 0.20))
        , jump_(
              get_parameter("jump_apex").as_double(),
              node::param_or("jump_request_duration", wheel_leg::jump_policy::kRequestDuration),
              node::param_or("jump_min_apex", wheel_leg::jump_policy::kMinimumApex),
              node::param_or("jump_max_apex", wheel_leg::jump_policy::kMaximumApex))
        , air_tuck_(wheel_leg::AirTuck::Config{
              .enabled = node::param_or("jump_air_tuck_enabled", false),
              .fraction = node::param_or("jump_air_tuck_fraction", 1.0),
              .pitch_gain = node::param_or("jump_air_pitch_gain", 1.20),
              .pitch_rate_gain_s = node::param_or("jump_air_pitch_rate_gain_s", 0.032),
              .pitch_limit_rad = node::param_or("jump_air_pitch_limit_rad", 0.14)})
        , step_up_(wheel_leg::StepUpController::Config{
              .enabled = node::param_or("step_up_enabled", false),
              .step_h_m = node::param_or("step_up_height_m", 0.20),
              .gas_ff_gain = node::param_or("step_up_gas_ff_gain", 0.95),
              .min_trigger_speed = node::param_or("step_up_min_trigger_speed", 0.65),
              .impact_pitch_deg = node::param_or("step_up_impact_pitch_deg", 11.0),
              .impact_wheel_lag_m = node::param_or("step_up_impact_wheel_lag_m", 0.075),
              .impact_wheel_lag_pitch_deg =
                  node::param_or("step_up_impact_wheel_lag_pitch_deg", 6.0),
              .impact_stall_vx = node::param_or("step_up_impact_stall_vx", 0.40),
              .push_torque_cap = node::param_or("step_up_push_torque_cap", 1.2),
              .push_duration_s = node::param_or("step_up_push_duration_s", 0.14),
              .l_up_timeout_s = node::param_or("step_up_l_up_timeout_s", 0.32),
              .l_across_timeout_s = node::param_or("step_up_l_across_timeout_s", 0.85),
              .settle_timeout_s = node::param_or("step_up_settle_timeout_s", 0.90),
              .settle_yaw_kp = node::param_or("step_up_settle_yaw_kp", 12.0),
              .leg_kp = node::param_or("step_up_leg_kp", 120.0),
              .leg_kd = node::param_or("step_up_leg_kd", 2.5),
              .leg_torque_limit = node::param_or("step_up_leg_torque_limit", 30.0),
              .max_delta_rad = node::param_or("step_up_max_delta_rad", 1.32),
              .fold_rate_rad_s = node::param_or("step_up_fold_rate_rad_s", 4.0),
              .swing_rate_rad_s = node::param_or("step_up_swing_rate_rad_s", 3.0)})
        , recovery_config_(
              node::param_or("recovery_use_policy_leg_pd", false)
                  ? wheel_leg::make_recovery_config(leg_pd_.kp, leg_pd_.kd)
                  : wheel_leg::make_recovery_config()) {
        moving_jump_vx_max_ =
            node::param_or("moving_jump_vx_max", wheel_leg::jump_policy::kMovingVxMax);
        policy_yaw_limit_ = node::param_or("policy_yaw_limit", wheel_leg::jump_policy::kYawLimit);
        jump_vx_rate_ = node::param_or("jump_vx_rate", 2.);
        jump_requests_enabled_ = node::param_or("jump_requests_enabled", true);
        jump_exit_on_landing_ = node::param_or("jump_exit_on_landing", false);
        jump_landing_settle_s_ = node::param_or("jump_landing_settle_s", 0.18);
        if (!std::isfinite(jump_landing_settle_s_) || jump_landing_settle_s_ < 0.)
            throw std::invalid_argument("Jump landing settle time must be finite and non-negative");
        if (!std::isfinite(jump_vx_rate_) || jump_vx_rate_ <= 0.)
            throw std::invalid_argument("Jump velocity rate must be finite and positive");
        if (!std::isfinite(jump_pd_ramp_up_s_) || jump_pd_ramp_up_s_ <= 0.
            || !std::isfinite(jump_pd_ramp_down_s_) || jump_pd_ramp_down_s_ <= 0.)
            throw std::invalid_argument("Jump PD ramp durations must be finite and positive");
        if (!std::isfinite(moving_jump_vx_max_) || moving_jump_vx_max_ < 0.
            || moving_jump_vx_max_ > wheel_leg::jump_policy::kForwardLimit)
            throw std::invalid_argument("Moving jump speed limit is outside the policy limits");
        if (!std::isfinite(policy_yaw_limit_) || policy_yaw_limit_ <= 0.)
            throw std::invalid_argument("Policy yaw limit must be finite and positive");
        register_input("/wheel_leg/state/position", position_);
        register_input("/wheel_leg/state/velocity", velocity_);
        register_input("/wheel_leg/state/gravity", gravity_);
        register_input("/wheel_leg/imu/angular_velocity", gyro_);
        register_input("/wheel_leg/imu/acceleration", acceleration_);
        register_input("/gimbal/yaw/angle", recovery_yaw_);
        register_input("/wheel_leg/control_ready", control_ready_);
        register_input("/chassis/control_enable", control_enable_);
        register_input("/chassis/control_velocity", control_velocity_);
        register_input("/chassis/control_height", control_height_);
        register_input("/chassis/control_mode", control_mode_);
        register_input("/chassis/reset_count", reset_count_);
        register_input("/chassis/jump/request_count", jump_request_count_);
        register_input("/predefined/update_count", update_count_);
        register_input("/predefined/update_rate", update_rate_);
        register_input("/predefined/timestamp", timestamp_);
        register_input("/wheel_leg/rl/valid", policy_valid_);
        register_input("/wheel_leg/rl/healthy", healthy_);
        register_input("/wheel_leg/rl/action_seq", action_sequence_);
        register_input("/wheel_leg/rl/policy_rate", policy_rate_);
        register_input("/wheel_leg/rl/action_target", action_target_);
        for (std::size_t i = 0; i < wheel_leg::kJointNames.size(); ++i) {
            const auto name = std::string{wheel_leg::kJointNames[i]};
            register_input("/wheel_leg/rl/raw/" + name + "/raw", raw_action_[i]);
            register_output(
                "/wheel_leg/" + name + "/control_torque", torque_[i],
                std::numeric_limits<double>::quiet_NaN());
        }

        register_output("/wheel_leg/rl/input/enable", policy_enable_, false);
        register_output("/wheel_leg/rl/input/command", policy_command_, Eigen::Vector3d::Zero());
        register_output(
            "/wheel_leg/rl/input/height", policy_height_, wheel_leg::jump_policy::kStandingHeight);
        register_output("/wheel_leg/air_tuck/phase", tuck_phase_, int{});
        register_output("/wheel_leg/air_tuck/exit_reason", tuck_exit_reason_, int{});
        register_output("/wheel_leg/air_tuck/confirmed", tuck_confirmed_, bool{});
        register_output("/wheel_leg/air_tuck/unload_start", tuck_unload_start_, double{});
        register_output("/wheel_leg/air_tuck/confirmed_at", tuck_confirmed_at_, double{});
        register_output("/wheel_leg/air_tuck/air_elapsed", tuck_air_elapsed_, double{});
        register_output("/wheel_leg/air_tuck/flight_estimate", tuck_flight_estimate_, double{});
        register_output("/wheel_leg/air_tuck/remaining", tuck_remaining_, double{});
        register_output("/wheel_leg/air_tuck/entry", tuck_entry_, double{});
        register_output("/wheel_leg/air_tuck/tuck_weight", tuck_weight_, double{});
        register_output("/wheel_leg/air_tuck/release_progress", tuck_release_progress_, double{});
        register_output("/wheel_leg/air_tuck/pitch_correction", tuck_pitch_correction_, double{});
        register_output(
            "/wheel_leg/air_tuck/spring_torque", tuck_spring_torque_, std::array<double, 2>{});
        register_output(
            "/wheel_leg/air_tuck/brake_torque", tuck_brake_torque_, std::array<double, 2>{});
        register_output(
            "/wheel_leg/air_tuck/limit_guard", tuck_limit_guard_, std::array<double, 2>{});
        register_output("/wheel_leg/jump/active", jump_active_, false);
        register_output("/wheel_leg/jump/apex", jump_apex_, jump_.apex());
        register_output("/wheel_leg/jump/elapsed", jump_elapsed_, 0.);
        register_output("/wheel_leg/rl/applied_action", applied_action_, wheel_leg::JointVector{});
        register_output("/wheel_leg/rl/action_applied", action_applied_, false);
        register_output("/wheel_leg/rl/state", state_, static_cast<int>(State::kIdle));
        register_output("/wheel_leg/recovery/phase", recovery_phase_, 0);
        register_output("/wheel_leg/recovery/fault", recovery_fault_, 0);
        register_output("/wheel_leg/recovery/capture_blockers", recovery_blockers_, 0);
        register_output("/wheel_leg/recovery/capture_ready", recovery_capture_ready_, false);
        register_output("/wheel_leg/recovery/yaw_align_active", recovery_yaw_active_, false);
        register_output("/wheel_leg/recovery/direction_reversals", recovery_reversals_, 0);
        register_output("/wheel_leg/recovery/rotation_direction", recovery_direction_, 0.);
        register_output("/wheel_leg/step_up/active", step_up_active_, false);
        register_output("/wheel_leg/step_up/phase", step_up_phase_, 0);
    }

    void before_updating() override {
        if (*update_rate_ != 1000. || *policy_rate_ != 50.)
            throw std::invalid_argument(
                "Wheel-leg recovery requires a 1000 Hz executor and 50 Hz policy");
        if (moving_jump_vx_max_ > 2.0 || jump_vx_rate_ != 2.0)
            throw std::runtime_error(
                "Compiled control parameters do not match the wheel-leg policy");
    }

    void update() override {
        if (*reset_count_ != last_reset_count_) {
            last_reset_count_ = *reset_count_;
            reset();
            fault_ = false;
        }
        const bool jump_requested = *jump_request_count_ != last_jump_request_count_;
        last_jump_request_count_ = *jump_request_count_;
        if (!*control_enable_ || fault_) {
            if (*state_ != static_cast<int>(State::kIdle))
                reset();
            return;
        }
        if (!update_state())
            return;
        update_jump(
            jump_requests_enabled_ && jump_requested
            && *state_ == static_cast<int>(State::kRunning));
        update_command();
        if (fault_)
            return;
        bool new_action = false;
        if (!update_action(&new_action))
            return;
        if (*state_ == static_cast<int>(State::kRunning) && recovery_started_
            && !step_up_.active() && -gravity_->z() < std::cos(std::numbers::pi / 4.)) {
            *recovery_fault_ = 5;
            fail("self-righting lost upright after RL takeover");
            return;
        }
        const bool pd_due = !last_pd_tick_ || *update_count_ - *last_pd_tick_ >= kPdDivisor;
        if (*state_ == static_cast<int>(State::kRecovering)) {
            if (pd_due)
                update_recovery();
        } else if (*state_ == static_cast<int>(State::kRunning) && step_up_.active()) {
            if (pd_due)
                update_step_up();
            return;
        } else if (*state_ == static_cast<int>(State::kRunning) && pd_due && update_step_up()) {
            return;
        } else if (have_target_ && (pd_due || new_action)) {
            update_torque();
        }
        if (jump_.active())
            publish_tuck(air_tuck_.trace());
    }

private:
    struct LegPd {
        wheel_leg::LegVector kp, kd;
    };

    LegPd read_leg_pd() {
        const double hip_kp = node::param_or("hip_kp", wheel_leg::jump_policy::kLegKp);
        const double hip_kd = node::param_or("hip_kd", wheel_leg::jump_policy::kLegKd);
        const double knee_kp = node::param_or("knee_kp", wheel_leg::jump_policy::kLegKp);
        const double knee_kd = node::param_or("knee_kd", wheel_leg::jump_policy::kLegKd);
        if (!std::isfinite(hip_kp) || hip_kp <= 0. || !std::isfinite(knee_kp) || knee_kp <= 0.
            || !std::isfinite(hip_kd) || hip_kd < 0. || !std::isfinite(knee_kd) || knee_kd < 0.)
            throw std::invalid_argument("Leg PD requires finite Kp > 0 and Kd >= 0");
        return {{hip_kp, knee_kp, hip_kp, knee_kp}, {hip_kd, knee_kd, hip_kd, knee_kd}};
    }

    LegPd read_jump_leg_pd(const LegPd& base) {
        const double hip_kp = node::param_or("jump_hip_kp", base.kp[0]);
        const double hip_kd = node::param_or("jump_hip_kd", base.kd[0]);
        const double knee_kp = node::param_or("jump_knee_kp", base.kp[1]);
        const double knee_kd = node::param_or("jump_knee_kd", base.kd[1]);
        if (!std::isfinite(hip_kp) || hip_kp <= 0. || !std::isfinite(knee_kp) || knee_kp <= 0.
            || !std::isfinite(hip_kd) || hip_kd < 0. || !std::isfinite(knee_kd) || knee_kd < 0.)
            throw std::invalid_argument("Jump leg PD requires finite Kp > 0 and Kd >= 0");
        return {{hip_kp, knee_kp, hip_kp, knee_kp}, {hip_kd, knee_kd, hip_kd, knee_kd}};
    }

    using State = rmcs_msgs::WheelLegRlState;
    static constexpr std::size_t kPdDivisor = 5;
    static constexpr std::size_t kActionTimeoutTicks = 60;
    static constexpr std::size_t kDriveLossTicks = 100;

    void reset() {
        recovery_started_ = false;
        support_observer_.reset();
        recovery_.reset(wheel_leg::JointReferenceRecoveryVector6::Zero(), false);
        *recovery_phase_ = *recovery_fault_ = *recovery_blockers_ = 0;
        *recovery_capture_ready_ = false;
        *recovery_reversals_ = 0;
        *recovery_direction_ = 0.;
        *recovery_yaw_active_ = false;
        last_yaw_warning_.reset();
        reset_jump();
        step_up_.reset();
        step_up_height_override_active_ = false;
        *step_up_active_ = false;
        *step_up_phase_ = 0;
        jump_pd_blend_ = 0.;
        last_pd_time_.reset();
        for (auto& output : torque_)
            *output = std::numeric_limits<double>::quiet_NaN();
        *policy_enable_ = false;
        *applied_action_ = wheel_leg::JointVector{};
        *action_applied_ = false;
        policy_command_->setZero();
        *policy_height_ = wheel_leg::jump_policy::kStandingHeight;
        *state_ = static_cast<int>(State::kIdle);
        have_target_ = false;
        accepted_target_ = pending_history_ = wheel_leg::JointVector{};
        accepted_sequence_ = *action_sequence_;
        last_jump_request_count_ = *jump_request_count_;
        ticks_since_action_ = drive_loss_ticks_ = 0;
        last_pd_tick_.reset();
        last_command_tick_.reset();
    }

    void publish_tuck(const wheel_leg::AirTuck::Trace& trace) {
        *tuck_phase_ = trace.phase;
        *tuck_exit_reason_ = static_cast<int>(trace.exit);
        *tuck_confirmed_ = trace.confirmed;
        *tuck_unload_start_ = trace.unload_start;
        *tuck_confirmed_at_ = trace.confirmed_at;
        *tuck_air_elapsed_ = trace.air_elapsed;
        *tuck_flight_estimate_ = trace.flight_estimate;
        *tuck_remaining_ = trace.remaining;
        *tuck_entry_ = trace.entry;
        *tuck_weight_ = trace.tuck_weight;
        *tuck_release_progress_ = trace.release_progress;
        *tuck_pitch_correction_ = trace.pitch_correction;
        *tuck_spring_torque_ = trace.spring_torque;
        *tuck_brake_torque_ = trace.brake_torque;
        *tuck_limit_guard_ = trace.limit_guard;
    }

    void reset_jump() {
        jump_.reset();
        air_tuck_.reset();
        publish_tuck({});
        jump_velocity_ = 0.;
        jump_airborne_seen_ = false;
        jump_landing_settle_acc_s_ = 0.;
        last_jump_update_time_.reset();
        *jump_active_ = false;
        *jump_elapsed_ = 0.;
    }

    void fail(const char* reason) {
        node::error("Wheel-leg RL stopped: {}", reason);
        const int phase = *recovery_phase_, fault = *recovery_fault_;
        const int blockers = *recovery_blockers_;
        const bool capture_ready = *recovery_capture_ready_;
        const int reversals = *recovery_reversals_;
        const double direction = *recovery_direction_;
        reset();
        *recovery_phase_ = phase;
        *recovery_fault_ = fault;
        *recovery_blockers_ = blockers;
        *recovery_capture_ready_ = capture_ready;
        *recovery_reversals_ = reversals;
        *recovery_direction_ = direction;
        fault_ = true;
    }

    bool update_state() {
        if (*state_ == static_cast<int>(State::kIdle)) {
            *state_ = static_cast<int>(State::kWaiting);
            write_torque(wheel_leg::JointVector{});
        }
        if (*state_ == static_cast<int>(State::kWaiting)) {
            if (!*control_ready_ || !valid_feedback()) {
                *recovery_yaw_active_ = false;
                if (!*control_ready_)
                    support_observer_.cancel_probe();
                return false;
            }
            *recovery_yaw_active_ = true;
            if (!wheel_leg::recovery_yaw_aligned(*recovery_yaw_)) {
                if (!last_yaw_warning_ || *update_count_ - *last_yaw_warning_ >= *update_rate_) {
                    node::warn(
                        "Self-righting waiting for gimbal yaw alignment: yaw={} rad",
                        *recovery_yaw_);
                    last_yaw_warning_ = *update_count_;
                }
                return false;
            }
            *policy_enable_ = true;
            ticks_since_action_ = 0;
            accepted_sequence_ = *action_sequence_;
            *state_ = static_cast<int>(State::kRecovering);
            node::info("Self-righting started; RL inference runs in shadow mode");
            last_pd_tick_.reset();
            last_command_tick_.reset();
        } else if (!valid_feedback()) {
            fail("wheel-leg state estimate invalid");
            return false;
        } else if (!*control_ready_) {
            const bool interrupted =
                jump_.active()
                || *tuck_exit_reason_ == static_cast<int>(wheel_leg::AirTuck::Exit::kReadiness);
            reset_jump();
            if (interrupted) {
                wheel_leg::AirTuck::Trace stopped{};
                stopped.phase = 6;
                stopped.exit = wheel_leg::AirTuck::Exit::kReadiness;
                publish_tuck(stopped);
            }
            step_up_.reset();
            *step_up_active_ = false;
            *step_up_phase_ = 0;
            write_torque(wheel_leg::JointVector{});
            *action_applied_ = false;
            support_observer_.cancel_probe();
            if (++drive_loss_ticks_ >= kDriveLossTicks)
                fail("drive or IMU readiness lost");
            return false;
        }
        drive_loss_ticks_ = 0;
        return true;
    }

    bool valid_feedback() const {
        return std::ranges::all_of(*position_, [](double v) { return std::isfinite(v); })
            && std::ranges::all_of(*velocity_, [](double v) { return std::isfinite(v); })
            && gravity_->allFinite() && std::abs(gravity_->squaredNorm() - 1.) <= 1e-3
            && gyro_->allFinite();
    }

    double now() const {
        return std::chrono::duration<double>(timestamp_->time_since_epoch()).count();
    }

    void update_jump(bool requested) {
        const double time = now();
        jump_.update(time);
        if (jump_exit_on_landing_ && jump_.active()) {
            const double dt =
                last_jump_update_time_ ? std::clamp(time - *last_jump_update_time_, 0., 0.05) : 0.;
            last_jump_update_time_ = time;
            const auto phase = jump_.phase(time);
            if (phase == wheel_leg::JumpCommand::Phase::kFlight
                || phase == wheel_leg::JumpCommand::Phase::kRecover) {
                const bool acc_ok = acceleration_->allFinite();
                if (acc_ok && acceleration_->norm() < 5.0)
                    jump_airborne_seen_ = true;
                const bool settled =
                    (!acc_ok || std::abs(acceleration_->norm() - 9.81) < 3.5)
                    && -gravity_->z() > std::cos(25. * std::numbers::pi / 180.)
                    && std::abs(gyro_->y()) < 1.8;
                if (settled
                    && (jump_airborne_seen_ || phase == wheel_leg::JumpCommand::Phase::kRecover))
                    jump_landing_settle_acc_s_ += dt;
                else
                    jump_landing_settle_acc_s_ = 0.;
                if (jump_landing_settle_acc_s_ >= jump_landing_settle_s_)
                    reset_jump();
            } else {
                jump_landing_settle_acc_s_ = 0.;
            }
        }
        if (requested && have_target_ && *policy_valid_ && *healthy_
            && std::abs(control_velocity_->vector.x()) <= moving_jump_vx_max_
            && std::abs(control_velocity_->vector.y()) < 1e-6
            && !rmcs_msgs::is_spining(*control_mode_)
            && gravity_->z() < -std::cos(std::numbers::pi / 15.) && gyro_->norm() < .8
            && jump_.request(time)) {
            air_tuck_.reset();
            jump_velocity_ = control_velocity_->vector.x();
            jump_airborne_seen_ = false;
            jump_landing_settle_acc_s_ = 0.;
            last_jump_update_time_ = time;
        }
        if (jump_.active()) {
            air_tuck_.observe(
                jump_.phase(time), jump_.elapsed(time), *position_, acceleration_->norm(),
                -acceleration_->dot(*gravity_), *policy_valid_ && *healthy_
                    && *state_ == static_cast<int>(State::kRunning));
        } else {
            air_tuck_.reset();
            publish_tuck({});
        }
    }

    void update_command() {
        const auto divisor = static_cast<std::size_t>(std::lround(*update_rate_ / *policy_rate_));
        if (last_command_tick_ && *update_count_ - *last_command_tick_ < divisor)
            return;
        last_command_tick_ = *update_count_;
        const auto publish_jump_context = [this] {
            *jump_active_ = jump_.active();
            *jump_elapsed_ = jump_.elapsed(now());
        };
        if (*state_ == static_cast<int>(State::kRecovering)) {
            policy_command_->setZero();
            *policy_height_ = step_up_height_override_active_
                                ? wheel_leg::jump_policy::kHeightMin
                                : wheel_leg::jump_policy::kStandingHeight;
            publish_jump_context();
            return;
        }
        if (!control_velocity_->vector.allFinite() || !std::isfinite(*control_height_)) {
            fail("invalid chassis command");
            return;
        }
        if (jump_.active()) {
            const double requested =
                rmcs_msgs::is_spining(*control_mode_)
                    ? 0.
                    : std::clamp(
                          control_velocity_->vector.x(), -moving_jump_vx_max_, moving_jump_vx_max_);
            const double step = jump_vx_rate_ / *policy_rate_;
            jump_velocity_ += std::clamp(requested - jump_velocity_, -step, step);
            *policy_command_ = Eigen::Vector3d{jump_velocity_, 0., 0.};
            *policy_height_ = jump_.height(now());
            publish_jump_context();
            return;
        }
        const double vx =
            rmcs_msgs::is_spining(*control_mode_)
                ? 0.
                : std::clamp(
                      control_velocity_->vector.x(), -wheel_leg::jump_policy::kForwardLimit,
                      wheel_leg::jump_policy::kForwardLimit);
        *policy_command_ = Eigen::Vector3d{
            vx, 0.,
            std::clamp(control_velocity_->vector.z(), -policy_yaw_limit_, policy_yaw_limit_)};
        if (step_up_height_override_active_
            && std::abs(*control_height_ - step_up_last_control_height_) > 1e-4)
            step_up_height_override_active_ = false;
        const double requested_height =
            step_up_height_override_active_ ? wheel_leg::jump_policy::kHeightMin : *control_height_;
        const double step = wheel_leg::jump_policy::kHeightRate / *policy_rate_;
        *policy_height_ += std::clamp(
            std::clamp(
                requested_height, wheel_leg::jump_policy::kHeightMin,
                wheel_leg::jump_policy::kHeightMax)
                - *policy_height_,
            -step, step);
        publish_jump_context();
    }

    bool update_action(bool* accepted_new = nullptr) {
        if (accepted_new)
            *accepted_new = false;
        if (!*healthy_) {
            fail("inference worker failed");
            return false;
        }
        if (*policy_valid_ && *action_sequence_ != accepted_sequence_) {
            accepted_target_ = *action_target_;
            for (std::size_t i = 0; i < pending_history_.size(); ++i)
                pending_history_[i] = *raw_action_[i];
            if (!std::ranges::all_of(accepted_target_, [](double v) { return std::isfinite(v); })
                || !std::ranges::all_of(
                    pending_history_, [](double v) { return std::isfinite(v); })) {
                fail("non-finite policy action or history");
                return false;
            }
            accepted_sequence_ = *action_sequence_;
            have_target_ = true;
            ticks_since_action_ = 0;
            if (accepted_new)
                *accepted_new = true;
        } else if (++ticks_since_action_ > kActionTimeoutTicks) {
            fail("policy result timeout");
            return false;
        }
        return true;
    }

    void update_recovery() {
        if (!acceleration_->allFinite()) {
            fail("invalid recovery acceleration");
            return;
        }
        auto feedback = support_observer_.observe(
            Eigen::Map<const wheel_leg::JointReferenceRecoveryVector6>{position_->data()},
            Eigen::Map<const wheel_leg::JointReferenceRecoveryVector6>{velocity_->data()},
            *gravity_, *gyro_, *acceleration_,
            recovery_started_ ? recovery_.command().phase
                              : wheel_leg::JointReferenceRecoveryPhase::kSelect);
        if (!feedback.q.allFinite()) {
            fail("invalid recovery geometry or feedback");
            return;
        }
        if (!recovery_started_) {
            recovery_.reset(feedback.q);
            recovery_started_ = true;
        }
        auto capture_limits = wheel_leg::RecoveryCaptureLimits{};
        capture_limits.min_height = recovery_config_.dynamic_capture_height_min;
        capture_limits.max_height = recovery_config_.dynamic_capture_height_max;
        *recovery_blockers_ = wheel_leg::recovery_capture_blockers(
            feedback, *acceleration_, recovery_config_.support, capture_limits);
        *recovery_capture_ready_ = *recovery_blockers_ == 0;
        feedback.rl_capture_ready = *recovery_capture_ready_ && have_target_;
        const auto& command = recovery_.update(feedback);
        if (*recovery_phase_ != static_cast<int>(command.phase))
            node::info("Self-righting phase: {}", wheel_leg::recovery_phase_name(command.phase));
        *recovery_phase_ = static_cast<int>(command.phase);
        *recovery_fault_ = command.failure_code;
        if (*recovery_reversals_ != command.direction_reversals)
            node::warn(
                "Self-righting overturn stalled; reversing leg rotation (attempt {})",
                command.direction_reversals);
        *recovery_reversals_ = command.direction_reversals;
        *recovery_direction_ = command.rotation_direction;
        if (command.failed) {
            fail("self-righting script failed");
            return;
        }
        feedback.wheel_probe_torque =
            support_observer_.probe_command(command.scripted && command.release_finished);
        if (!command.pure_rl) {
            const auto effort =
                recovery_.torques(feedback, wheel_leg::JointReferenceRecoveryVector6::Zero());
            wheel_leg::JointVector torque;
            std::copy_n(effort.data(), 6, torque.begin());
            write_torque(wheel_leg::limit_torque(torque, *position_, wheel_leg::kMechanicalBounds));
            *action_applied_ = false;
            last_pd_tick_ = *update_count_;
            return;
        }
        *state_ = static_cast<int>(State::kRunning);
        *recovery_yaw_active_ = false;
        node::info("Self-righting handover: policy owns all six axes");
        last_command_tick_.reset();
        update_command();
        if (fault_)
            return;
        update_torque();
    }

    bool update_step_up() {
        if (!step_up_.enabled()) {
            *step_up_active_ = false;
            *step_up_phase_ = 0;
            return false;
        }
        const double t_now = now();
        const double dt_pd = last_pd_time_ ? std::clamp(t_now - *last_pd_time_, 0., 0.05)
                                           : static_cast<double>(kPdDivisor) / *update_rate_;
        if (!step_up_.active()) {
            if (jump_.active() || rmcs_msgs::is_spining(*control_mode_))
                return false;
            const double accel_x = acceleration_->allFinite() ? acceleration_->x() : 0.;
            if (!step_up_.observe_running(
                    dt_pd, *position_, *velocity_, *gravity_, control_velocity_->vector.x(),
                    accel_x))
                return false;
            node::info(
                "Step-up triggered: entering {} (vx_cmd={:.2f})",
                wheel_leg::StepUpController::phase_name(step_up_.phase()),
                control_velocity_->vector.x());
        }
        const auto prev_phase = step_up_.phase();
        wheel_leg::JointVector torque{};
        const bool done = step_up_.update(
            dt_pd, *position_, *velocity_, *gravity_, *recovery_yaw_, torque);
        last_pd_time_ = t_now;
        last_pd_tick_ = *update_count_;
        *step_up_active_ = step_up_.active();
        *step_up_phase_ = static_cast<int>(step_up_.phase());
        if (done) {
            node::info(
                "Step-up complete; handing directly to RL at minimum height ({:.3f} m)",
                wheel_leg::jump_policy::kHeightMin);
            support_observer_.reset();
            recovery_.reset(wheel_leg::JointReferenceRecoveryVector6::Zero(), false);
            recovery_started_ = false;
            *recovery_phase_ = *recovery_fault_ = *recovery_blockers_ = 0;
            *recovery_capture_ready_ = false;
            *recovery_reversals_ = 0;
            *recovery_direction_ = 0.;
            *recovery_yaw_active_ = false;
            policy_command_->setZero();
            step_up_height_override_active_ = true;
            step_up_last_control_height_ = *control_height_;
            *policy_height_ = wheel_leg::jump_policy::kHeightMin;
            *state_ = static_cast<int>(State::kRunning);
            last_command_tick_.reset();
            *action_applied_ = false;
            return true;
        }
        if (step_up_.phase() != prev_phase) {
            node::info(
                "Step-up phase: {}", wheel_leg::StepUpController::phase_name(step_up_.phase()));
        }
        write_torque(torque);
        *action_applied_ = false;
        return true;
    }

    void update_torque() {
        const auto& q = *position_;
        auto target = accepted_target_;
        auto legs = wheel_leg::paired_targets(
            {target[0], target[1], target[2], target[3]}, {q[0], q[1], q[2], q[3]},
            wheel_leg::jump_target_bounds(jump_.active()));
        air_tuck_.apply(legs, q, *velocity_, gravity_->x(), gyro_->y(), jump_velocity_);
        std::copy(legs.begin(), legs.end(), target.begin());
        const double t_now = now();
        const double dt_pd = last_pd_time_ ? std::clamp(t_now - *last_pd_time_, 0., 0.05) : 0.;
        last_pd_time_ = t_now;
        if (jump_.active())
            jump_pd_blend_ = std::min(1., jump_pd_blend_ + dt_pd / jump_pd_ramp_up_s_);
        else
            jump_pd_blend_ = std::max(0., jump_pd_blend_ - dt_pd / jump_pd_ramp_down_s_);
        wheel_leg::LegVector active_kp{}, active_kd{};
        for (std::size_t i = 0; i < active_kp.size(); ++i) {
            active_kp[i] = leg_pd_.kp[i] + jump_pd_blend_ * (jump_leg_pd_.kp[i] - leg_pd_.kp[i]);
            active_kd[i] = leg_pd_.kd[i] + jump_pd_blend_ * (jump_leg_pd_.kd[i] - leg_pd_.kd[i]);
        }
        auto torque = wheel_leg::pd_torque(target, q, *velocity_, active_kp, active_kd);
        const auto extra = air_tuck_.spring_torque(
            {q[0], q[1], q[2], q[3]}, legs, {torque[0], torque[1], torque[2], torque[3]},
            jump_.phase(now()) == wheel_leg::JumpCommand::Phase::kFlight);
        for (std::size_t i = 0; i < extra.size(); ++i)
            torque[i] += extra[i];
        write_torque(wheel_leg::limit_torque(torque, *position_));
        *applied_action_ = pending_history_;
        *action_applied_ = true;
        last_pd_tick_ = *update_count_;
    }

    void write_torque(const wheel_leg::JointVector& torque) {
        for (std::size_t i = 0; i < torque.size(); ++i)
            *torque_[i] = torque[i];
    }

    InputInterface<wheel_leg::JointVector> position_, velocity_;
    InputInterface<Eigen::Vector3d> gravity_, gyro_, acceleration_;
    InputInterface<double> recovery_yaw_;
    InputInterface<bool> control_ready_;
    InputInterface<bool> control_enable_;
    InputInterface<rmcs_description::BaseLink::DirectionVector> control_velocity_;
    InputInterface<double> control_height_;
    InputInterface<rmcs_msgs::ChassisMode> control_mode_;
    InputInterface<std::size_t> reset_count_, jump_request_count_, update_count_;
    InputInterface<std::chrono::steady_clock::time_point> timestamp_;
    InputInterface<bool> policy_valid_, healthy_;
    InputInterface<double> policy_rate_, update_rate_;
    InputInterface<std::size_t> action_sequence_;
    InputInterface<wheel_leg::JointVector> action_target_;
    std::array<InputInterface<double>, 6> raw_action_;

    std::array<OutputInterface<double>, 6> torque_;
    OutputInterface<bool> policy_enable_, action_applied_;
    OutputInterface<Eigen::Vector3d> policy_command_;
    OutputInterface<double> policy_height_;
    OutputInterface<int> tuck_phase_;
    OutputInterface<int> tuck_exit_reason_;
    OutputInterface<bool> tuck_confirmed_;
    OutputInterface<double> tuck_unload_start_;
    OutputInterface<double> tuck_confirmed_at_;
    OutputInterface<double> tuck_air_elapsed_;
    OutputInterface<double> tuck_flight_estimate_;
    OutputInterface<double> tuck_remaining_;
    OutputInterface<double> tuck_entry_;
    OutputInterface<double> tuck_weight_;
    OutputInterface<double> tuck_release_progress_;
    OutputInterface<double> tuck_pitch_correction_;
    OutputInterface<std::array<double, 2>> tuck_spring_torque_;
    OutputInterface<std::array<double, 2>> tuck_brake_torque_;
    OutputInterface<std::array<double, 2>> tuck_limit_guard_;
    OutputInterface<bool> jump_active_;
    OutputInterface<double> jump_apex_, jump_elapsed_;
    OutputInterface<wheel_leg::JointVector> applied_action_;
    OutputInterface<int> state_;
    OutputInterface<bool> recovery_yaw_active_, recovery_capture_ready_;
    OutputInterface<int> recovery_phase_, recovery_fault_, recovery_blockers_;
    OutputInterface<int> recovery_reversals_;
    OutputInterface<double> recovery_direction_;
    OutputInterface<bool> step_up_active_;
    OutputInterface<int> step_up_phase_;

    bool fault_ = false, have_target_ = false, jump_requests_enabled_ = true;
    wheel_leg::JointVector accepted_target_{}, pending_history_{};
    const LegPd leg_pd_;
    const LegPd jump_leg_pd_;
    const double jump_pd_ramp_up_s_, jump_pd_ramp_down_s_;
    double jump_pd_blend_ = 0.;
    std::optional<double> last_pd_time_;
    std::size_t last_reset_count_ = 0, last_jump_request_count_ = 0, accepted_sequence_ = 0;
    std::size_t ticks_since_action_ = 0, drive_loss_ticks_ = 0;
    std::optional<std::size_t> last_pd_tick_, last_command_tick_;
    wheel_leg::JumpCommand jump_;
    wheel_leg::AirTuck air_tuck_;
    wheel_leg::StepUpController step_up_;
    const wheel_leg::JointReferenceRecoveryConfig recovery_config_;
    wheel_leg::JointReferenceRecoveryController recovery_{recovery_config_};
    wheel_leg::ClosedChainSupportObserver support_observer_{
        wheel_leg::recovery_leg_geometry(), .005};
    bool recovery_started_ = false;
    bool step_up_height_override_active_ = false;
    double step_up_last_control_height_ = 0.;
    std::optional<std::size_t> last_yaw_warning_;
    double moving_jump_vx_max_ = wheel_leg::jump_policy::kMovingVxMax;
    double policy_yaw_limit_ = wheel_leg::jump_policy::kYawLimit;
    double jump_velocity_ = 0.;
    double jump_vx_rate_ = 2.;
    bool jump_exit_on_landing_ = false;
    bool jump_airborne_seen_ = false;
    double jump_landing_settle_s_ = 0.18;
    double jump_landing_settle_acc_s_ = 0.;
    std::optional<double> last_jump_update_time_;
};

} // namespace rmcs_core::controller::chassis

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::controller::chassis::WheelLegController, rmcs_executor::Component)
