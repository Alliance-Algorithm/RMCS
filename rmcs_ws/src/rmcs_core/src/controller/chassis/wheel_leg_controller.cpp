#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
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

#include "wheel_leg/auto_step_jump.hpp"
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
              node::param_or("jump_max_apex", wheel_leg::jump_policy::kMaximumApex),
              node::param_or(
                  "jump_crouch_extra_seconds_per_m",
                  wheel_leg::jump_policy::default_crouch_extra_seconds_per_m()),
              node::param_or(
                  "jump_push_height_target",
                  wheel_leg::jump_policy::default_push_height_target()))
        , auto_step_jump_(
              wheel_leg::AutoStepJump::Config{
                  .enabled = node::param_or("auto_jump_enabled", false),
                  .window_s = node::param_or("auto_jump_window_s", 3.0),
                  .delay_s = node::param_or("auto_jump_delay_s", 0.435),
                  .distance_margin_m = node::param_or("auto_jump_distance_m", 0.170),
                  .min_vx = node::param_or("auto_jump_min_vx", 1.15)})
        , step_up_(
              wheel_leg::StepUpController::Config{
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
                  .push_duration_s = node::param_or("step_up_push_duration_s", 0.16),
                  .lift_clearance_m = node::param_or("step_up_lift_clearance_m", 0.065),
                  .lift_min_clearance_m = node::param_or("step_up_lift_min_clearance_m", 0.045),
                  .lift_max_delta_rad = node::param_or("step_up_lift_max_delta_rad", 1.15),
                  .lift_timeout_s = node::param_or("step_up_lift_timeout_s", 0.55),
                  .retract_duration_s = node::param_or("step_up_retract_duration_s", 0.45),
                  .retract_timeout_s = node::param_or("step_up_retract_timeout_s", 0.75),
                  .retract_wheel_tau_cap = node::param_or("step_up_retract_wheel_tau_cap", 2.2),
                  .com_target_x_b = node::param_or("step_up_com_target_x_b", -0.020),
                  .com_target_z_b = node::param_or("step_up_com_target_z_b", -0.172),
                  .settle_yaw_kp = node::param_or("step_up_settle_yaw_kp", 6.0),
                  .leg_kp = node::param_or("step_up_leg_kp", 120.0),
                  .leg_kd = node::param_or("step_up_leg_kd", 2.5),
                  .leg_torque_limit = node::param_or("step_up_leg_torque_limit", 30.0),
                  .max_delta_rad = node::param_or("step_up_max_delta_rad", 1.32),
                  .fold_rate_rad_s = node::param_or("step_up_fold_rate_rad_s", 4.0),
                  .swing_rate_rad_s = node::param_or("step_up_swing_rate_rad_s", 4.0)})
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
        jump_landing_settle_s_ = node::param_or("jump_landing_settle_s", 0.08);
        jump_overtravel_ = node::param_or("jump_overtravel", wheel_leg::jump_policy::kOvertravel);
        if (!std::isfinite(jump_overtravel_) || jump_overtravel_ < 0. || jump_overtravel_ > 0.35)
            throw std::invalid_argument("Jump target overtravel must be within [0, 0.35] rad");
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
        register_input("/wheel_leg/control_ready_blockers", ready_blockers_, false);
        register_input("/chassis/control_enable", control_enable_);
        register_input("/chassis/control_velocity", control_velocity_);
        register_input("/chassis/control_height", control_height_);
        register_input("/chassis/control_mode", control_mode_);
        if (node::param_or("wheel_power.enabled", false)) {
            wheel_power_.emplace(
                wheel_leg::WheelPowerModel{
                    get_parameter("wheel_power.torque_loss").as_double(),
                    get_parameter("wheel_power.speed_loss").as_double(),
                    get_parameter("wheel_power.mechanical_factor").as_double(),
                    get_parameter("wheel_power.idle_power").as_double(),
                    get_parameter("wheel_power.budget_fraction").as_double()});
            if (!wheel_power_->valid())
                throw std::invalid_argument("Invalid wheel power model");
            register_input("/chassis/control_power_limit", power_limit_);
            register_output("/wheel_leg/power/requested", requested_power_, 0.);
            register_output("/wheel_leg/power/delivered", delivered_power_, 0.);
            register_output("/wheel_leg/power/scale", wheel_scale_, 0.);
        }
        register_input("/chassis/reset_count", reset_count_);
        register_input("/chassis/jump/request_count", jump_request_count_);
        register_input("/chassis/auto_jump/request_count", auto_jump_request_count_, false);
        register_input("/chassis/jump/remote_request_count", remote_jump_request_count_, false);
        register_input("/chassis/tof/front_distance/distance", front_tof_distance_, false);
        register_input(
            "/chassis/tof/front_distance/feedback_steady_ns", front_tof_steady_ns_, false);
        register_input("/chassis/tof/chassis_height/distance", chassis_height_tof_, false);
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
        register_output("/wheel_leg/jump/active", jump_active_, false);
        register_output("/wheel_leg/jump/apex", jump_apex_, jump_.apex());
        register_output("/wheel_leg/jump/elapsed", jump_elapsed_, 0.);
        register_output("/wheel_leg/auto_jump/armed", auto_jump_armed_, false);
        register_output(
            "/wheel_leg/auto_jump/distance", auto_jump_distance_,
            std::numeric_limits<double>::quiet_NaN());
        register_output(
            "/wheel_leg/auto_jump/trigger_distance", auto_jump_trigger_distance_,
            std::numeric_limits<double>::quiet_NaN());
        register_output("/wheel_leg/auto_jump/pred_speed", auto_jump_pred_speed_, 0.);
        register_output("/wheel_leg/auto_jump/remaining_s", auto_jump_remaining_s_, 0.);
        register_output(
            "/wheel_leg/auto_jump/trigger_count", auto_jump_trigger_count_, std::size_t{0});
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
        register_output(
            "/wheel_leg/step_up/complete_count", step_up_complete_count_, std::size_t{0});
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
        update_control();
        if (wheel_power_ && held_torque_) {
            // Recompute at 1 kHz even between PD samples. Never compound the scale.
            auto torque = *held_torque_;
            const auto result = wheel_power_->constrain(torque, *velocity_, *power_limit_);
            *requested_power_ = result.requested;
            *delivered_power_ = result.delivered;
            *wheel_scale_ = result.scale;
            *torque_[4] = torque[4];
            *torque_[5] = torque[5];
        }
    }

private:
    void update_control() {
        if (*reset_count_ != last_reset_count_) {
            last_reset_count_ = *reset_count_;
            reset();
            fault_ = false;
        }
        const bool jump_requested = *jump_request_count_ != last_jump_request_count_;
        last_jump_request_count_ = *jump_request_count_;
        const bool auto_jump_requested = auto_jump_request_count_.ready()
                                      && *auto_jump_request_count_ != last_auto_jump_request_count_;
        if (auto_jump_request_count_.ready())
            last_auto_jump_request_count_ = *auto_jump_request_count_;
        const bool remote_jump_requested =
            remote_jump_request_count_.ready()
            && *remote_jump_request_count_ != last_remote_jump_request_count_;
        if (remote_jump_request_count_.ready())
            last_remote_jump_request_count_ = *remote_jump_request_count_;
        if (!*control_enable_ || fault_) {
            if (*state_ != static_cast<int>(State::kIdle))
                reset();
            return;
        }
        if (!update_state())
            return;
        const bool running_for_jump = jump_requests_enabled_
                                   && *state_ == static_cast<int>(State::kRunning)
                                   && !step_up_.active();
        bool manual_jump = jump_requested;
        bool arm_auto_jump = auto_jump_requested;
        if (remote_jump_requested) {
            const double wheel_vx =
                wheel_leg::AutoStepJump::wheel_forward_speed((*velocity_)[4], (*velocity_)[5]);
            const bool moving_forward = control_velocity_->vector.x() > kRcAutoJumpMinVxCmd
                                     || wheel_vx > kRcAutoJumpMinWheelVx;
            if (auto_step_jump_.enabled() && moving_forward)
                arm_auto_jump = true;
            else
                manual_jump = true;
        }
        const bool auto_jump_triggered =
            update_auto_jump(running_for_jump, manual_jump, arm_auto_jump);
        update_jump(running_for_jump && (manual_jump || auto_jump_triggered));
        update_command();
        if (fault_)
            return;
        bool new_action = false;
        if (!update_action(&new_action))
            return;
        if (*state_ == static_cast<int>(State::kRunning) && recovery_started_ && !step_up_.active()
            && -gravity_->z() < std::cos(std::numbers::pi / 4.)) {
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
    }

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
    static constexpr std::size_t kReadyWarnDelayTicks = 200;
    static constexpr double kRcAutoJumpMinVxCmd = 0.20;
    static constexpr double kRcAutoJumpMinWheelVx = 0.35;

    void reset() {
        recovery_started_ = false;
        recovery_start_rear_plant_ = false;
        support_observer_.reset();
        recovery_.reset(wheel_leg::JointReferenceRecoveryVector6::Zero(), false);
        *recovery_phase_ = *recovery_fault_ = *recovery_blockers_ = 0;
        *recovery_capture_ready_ = false;
        *recovery_reversals_ = 0;
        *recovery_direction_ = 0.;
        *recovery_yaw_active_ = false;
        last_yaw_warning_.reset();
        waiting_since_tick_.reset();
        last_ready_warning_.reset();
        reset_jump();
        reset_auto_jump();
        step_up_.reset();
        *step_up_active_ = false;
        *step_up_phase_ = 0;
        jump_pd_blend_ = 0.;
        last_pd_time_.reset();
        held_torque_.reset();
        if (wheel_power_)
            *requested_power_ = *delivered_power_ = *wheel_scale_ = 0.;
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
        if (auto_jump_request_count_.ready())
            last_auto_jump_request_count_ = *auto_jump_request_count_;
        if (remote_jump_request_count_.ready())
            last_remote_jump_request_count_ = *remote_jump_request_count_;
        ticks_since_action_ = drive_loss_ticks_ = 0;
        last_pd_tick_.reset();
        last_command_tick_.reset();
    }

    void reset_jump() {
        jump_.reset();
        jump_velocity_ = 0.;
        jump_airborne_seen_ = false;
        jump_touchdown_seen_ = false;
        jump_accel_norm_ = 9.81;
        jump_landing_settle_acc_s_ = 0.;
        last_jump_update_time_.reset();
        *jump_active_ = false;
        *jump_elapsed_ = 0.;
    }

    void reset_auto_jump() {
        auto_step_jump_.reset();
        publish_auto_jump_diagnostics();
    }

    void publish_auto_jump_diagnostics() {
        *auto_jump_armed_ = auto_step_jump_.armed();
        *auto_jump_distance_ = auto_step_jump_.predicted_distance();
        *auto_jump_trigger_distance_ = auto_step_jump_.trigger_distance();
        *auto_jump_pred_speed_ = auto_step_jump_.predicted_speed();
        *auto_jump_remaining_s_ = auto_step_jump_.remaining_window_s();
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
            waiting_since_tick_ = *update_count_;
            last_ready_warning_.reset();
            write_torque(wheel_leg::JointVector{});
        }
        if (*state_ == static_cast<int>(State::kWaiting)) {
            const bool feedback_ok = valid_feedback();
            const bool power_ready =
                !wheel_power_
                || (std::isfinite(*power_limit_)
                    && *power_limit_ * wheel_power_->budget_fraction > wheel_power_->idle_power);
            if (!*control_ready_ || !feedback_ok || !power_ready) {
                *recovery_yaw_active_ = false;
                if (!*control_ready_)
                    support_observer_.cancel_probe();
                if (!waiting_since_tick_)
                    waiting_since_tick_ = *update_count_;
                const bool waited_long =
                    *update_count_ - *waiting_since_tick_ >= kReadyWarnDelayTicks;
                if (waited_long
                    && (!last_ready_warning_
                        || *update_count_ - *last_ready_warning_ >= *update_rate_)) {
                    node::warn(
                        "Self-righting waiting for chassis readiness: ready={} blockers=0x{:X} "
                        "feedback_ok={} power_ready={}",
                        *control_ready_, ready_blockers_.ready() ? *ready_blockers_ : -1,
                        feedback_ok, power_ready);
                    last_ready_warning_ = *update_count_;
                }
                return false;
            }
            waiting_since_tick_.reset();
            last_ready_warning_.reset();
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
            reset_jump();
            reset_auto_jump();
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

    bool update_auto_jump(bool running_for_jump, bool manual_jump, bool arm_auto_jump) {
        if (!auto_step_jump_.enabled()) {
            publish_auto_jump_diagnostics();
            return false;
        }
        const double time = now();
        const double tof_distance = front_tof_distance_.ready()
                                      ? *front_tof_distance_
                                      : std::numeric_limits<double>::quiet_NaN();
        const std::uint64_t tof_stamp =
            front_tof_steady_ns_.ready() ? *front_tof_steady_ns_ : std::uint64_t{0};
        const double chassis_height_tof = chassis_height_tof_.ready()
                                            ? *chassis_height_tof_
                                            : std::numeric_limits<double>::quiet_NaN();
        const double wheel_vx =
            wheel_leg::AutoStepJump::wheel_forward_speed((*velocity_)[4], (*velocity_)[5]);
        const bool spinning = rmcs_msgs::is_spining(*control_mode_);

        if (!running_for_jump || manual_jump) {
            auto_step_jump_.disarm();
        } else if (
            arm_auto_jump && !jump_.active() && !spinning && have_target_ && *policy_valid_
            && *healthy_) {
            const bool was_armed = auto_step_jump_.armed();
            auto_step_jump_.arm(time);
            if (!was_armed) {
                node::info(
                    "Auto step-jump armed (vx_cmd={:.2f}, wvx={:.2f}, h={:.3f}, d_pred={:.3f})",
                    control_velocity_->vector.x(), wheel_vx, *policy_height_,
                    auto_step_jump_.predicted_distance());
            }
        }

        const bool fire = auto_step_jump_.update(
            time, tof_distance, tof_stamp, wheel_vx, control_velocity_->vector.x(),
            control_velocity_->vector.y(), control_velocity_->vector.z(), *policy_height_,
            gravity_->z(), gyro_->norm(), spinning, jump_.active(), step_up_.active(),
            chassis_height_tof);
        publish_auto_jump_diagnostics();
        if (fire && running_for_jump && have_target_ && *policy_valid_ && *healthy_) {
            ++*auto_jump_trigger_count_;
            node::info(
                "Auto step-jump triggered: d_pred={:.3f}m <= d_trig={:.3f}m "
                "(v_eff={:.2f}, wvx={:.2f}, vx_cmd={:.2f}, h={:.3f})",
                auto_step_jump_.predicted_distance(), auto_step_jump_.trigger_distance(),
                auto_step_jump_.predicted_speed(), wheel_vx, control_velocity_->vector.x(),
                *policy_height_);
            return true;
        }
        return false;
    }

    void update_jump(bool requested) {
        const double time = now();
        const bool was_active = jump_.active();
        jump_.update(time);
        if (jump_exit_on_landing_ && jump_.active()) {
            const double dt =
                last_jump_update_time_ ? std::clamp(time - *last_jump_update_time_, 0., 0.05) : 0.;
            last_jump_update_time_ = time;
            const bool acc_ok = acceleration_->allFinite();
            if (acc_ok) {
                // Low-pass filter specific force so landing jitter does not stall settle detection.
                constexpr double kAccelFilterTauS = 0.04;
                jump_accel_norm_ +=
                    (dt / (kAccelFilterTauS + dt)) * (acceleration_->norm() - jump_accel_norm_);
            }
            const auto phase = jump_.phase(time);
            const bool post_crouch = phase == wheel_leg::JumpCommand::Phase::kPush
                                  || phase == wheel_leg::JumpCommand::Phase::kFlight
                                  || phase == wheel_leg::JumpCommand::Phase::kRecover;
            if (acc_ok && post_crouch) {
                if (jump_accel_norm_ < 5.5)
                    jump_airborne_seen_ = true;
                else if (jump_airborne_seen_ && jump_accel_norm_ > 8.0)
                    jump_touchdown_seen_ = true;
            }
            if (phase == wheel_leg::JumpCommand::Phase::kFlight
                || phase == wheel_leg::JumpCommand::Phase::kRecover) {
                if (acc_ok && jump_accel_norm_ < 4.5) {
                    jump_landing_settle_acc_s_ = 0.;
                } else {
                    const bool settled = (!acc_ok || jump_accel_norm_ >= 6.5)
                                      && -gravity_->z() > std::cos(25. * std::numbers::pi / 180.)
                                      && std::abs(gyro_->y()) < 2.5;
                    const bool landing_eligible = (jump_airborne_seen_ && jump_touchdown_seen_)
                                               || phase == wheel_leg::JumpCommand::Phase::kRecover;
                    if (settled && landing_eligible)
                        jump_landing_settle_acc_s_ += dt;
                    else
                        jump_landing_settle_acc_s_ = std::max(0., jump_landing_settle_acc_s_ - dt);
                }
                if (jump_landing_settle_acc_s_ >= jump_landing_settle_s_)
                    jump_.reset();
            } else {
                jump_landing_settle_acc_s_ = 0.;
            }
        }
        if (was_active && !jump_.active()) {
            // Match RL post-jump handover by stepping directly to target height on jump exit.
            reset_jump();
            if (std::isfinite(*control_height_))
                *policy_height_ = std::clamp(
                    *control_height_, wheel_leg::jump_policy::kHeightMin,
                    wheel_leg::jump_policy::kHeightMax);
            step_up_.reset();
            last_command_tick_.reset();
        }
        if (requested && have_target_ && *policy_valid_ && *healthy_
            && std::abs(control_velocity_->vector.x()) <= moving_jump_vx_max_
            && std::abs(control_velocity_->vector.y()) < 1e-6
            && !rmcs_msgs::is_spining(*control_mode_)
            && gravity_->z() < -std::cos(std::numbers::pi / 15.) && gyro_->norm() < .8
            && jump_.request(time, *policy_height_)) {
            jump_velocity_ = control_velocity_->vector.x();
            jump_airborne_seen_ = false;
            jump_touchdown_seen_ = false;
            jump_accel_norm_ = acceleration_->allFinite() ? acceleration_->norm() : 9.81;
            jump_landing_settle_acc_s_ = 0.;
            last_jump_update_time_ = time;
            step_up_.reset();
            last_command_tick_.reset();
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
            *policy_height_ = wheel_leg::jump_policy::kStandingHeight;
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
        const double step = wheel_leg::jump_policy::kHeightRate / *policy_rate_;
        *policy_height_ += std::clamp(
            std::clamp(
                *control_height_, wheel_leg::jump_policy::kHeightMin,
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
            recovery_started_            ? recovery_.command().phase
            : recovery_start_rear_plant_ ? wheel_leg::JointReferenceRecoveryPhase::kPlant
                                         : wheel_leg::JointReferenceRecoveryPhase::kSelect);
        if (!feedback.q.allFinite()) {
            fail("invalid recovery geometry or feedback");
            return;
        }
        if (!recovery_started_) {
            if (recovery_start_rear_plant_) {
                recovery_.reset_from_rear_fold(feedback.q);
                recovery_start_rear_plant_ = false;
            } else {
                recovery_.reset(feedback.q);
            }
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
        const bool done =
            step_up_.update(dt_pd, *position_, *velocity_, *gravity_, *recovery_yaw_, torque);
        last_pd_time_ = t_now;
        last_pd_tick_ = *update_count_;
        *step_up_active_ = step_up_.active();
        *step_up_phase_ = static_cast<int>(step_up_.phase());
        if (done) {
            node::info(
                "Step-up retract complete; entering rear-fold recovery standup ({:.3f} m)",
                wheel_leg::jump_policy::kStandingHeight);
            support_observer_.reset();
            recovery_.reset(wheel_leg::JointReferenceRecoveryVector6::Zero(), false);
            recovery_started_ = false;
            recovery_start_rear_plant_ = true;
            *recovery_phase_ = *recovery_fault_ = *recovery_blockers_ = 0;
            *recovery_capture_ready_ = false;
            *recovery_reversals_ = 0;
            *recovery_direction_ = 0.;
            *recovery_yaw_active_ = false;
            policy_command_->setZero();
            *policy_height_ = wheel_leg::jump_policy::kStandingHeight;
            ++*step_up_complete_count_;
            *state_ = static_cast<int>(State::kRecovering);
            last_command_tick_.reset();
            *action_applied_ = false;
            update_recovery();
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
            wheel_leg::jump_target_bounds(jump_.active(), jump_overtravel_));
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
        const auto torque = wheel_leg::pd_torque(target, q, *velocity_, active_kp, active_kd);
        write_torque(wheel_leg::limit_torque(torque, *position_));
        *applied_action_ = pending_history_;
        *action_applied_ = true;
        last_pd_tick_ = *update_count_;
    }

    void write_torque(const wheel_leg::JointVector& torque) {
        if (wheel_power_)
            held_torque_ = torque;
        for (std::size_t i = 0; i < (wheel_power_ ? 4 : torque.size()); ++i)
            *torque_[i] = torque[i];
    }

    InputInterface<double> power_limit_;
    OutputInterface<double> requested_power_, delivered_power_, wheel_scale_;
    std::optional<wheel_leg::WheelPowerModel> wheel_power_;
    std::optional<wheel_leg::JointVector> held_torque_;
    InputInterface<wheel_leg::JointVector> position_, velocity_;
    InputInterface<Eigen::Vector3d> gravity_, gyro_, acceleration_;
    InputInterface<double> recovery_yaw_;
    InputInterface<bool> control_ready_;
    InputInterface<int> ready_blockers_;
    InputInterface<bool> control_enable_;
    InputInterface<rmcs_description::BaseLink::DirectionVector> control_velocity_;
    InputInterface<double> control_height_;
    InputInterface<rmcs_msgs::ChassisMode> control_mode_;
    InputInterface<std::size_t> reset_count_, jump_request_count_, auto_jump_request_count_,
        remote_jump_request_count_, update_count_;
    InputInterface<double> front_tof_distance_;
    InputInterface<std::uint64_t> front_tof_steady_ns_;
    InputInterface<double> chassis_height_tof_;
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
    OutputInterface<bool> jump_active_;
    OutputInterface<double> jump_apex_, jump_elapsed_;
    OutputInterface<bool> auto_jump_armed_;
    OutputInterface<double> auto_jump_distance_, auto_jump_trigger_distance_, auto_jump_pred_speed_,
        auto_jump_remaining_s_;
    OutputInterface<std::size_t> auto_jump_trigger_count_;
    OutputInterface<wheel_leg::JointVector> applied_action_;
    OutputInterface<int> state_;
    OutputInterface<bool> recovery_yaw_active_, recovery_capture_ready_;
    OutputInterface<int> recovery_phase_, recovery_fault_, recovery_blockers_;
    OutputInterface<int> recovery_reversals_;
    OutputInterface<double> recovery_direction_;
    OutputInterface<bool> step_up_active_;
    OutputInterface<int> step_up_phase_;
    OutputInterface<std::size_t> step_up_complete_count_;

    bool fault_ = false, have_target_ = false, jump_requests_enabled_ = true;
    wheel_leg::JointVector accepted_target_{}, pending_history_{};
    const LegPd leg_pd_;
    const LegPd jump_leg_pd_;
    const double jump_pd_ramp_up_s_, jump_pd_ramp_down_s_;
    double jump_pd_blend_ = 0.;
    std::optional<double> last_pd_time_;
    std::size_t last_reset_count_ = 0, last_jump_request_count_ = 0,
                last_auto_jump_request_count_ = 0, last_remote_jump_request_count_ = 0,
                accepted_sequence_ = 0;
    std::size_t ticks_since_action_ = 0, drive_loss_ticks_ = 0;
    std::optional<std::size_t> last_pd_tick_, last_command_tick_;
    wheel_leg::JumpCommand jump_;
    wheel_leg::AutoStepJump auto_step_jump_;
    wheel_leg::StepUpController step_up_;
    const wheel_leg::JointReferenceRecoveryConfig recovery_config_;
    wheel_leg::JointReferenceRecoveryController recovery_{recovery_config_};
    wheel_leg::ClosedChainSupportObserver support_observer_{
        wheel_leg::recovery_leg_geometry(), .005};
    bool recovery_started_ = false;
    bool recovery_start_rear_plant_ = false;
    std::optional<std::size_t> last_yaw_warning_;
    std::optional<std::size_t> waiting_since_tick_, last_ready_warning_;
    double moving_jump_vx_max_ = wheel_leg::jump_policy::kMovingVxMax;
    double policy_yaw_limit_ = wheel_leg::jump_policy::kYawLimit;
    double jump_velocity_ = 0.;
    double jump_vx_rate_ = 2.;
    double jump_overtravel_ = wheel_leg::jump_policy::kOvertravel;
    bool jump_exit_on_landing_ = false;
    bool jump_airborne_seen_ = false;
    bool jump_touchdown_seen_ = false;
    double jump_accel_norm_ = 9.81;
    double jump_landing_settle_s_ = 0.08;
    double jump_landing_settle_acc_s_ = 0.;
    std::optional<double> last_jump_update_time_;
};

} // namespace rmcs_core::controller::chassis

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::controller::chassis::WheelLegController, rmcs_executor::Component)
