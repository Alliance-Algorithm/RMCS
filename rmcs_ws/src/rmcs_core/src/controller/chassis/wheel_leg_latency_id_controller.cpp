#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

#include <eigen3/Eigen/Core>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/wheel_leg_rl_state.hpp>
#include <rmcs_utility/rclcpp/node_mixin.hpp>

#include "wheel_leg/control_data/jump_policy.hpp"
#include "wheel_leg/joint_control.hpp"
#include "wheel_leg/joint_coordinates.hpp"

namespace rmcs_core::controller::chassis {

/**
 * @brief Safe, bounded torque-excitation controller for segmented latency & actuator ID.
 *
 * Replaces WheelLegController while keeping the full v27 component stack (including 50 Hz
 * shadow RL inference) active to preserve realistic CPU and bus load.
 *
 * Modes (parameter `mode`):
 *  - passive_baseline  : shadow RL inference + zero/gentle-hold torque for 60 s pure comms/CPU ID
 *  - leg_prbs          : soft PD posture hold + safe step/PRBS torque on leg joint(s) (DM8009)
 *  - wheel_prbs        : soft leg hold + pre-spun PRBS/step & standstill backlash steps (M3508)
 *  - full_auto_sequence: runs passive -> 4 legs -> 2 wheels automatically in one capture
 */
class WheelLegLatencyIdController
    : public rmcs_executor::Component
    , public rclcpp::Node
    , public rmcs_utility::NodeMixin {
public:
    enum class Mode { kPassiveBaseline, kLegPrbs, kWheelPrbs, kFullAutoSequence };

    WheelLegLatencyIdController()
        : Node{get_component_name(), node::options()} {
        mode_ = parse_mode(node::param_or<std::string>("mode", "passive_baseline"));
        target_axis_ = parse_axis(node::param_or<std::string>("target_axis", "all"));
        pd_divisor_ = static_cast<std::size_t>(std::max<int>(1, node::param_or<int>("pd_divisor", 5)));
        passive_zero_torque_ = node::param_or<bool>("passive_zero_torque", false);

        leg_hold_kp_ = node::param_or<double>("leg_hold_kp", 25.0);
        leg_hold_kd_ = node::param_or<double>("leg_hold_kd", 1.5);
        leg_excite_amp_nm_ = node::param_or<double>("leg_excite_amplitude_nm", 2.5);
        max_leg_torque_nm_ = node::param_or<double>("max_leg_torque_nm", 12.0);
        max_leg_vel_rad_s_ = node::param_or<double>("max_leg_velocity_rad_s", 10.0);
        leg_hinge_margin_rad_ = node::param_or<double>("leg_hinge_margin_rad", 0.12);

        wheel_preload_rad_s_ = node::param_or<double>("wheel_preload_rad_s", 6.0);
        wheel_preload_kp_ = node::param_or<double>("wheel_preload_kp", 0.18);
        wheel_excite_amp_nm_ = node::param_or<double>("wheel_excite_amplitude_nm", 1.2);
        wheel_backlash_step_nm_ = node::param_or<double>("wheel_backlash_step_nm", 1.0);
        max_wheel_torque_nm_ = node::param_or<double>("max_wheel_torque_nm", 2.5);
        max_wheel_vel_rad_s_ = node::param_or<double>("max_wheel_velocity_rad_s", 30.0);

        prbs_bit_ms_ = static_cast<std::size_t>(std::max<int>(5, node::param_or<int>("prbs_bit_ms", 25)));
        stage_duration_s_ = node::param_or<double>("stage_duration_s", 12.0);
        passive_duration_s_ = node::param_or<double>("passive_duration_s", 15.0);

        if (max_leg_torque_nm_ > wheel_leg::kLegTorqueLimit || max_leg_torque_nm_ <= 0.
            || max_wheel_torque_nm_ > wheel_leg::kWheelTorqueLimit || max_wheel_torque_nm_ <= 0.)
            throw std::invalid_argument("Latency ID torque limits out of mechanical range");

        register_input("/wheel_leg/state/position", position_);
        register_input("/wheel_leg/state/velocity", velocity_);
        register_input("/wheel_leg/state/gravity", gravity_);
        register_input("/wheel_leg/imu/angular_velocity", gyro_);
        register_input("/wheel_leg/control_ready", control_ready_);
        register_input("/chassis/control_enable", control_enable_);
        register_input("/chassis/reset_count", reset_count_);
        register_input("/predefined/update_count", update_count_);
        register_input("/predefined/update_rate", update_rate_);
        register_input("/wheel_leg/rl/valid", policy_valid_, false);
        register_input("/wheel_leg/rl/healthy", healthy_, false);
        register_input("/wheel_leg/rl/action_seq", action_sequence_, false);
        register_input("/wheel_leg/rl/policy_rate", policy_rate_, false);

        for (std::size_t i = 0; i < wheel_leg::kJointNames.size(); ++i) {
            const auto name = std::string{wheel_leg::kJointNames[i]};
            register_output(
                "/wheel_leg/" + name + "/control_torque", torque_[i],
                std::numeric_limits<double>::quiet_NaN());
        }

        // Standard interfaces consumed by WheelLegObservation / WheelLegMirror / Recorder
        register_output("/wheel_leg/rl/input/enable", policy_enable_, false);
        register_output("/wheel_leg/rl/input/command", policy_command_, Eigen::Vector3d::Zero());
        register_output(
            "/wheel_leg/rl/input/height", policy_height_, wheel_leg::jump_policy::kStandingHeight);
        register_output("/wheel_leg/jump/active", jump_active_, false);
        register_output("/wheel_leg/jump/apex", jump_apex_, 0.46);
        register_output("/wheel_leg/jump/elapsed", jump_elapsed_, 0.);
        register_output("/wheel_leg/rl/applied_action", applied_action_, wheel_leg::JointVector{});
        register_output("/wheel_leg/rl/action_applied", action_applied_, false);
        register_output(
            "/wheel_leg/rl/state", state_, static_cast<int>(rmcs_msgs::WheelLegRlState::kIdle));
        register_output("/wheel_leg/recovery/phase", recovery_phase_, 0);
        register_output("/wheel_leg/recovery/fault", recovery_fault_, 0);
        register_output("/wheel_leg/recovery/capture_blockers", recovery_blockers_, 0);
        register_output("/wheel_leg/recovery/capture_ready", recovery_capture_ready_, false);
        register_output("/wheel_leg/recovery/yaw_align_active", recovery_yaw_active_, false);
        register_output("/wheel_leg/recovery/direction_reversals", recovery_reversals_, 0);
        register_output("/wheel_leg/recovery/rotation_direction", recovery_direction_, 0.);

        // Latency ID specific diagnostic outputs
        register_output("/wheel_leg/diag/pd_applied_steady_ns", pd_applied_steady_ns_, std::uint64_t{0});
        register_output("/wheel_leg/diag/pd_seq", pd_seq_, std::uint64_t{0});
        register_output("/wheel_leg/latency_id/phase", excite_phase_, 0);
        register_output("/wheel_leg/latency_id/axis", excite_axis_, -1);
        register_output("/wheel_leg/latency_id/excite_torque", excite_cmd_nm_, 0.);
    }

    void update() override {
        if (*reset_count_ != last_reset_count_) {
            last_reset_count_ = *reset_count_;
            reset();
            fault_ = false;
        }
        if (!*control_enable_ || fault_) {
            if (active_ || *state_ != static_cast<int>(rmcs_msgs::WheelLegRlState::kIdle))
                reset();
            return;
        }

        if (!active_) {
            if (*state_ == static_cast<int>(rmcs_msgs::WheelLegRlState::kIdle)) {
                *state_ = static_cast<int>(rmcs_msgs::WheelLegRlState::kWaiting);
                node::info(
                    "WheelLegLatencyIdController arming: writing 0 Nm to enable DM motors and "
                    "waiting for control_ready");
            }
            if (!*control_ready_ || !valid_feedback()) {
                // Must write finite 0.0 Nm (not NaN) so DmMotor sends 0xFC enable frames.
                write_zero_torque();
                return;
            }
            active_ = true;
            drive_loss_ticks_ = 0;
            start_tick_ = *update_count_;
            last_pd_tick_.reset();
            capture_safe_hold_pose();
            *policy_enable_ = true; // Keep 50 Hz RL shadow inference running for realistic CPU load
            *state_ = static_cast<int>(rmcs_msgs::WheelLegRlState::kRunning);
            lfsr_ = 0x5A3Cu;
            last_prbs_bit_index_ = std::numeric_limits<std::size_t>::max();
            node::info(
                "WheelLegLatencyIdController armed: mode={} axis={} hold=[{:.3f},{:.3f},{:.3f},{:.3f}]",
                static_cast<int>(mode_), target_axis_, hold_q_[0], hold_q_[1], hold_q_[2],
                hold_q_[3]);
        } else if (!valid_feedback()) {
            trip_fault("wheel-leg state feedback invalid during latency ID");
            return;
        } else if (!*control_ready_) {
            write_zero_torque();
            if (++drive_loss_ticks_ >= kDriveLossTicks)
                trip_fault("drive or IMU readiness lost during latency ID");
            return;
        } else {
            drive_loss_ticks_ = 0;
        }

        if (!check_safety_limits())
            return;

        if (!last_pd_tick_ || *update_count_ - *last_pd_tick_ >= pd_divisor_) {
            compute_and_write_torque();
            last_pd_tick_ = *update_count_;
        }
    }

private:
    static Mode parse_mode(const std::string& s) {
        if (s == "passive_baseline")
            return Mode::kPassiveBaseline;
        if (s == "leg_prbs")
            return Mode::kLegPrbs;
        if (s == "wheel_prbs")
            return Mode::kWheelPrbs;
        if (s == "full_auto_sequence")
            return Mode::kFullAutoSequence;
        throw std::invalid_argument("Unknown latency ID mode: " + s);
    }

    static int parse_axis(const std::string& s) {
        if (s == "all")
            return -1;
        if (s == "left_hip" || s == "left_hip_joint")
            return 0;
        if (s == "left_knee" || s == "left_knee_joint")
            return 1;
        if (s == "right_hip" || s == "right_hip_joint")
            return 2;
        if (s == "right_knee" || s == "right_knee_joint")
            return 3;
        if (s == "left_wheel")
            return 4;
        if (s == "right_wheel")
            return 5;
        throw std::invalid_argument("Unknown latency ID target_axis: " + s);
    }

    static std::uint64_t steady_ns() noexcept {
        return static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch())
                .count());
    }

    void reset() {
        active_ = false;
        drive_loss_ticks_ = 0;
        last_pd_tick_.reset();
        *policy_enable_ = false;
        *state_ = static_cast<int>(rmcs_msgs::WheelLegRlState::kIdle);
        *excite_phase_ = 0;
        *excite_axis_ = -1;
        *excite_cmd_nm_ = 0.;
        write_disabled();
    }

    void write_disabled() {
        for (auto& out : torque_)
            *out = std::numeric_limits<double>::quiet_NaN();
    }

    void write_zero_torque() {
        for (auto& out : torque_)
            *out = 0.0;
    }

    void trip_fault(const std::string& reason) {
        node::error("WheelLegLatencyIdController FAULT TRIPPED: {}", reason);
        reset();
        fault_ = true;
    }

    bool valid_feedback() const {
        return std::ranges::all_of(*position_, [](double v) { return std::isfinite(v); })
            && std::ranges::all_of(*velocity_, [](double v) { return std::isfinite(v); })
            && gravity_->allFinite() && std::abs(gravity_->squaredNorm() - 1.) <= 1e-3
            && gyro_->allFinite();
    }

    void capture_safe_hold_pose() {
        const auto& q = *position_;
        for (int i = 0; i < 4; ++i)
            hold_q_[i] = q[i];
        // Pull relative hinge angle comfortably inside kRunningTorqueBounds if near either stop.
        for (int side = 0; side < 2; ++side) {
            const int hip = 2 * side, knee = hip + 1;
            const double sign = side == 0 ? 1. : -1.;
            const double lo = wheel_leg::kRunningTorqueBounds[side][0] + leg_hinge_margin_rad_;
            const double hi = wheel_leg::kRunningTorqueBounds[side][1] - leg_hinge_margin_rad_;
            const double rel = sign * (hold_q_[knee] - hold_q_[hip]);
            const double clamped = std::clamp(rel, lo, hi);
            const double delta = clamped - rel;
            hold_q_[hip] -= 0.5 * sign * delta;
            hold_q_[knee] += 0.5 * sign * delta;
        }
    }

    bool check_safety_limits() {
        const auto& q = *position_;
        const auto& dq = *velocity_;
        for (int i = 0; i < 4; ++i) {
            if (std::abs(dq[i]) > max_leg_vel_rad_s_) {
                trip_fault("leg velocity limit exceeded on axis " + std::to_string(i));
                return false;
            }
        }
        for (int i = 4; i < 6; ++i) {
            if (std::abs(dq[i]) > max_wheel_vel_rad_s_) {
                trip_fault("wheel velocity limit exceeded on axis " + std::to_string(i));
                return false;
            }
        }
        // Check mechanical hinge stops when actively exciting legs.
        for (int side = 0; side < 2; ++side) {
            const int hip = 2 * side, knee = hip + 1;
            const double sign = side == 0 ? 1. : -1.;
            const double rel = sign * (q[knee] - q[hip]);
            if (rel < wheel_leg::kRunningTorqueBounds[side][0] - 0.05
                || rel > wheel_leg::kRunningTorqueBounds[side][1] + 0.05) {
                trip_fault("leg relative hinge angle outside safe mechanical bounds");
                return false;
            }
        }
        return true;
    }

    double prbs_sign(std::size_t elapsed_ms) {
        const std::size_t bit_index = elapsed_ms / prbs_bit_ms_;
        if (bit_index != last_prbs_bit_index_) {
            last_prbs_bit_index_ = bit_index;
            // 16-bit maximal-length LFSR (taps 16, 14, 13, 11)
            const std::uint16_t bit =
                ((lfsr_ >> 0) ^ (lfsr_ >> 2) ^ (lfsr_ >> 3) ^ (lfsr_ >> 5)) & 1u;
            lfsr_ = static_cast<std::uint16_t>((lfsr_ >> 1) | (bit << 15));
        }
        return (lfsr_ & 1u) ? 1.0 : -1.0;
    }

    // Alternating crisp step pulses (first 3 s) then PRBS (rest of stage) for both Td and tau ID.
    double excitation_waveform(double stage_t_s, double amplitude_nm) {
        if (stage_t_s < 1.0)
            return 0.0; // 1 s settle before excitation
        if (stage_t_s < 4.0) {
            // Crisp 250 ms alternating step pulses separated by 250 ms zero
            const int slot = static_cast<int>((stage_t_s - 1.0) / 0.25);
            if (slot % 2 == 1)
                return 0.0;
            return ((slot / 2) % 2 == 0) ? amplitude_nm : -amplitude_nm;
        }
        const auto elapsed_ms = static_cast<std::size_t>((stage_t_s - 4.0) * 1000.0);
        return amplitude_nm * prbs_sign(elapsed_ms);
    }

    void compute_and_write_torque() {
        const double rate = (*update_rate_ > 0.) ? *update_rate_ : 1000.0;
        const double elapsed_s = static_cast<double>(*update_count_ - start_tick_) / rate;
        const auto& q = *position_;
        const auto& dq = *velocity_;

        wheel_leg::JointVector model_torque{};
        int phase = 0; // 0=passive, 1=leg_step_prbs, 2=wheel_prespun_prbs, 3=wheel_backlash_step, 9=done
        int active_axis = -1;
        double excite_nm = 0.0;

        auto apply_leg_hold = [&]() {
            for (int i = 0; i < 4; ++i) {
                const double tau = leg_hold_kp_ * (hold_q_[i] - q[i]) - leg_hold_kd_ * dq[i];
                model_torque[i] = std::clamp(tau, -max_leg_torque_nm_, max_leg_torque_nm_);
            }
        };

        auto run_wheel_stage = [&](int axis, double stage_t_s) {
            apply_leg_hold();
            active_axis = axis;
            const double split_s = std::max(4.0, stage_duration_s_ * 0.65);
            if (stage_t_s < split_s) {
                phase = 2; // Pre-spun backlash-free PRBS + steps
                const double ramp = std::clamp(stage_t_s / 1.0, 0.0, 1.0);
                const double base_tau = wheel_preload_kp_ * (wheel_preload_rad_s_ * ramp - dq[axis]);
                excite_nm = (stage_t_s >= 1.5) ? excitation_waveform(stage_t_s - 0.5, wheel_excite_amp_nm_) : 0.0;
                model_torque[axis] =
                    std::clamp(base_tau + excite_nm, -max_wheel_torque_nm_, max_wheel_torque_nm_);
            } else {
                phase = 3; // Standstill / zero-crossing backlash step pulses
                const double local_t = stage_t_s - split_s;
                if (local_t < 1.2) {
                    // Gently brake wheel to zero before backlash steps
                    model_torque[axis] = std::clamp(-0.25 * dq[axis], -1.0, 1.0);
                } else {
                    const double pulse_t = std::fmod(local_t - 1.2, 0.60);
                    const int pulse_idx = static_cast<int>((local_t - 1.2) / 0.60);
                    if (pulse_t < 0.15) {
                        excite_nm = (pulse_idx % 2 == 0) ? wheel_backlash_step_nm_ : -wheel_backlash_step_nm_;
                        model_torque[axis] =
                            std::clamp(excite_nm, -max_wheel_torque_nm_, max_wheel_torque_nm_);
                    } else {
                        model_torque[axis] = std::clamp(-0.20 * dq[axis], -1.0, 1.0);
                    }
                }
            }
        };

        switch (mode_) {
        case Mode::kPassiveBaseline:
            phase = 0;
            if (!passive_zero_torque_)
                apply_leg_hold();
            break;
        case Mode::kLegPrbs: {
            apply_leg_hold();
            if (target_axis_ >= 0 && target_axis_ < 4) {
                active_axis = target_axis_;
                phase = 1;
                excite_nm = excitation_waveform(elapsed_s, leg_excite_amp_nm_);
                model_torque[active_axis] = std::clamp(
                    model_torque[active_axis] + excite_nm, -max_leg_torque_nm_, max_leg_torque_nm_);
            } else {
                const int idx = static_cast<int>(elapsed_s / stage_duration_s_);
                if (idx < 4) {
                    active_axis = idx;
                    phase = 1;
                    const double stage_t = elapsed_s - idx * stage_duration_s_;
                    excite_nm = excitation_waveform(stage_t, leg_excite_amp_nm_);
                    model_torque[active_axis] = std::clamp(
                        model_torque[active_axis] + excite_nm, -max_leg_torque_nm_, max_leg_torque_nm_);
                } else {
                    phase = 9;
                }
            }
            break;
        }
        case Mode::kWheelPrbs: {
            if (target_axis_ == 4 || target_axis_ == 5) {
                run_wheel_stage(target_axis_, elapsed_s);
            } else {
                const int idx = static_cast<int>(elapsed_s / stage_duration_s_);
                if (idx < 2) {
                    run_wheel_stage(4 + idx, elapsed_s - idx * stage_duration_s_);
                } else {
                    apply_leg_hold();
                    phase = 9;
                }
            }
            break;
        }
        case Mode::kFullAutoSequence: {
            if (elapsed_s < passive_duration_s_) {
                phase = 0;
                if (!passive_zero_torque_)
                    apply_leg_hold();
            } else {
                const double t = elapsed_s - passive_duration_s_;
                const int idx = static_cast<int>(t / stage_duration_s_);
                const double stage_t = t - idx * stage_duration_s_;
                if (idx < 4) {
                    apply_leg_hold();
                    active_axis = idx;
                    phase = 1;
                    excite_nm = excitation_waveform(stage_t, leg_excite_amp_nm_);
                    model_torque[active_axis] = std::clamp(
                        model_torque[active_axis] + excite_nm, -max_leg_torque_nm_, max_leg_torque_nm_);
                } else if (idx < 6) {
                    run_wheel_stage(idx, stage_t);
                } else {
                    apply_leg_hold();
                    phase = 9;
                }
            }
            break;
        }
        }

        // Apply existing mechanical hinge protection and convert model torque -> motor torque.
        const auto motor_cmd = wheel_leg::limit_torque(model_torque, q);
        for (std::size_t i = 0; i < 6; ++i)
            *torque_[i] = motor_cmd[i];

        *excite_phase_ = phase;
        *excite_axis_ = active_axis;
        *excite_cmd_nm_ = excite_nm;
        *pd_applied_steady_ns_ = steady_ns();
        ++(*pd_seq_);
    }

    Mode mode_ = Mode::kPassiveBaseline;
    int target_axis_ = -1;
    std::size_t pd_divisor_ = 5;
    bool passive_zero_torque_ = false;
    double leg_hold_kp_ = 25.0, leg_hold_kd_ = 1.5;
    double leg_excite_amp_nm_ = 2.5, max_leg_torque_nm_ = 12.0, max_leg_vel_rad_s_ = 10.0;
    double leg_hinge_margin_rad_ = 0.12;
    double wheel_preload_rad_s_ = 6.0, wheel_preload_kp_ = 0.18;
    double wheel_excite_amp_nm_ = 1.2, wheel_backlash_step_nm_ = 1.0;
    double max_wheel_torque_nm_ = 2.5, max_wheel_vel_rad_s_ = 30.0;
    std::size_t prbs_bit_ms_ = 25;
    double stage_duration_s_ = 12.0, passive_duration_s_ = 15.0;

    InputInterface<wheel_leg::JointVector> position_, velocity_;
    InputInterface<Eigen::Vector3d> gravity_, gyro_;
    InputInterface<bool> control_ready_, control_enable_;
    InputInterface<std::size_t> reset_count_, update_count_;
    InputInterface<double> update_rate_;
    InputInterface<bool> policy_valid_, healthy_;
    InputInterface<std::size_t> action_sequence_;
    InputInterface<double> policy_rate_;

    std::array<OutputInterface<double>, 6> torque_;
    OutputInterface<bool> policy_enable_, action_applied_;
    OutputInterface<Eigen::Vector3d> policy_command_;
    OutputInterface<double> policy_height_;
    OutputInterface<bool> jump_active_;
    OutputInterface<double> jump_apex_, jump_elapsed_;
    OutputInterface<wheel_leg::JointVector> applied_action_;
    OutputInterface<int> state_;
    OutputInterface<bool> recovery_yaw_active_, recovery_capture_ready_;
    OutputInterface<int> recovery_phase_, recovery_fault_, recovery_blockers_;
    OutputInterface<int> recovery_reversals_;
    OutputInterface<double> recovery_direction_;

    OutputInterface<std::uint64_t> pd_applied_steady_ns_, pd_seq_;
    OutputInterface<int> excite_phase_, excite_axis_;
    OutputInterface<double> excite_cmd_nm_;

    static constexpr std::size_t kDriveLossTicks = 100;

    bool active_ = false, fault_ = false;
    std::size_t last_reset_count_ = 0, start_tick_ = 0, drive_loss_ticks_ = 0;
    std::optional<std::size_t> last_pd_tick_;
    std::array<double, 4> hold_q_{};
    std::uint16_t lfsr_ = 0x5A3Cu;
    std::size_t last_prbs_bit_index_ = std::numeric_limits<std::size_t>::max();
};

} // namespace rmcs_core::controller::chassis

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::chassis::WheelLegLatencyIdController, rmcs_executor::Component)
