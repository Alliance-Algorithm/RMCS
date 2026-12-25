#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>

namespace rmcs_core::controller::chassis::wheel_leg {

// Forward-TOF automatic 20 cm step-jump trigger verified in closed-loop 3D MuJoCo (V31),
// including oblique approaches (±25 deg), real-world 23 Hz/20 ms TOF latency, and late arming.
// Tracks forward TOF with wheel-odometry inter-frame dead-reckoning, 2-frame consistency glitch
// rejection, decel-safe wheel-slip overshoot suppression, optional front-downward height-TOF
// nose-over-step veto, and variable-speed trapezoidal lead prediction:
//   v_eff = 0.55 * v_wheel_eff + 0.45 * max(0, vx_cmd)
//   d_trigger = max(kMinTriggerTofM, v_eff * delay_s + distance_margin_m - kChassisFrontX)
class AutoStepJump {
public:
    struct Config {
        bool enabled = false;
        double window_s = 3.0;
        double delay_s = 0.435;
        double distance_margin_m = 0.170;
        double min_vx = 1.15;
    };

    static constexpr double kChassisFrontX = 0.2915;
    static constexpr double kWheelRadius = 0.06;

    explicit AutoStepJump(Config config)
        : config_(config) {
        if (!std::isfinite(config_.window_s) || config_.window_s <= 0. || config_.window_s > 30.)
            throw std::invalid_argument("auto_jump_window_s must be finite in (0, 30]");
        if (!std::isfinite(config_.delay_s) || config_.delay_s <= 0. || config_.delay_s > 2.0)
            throw std::invalid_argument("auto_jump_delay_s must be finite in (0, 2]");
        if (!std::isfinite(config_.distance_margin_m) || config_.distance_margin_m < -0.20
            || config_.distance_margin_m > 1.0)
            throw std::invalid_argument("auto_jump_distance_m must be finite in [-0.20, 1.0]");
        if (!std::isfinite(config_.min_vx) || config_.min_vx < 0. || config_.min_vx > 2.7)
            throw std::invalid_argument("auto_jump_min_vx must be finite in [0, 2.7]");
    }

    static double wheel_forward_speed(double left_wheel_vel, double right_wheel_vel) {
        return 0.5 * (left_wheel_vel - right_wheel_vel) * kWheelRadius;
    }

    bool enabled() const { return config_.enabled; }
    bool armed() const { return armed_; }
    double predicted_distance() const { return pred_dist_; }
    double trigger_distance() const { return trigger_dist_; }
    double predicted_speed() const { return pred_speed_; }
    double remaining_window_s() const { return remaining_s_; }

    void reset() {
        armed_ = false;
        arm_time_ = 0.;
        last_tof_stamp_.reset();
        last_raw_tof_.reset();
        last_valid_tof_time_.reset();
        last_update_time_.reset();
        track_dist_ = std::numeric_limits<double>::quiet_NaN();
        pred_dist_ = std::numeric_limits<double>::quiet_NaN();
        trigger_dist_ = std::numeric_limits<double>::quiet_NaN();
        pred_speed_ = 0.;
        wheel_vx_filt_ = 0.;
        wheel_vx_initialized_ = false;
        vx_cmd_filt_ = 0.;
        vx_cmd_initialized_ = false;
        consecutive_valid_ = 0;
        remaining_s_ = 0.;
    }

    void arm(double now) {
        if (!config_.enabled || !std::isfinite(now))
            return;
        armed_ = true;
        arm_time_ = now;
        remaining_s_ = config_.window_s;
    }

    void disarm() {
        armed_ = false;
        remaining_s_ = 0.;
    }

    bool update(
        double now, double tof_distance, std::uint64_t tof_stamp_ns, double wheel_vx, double vx_cmd,
        double vy_cmd, double wz_cmd, double policy_height, double gravity_z, double gyro_norm,
        bool is_spinning, bool jump_active, bool step_up_active,
        double chassis_height_tof = std::numeric_limits<double>::quiet_NaN()) {
        if (!config_.enabled) {
            reset();
            return false;
        }
        if (!std::isfinite(now))
            return false;

        const double dt = last_update_time_ ? std::clamp(now - *last_update_time_, 0., 0.05) : 0.;
        last_update_time_ = now;

        const double wheel_vx_raw = std::isfinite(wheel_vx) ? wheel_vx : 0.;
        if (!wheel_vx_initialized_) {
            wheel_vx_filt_ = wheel_vx_raw;
            wheel_vx_initialized_ = true;
        } else {
            wheel_vx_filt_ += (dt / (kWheelVxFilterTauS + dt)) * (wheel_vx_raw - wheel_vx_filt_);
        }
        const double wheel_vx_safe = wheel_vx_filt_;

        const double vx_cmd_safe = std::isfinite(vx_cmd) ? vx_cmd : 0.;
        if (!vx_cmd_initialized_) {
            vx_cmd_filt_ = vx_cmd_safe;
            vx_cmd_initialized_ = true;
        } else {
            vx_cmd_filt_ += (dt / (kVxCmdDecelTauS + dt)) * (vx_cmd_safe - vx_cmd_filt_);
        }
        const bool decelerating = (vx_cmd_filt_ - vx_cmd_safe) > kDecelDetectThreshold;

        update_tof_track(now, dt, tof_distance, tof_stamp_ns, wheel_vx_safe);

        // Suppress positive wheel-slip overshoot above vx_cmd on steady/accelerating approaches
        // without masking genuine momentum during active deceleration.
        double wheel_vx_eff = std::max(0., wheel_vx_safe);
        if (vx_cmd_safe > 0. && !decelerating)
            wheel_vx_eff = std::min(wheel_vx_eff, vx_cmd_safe + kMaxWheelVxOvershoot);

        const double v_eff =
            (1. - kCmdSpeedWeight) * wheel_vx_eff + kCmdSpeedWeight * std::max(0., vx_cmd_safe);
        pred_speed_ = v_eff;
        const double dh = std::clamp(
            std::isfinite(policy_height) ? policy_height - kHeightRefM : 0., 0., kHeightMaxDeltaM);
        trigger_dist_ = std::max(
            kMinTriggerTofM, v_eff * config_.delay_s + config_.distance_margin_m
                                 + kHeightDistSlope * dh - kChassisFrontX);

        if (!armed_) {
            remaining_s_ = 0.;
            return false;
        }
        if (jump_active || step_up_active || is_spinning) {
            disarm();
            return false;
        }

        const double elapsed = now - arm_time_;
        if (elapsed < 0. || elapsed >= config_.window_s) {
            disarm();
            return false;
        }
        remaining_s_ = config_.window_s - elapsed;

        const double min_cmd_vx = std::min(kMinCmdVx, config_.min_vx);
        const double min_wheel_vx = std::max(0., config_.min_vx - kMinWheelVxLag);
        if (!std::isfinite(vx_cmd) || !std::isfinite(vy_cmd) || !std::isfinite(wz_cmd)
            || !std::isfinite(gravity_z) || !std::isfinite(gyro_norm) || vx_cmd < min_cmd_vx
            || std::abs(vy_cmd) >= 1e-6 || std::abs(wz_cmd) > kMaxWzCmd
            || gravity_z >= -std::cos(kMaxTiltRad) || gyro_norm >= kMaxGyroNorm) {
            return false;
        }

        if (v_eff < config_.min_vx || wheel_vx_safe < min_wheel_vx)
            return false;

        if (!std::isfinite(pred_dist_))
            return false;

        // Front downward height-TOF veto: if the chassis nose (x ≈ +0.22 m) is already over the
        // step face (reading drops >8.5 cm below flat-ground expectation), refuse to trigger a late
        // jump into the riser.
        if (std::isfinite(chassis_height_tof) && std::isfinite(policy_height)) {
            const double expected_height_tof = policy_height - kHeightTofMountOffsetM;
            if (chassis_height_tof < expected_height_tof - kNoseOverStepDropM)
                return false;
        }

        const double d_late_min = std::max(kMinTriggerTofM, trigger_dist_ - kMaxLateMarginM);
        if (pred_dist_ >= d_late_min && pred_dist_ <= trigger_dist_) {
            disarm();
            return true;
        }
        return false;
    }

private:
    static constexpr double kHeightRefM = 0.230;
    static constexpr double kHeightMaxDeltaM = 0.075;
    static constexpr double kHeightDistSlope = -1.00;
    static constexpr double kHeightTofMountOffsetM = 0.095;
    static constexpr double kNoseOverStepDropM = 0.085;
    static constexpr double kTofMinValidM = 0.08;
    static constexpr double kTofMaxValidM = 2.00;
    static constexpr double kTofStaleTimeoutS = 0.22;
    static constexpr double kTofCanLatencyS = 0.010;
    static constexpr double kTofTrackAlpha = 0.85;
    static constexpr double kMaxStepJumpM = 0.35;
    static constexpr double kWheelVxFilterTauS = 0.015;
    static constexpr double kVxCmdDecelTauS = 0.15;
    static constexpr double kDecelDetectThreshold = 0.12;
    static constexpr double kMaxWheelVxOvershoot = 0.06;
    static constexpr double kCmdSpeedWeight = 0.45;
    static constexpr double kMinTriggerTofM = 0.12;
    static constexpr double kMaxLateMarginM = 0.15;
    static constexpr double kMinCmdVx = 0.60;
    static constexpr double kMinWheelVxLag = 0.55;
    static constexpr double kMaxWzCmd = 2.0;
    static constexpr double kMaxTiltRad = std::numbers::pi / 15.0;
    static constexpr double kMaxGyroNorm = 0.8;

    void update_tof_track(
        double now, double dt, double tof_distance, std::uint64_t tof_stamp_ns, double wheel_vx) {
        bool new_frame = false;
        if (tof_stamp_ns != 0) {
            new_frame = !last_tof_stamp_ || tof_stamp_ns != *last_tof_stamp_;
            if (new_frame)
                last_tof_stamp_ = tof_stamp_ns;
        } else if (std::isfinite(tof_distance)) {
            new_frame = !last_raw_tof_ || std::abs(tof_distance - *last_raw_tof_) > 1e-6;
        }

        if (new_frame) {
            const bool valid = std::isfinite(tof_distance) && tof_distance >= kTofMinValidM
                            && tof_distance <= kTofMaxValidM;
            if (valid) {
                last_raw_tof_ = tof_distance;
                const double d_meas = tof_distance - std::max(0., wheel_vx) * kTofCanLatencyS;
                if (consecutive_valid_ > 0 && std::isfinite(track_dist_)) {
                    if (std::abs(d_meas - track_dist_) <= kMaxStepJumpM) {
                        track_dist_ = kTofTrackAlpha * d_meas + (1. - kTofTrackAlpha) * track_dist_;
                        consecutive_valid_ = std::min(consecutive_valid_ + 1, 10);
                    } else {
                        track_dist_ = d_meas;
                        consecutive_valid_ = 1;
                    }
                } else {
                    track_dist_ = d_meas;
                    consecutive_valid_ = 1;
                }
                last_valid_tof_time_ = now;
            } else {
                last_raw_tof_.reset();
                if (!last_valid_tof_time_ || now < *last_valid_tof_time_
                    || now - *last_valid_tof_time_ > kTofStaleTimeoutS) {
                    track_dist_ = std::numeric_limits<double>::quiet_NaN();
                    consecutive_valid_ = 0;
                }
            }
        } else if (consecutive_valid_ > 0 && std::isfinite(track_dist_)) {
            if (last_valid_tof_time_ && now >= *last_valid_tof_time_
                && now - *last_valid_tof_time_ <= kTofStaleTimeoutS) {
                track_dist_ -= wheel_vx * dt;
            } else {
                track_dist_ = std::numeric_limits<double>::quiet_NaN();
                consecutive_valid_ = 0;
            }
        }

        pred_dist_ =
            consecutive_valid_ >= 2 ? track_dist_ : std::numeric_limits<double>::quiet_NaN();
    }

    Config config_;
    bool armed_ = false;
    double arm_time_ = 0.;
    std::optional<std::uint64_t> last_tof_stamp_;
    std::optional<double> last_raw_tof_;
    std::optional<double> last_valid_tof_time_;
    std::optional<double> last_update_time_;
    double track_dist_ = std::numeric_limits<double>::quiet_NaN();
    double pred_dist_ = std::numeric_limits<double>::quiet_NaN();
    double trigger_dist_ = std::numeric_limits<double>::quiet_NaN();
    double pred_speed_ = 0.;
    double wheel_vx_filt_ = 0.;
    bool wheel_vx_initialized_ = false;
    double vx_cmd_filt_ = 0.;
    bool vx_cmd_initialized_ = false;
    int consecutive_valid_ = 0;
    double remaining_s_ = 0.;
};

} // namespace rmcs_core::controller::chassis::wheel_leg
