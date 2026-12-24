#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <utility>

#include <eigen3/Eigen/Core>

#include "joint_control.hpp"
#include "joint_coordinates.hpp"

namespace rmcs_core::controller::chassis::wheel_leg {

// Impact-triggered deterministic 20 cm (+/-1 cm) 3-stage step-up maneuver verified in MuJoCo
// (V28 23 kg real2sim plant, 100% pass across 0.70-1.15 m/s and 19-21 cm steps, zero flat-ground
// false triggers):
//   0: kIdle         - RL running normally; monitors speed-armed impact signature.
//   1: kPushTorso    - Immediately cuts RL; vaults chassis belly onto the step top.
//   2: kLiftBackUp   - Holds knee extended (never folds early!) and swings leg up & back in
//                      common-mode until wheel bottom is confirmed strictly above the step top.
//   3: kRetractToCom - Smoothstep straight-line retract in body-frame (x_b, z_b) coordinates
//                      directly to under the chassis CoM at minimum height, then hands off
//                      directly to RL (policy_height = kHeightMin, vx = 0, follow mode).
// Default disabled in C++ (Config::enabled = false); opt in via YAML step_up_enabled: true.
class StepUpController {
public:
    enum class Phase : int {
        kIdle = 0,
        kPushTorso = 1,
        kLiftBackUp = 2,
        kRetractToCom = 3,
    };

    struct Config {
        bool enabled = false;
        double step_h_m = 0.20;
        double gas_ff_gain = 0.95;
        double min_trigger_speed = 0.65;
        double impact_pitch_deg = 11.0;
        double impact_wheel_lag_m = 0.075;
        double impact_wheel_lag_pitch_deg = 6.0;
        double impact_stall_vx = 0.40;
        double push_torque_cap = 1.2;
        double push_duration_s = 0.16;
        double lift_clearance_m = 0.065;
        double lift_min_clearance_m = 0.045;
        double lift_max_delta_rad = 1.15;
        double lift_timeout_s = 0.55;
        double retract_duration_s = 0.45;
        double retract_timeout_s = 0.75;
        double retract_wheel_tau_cap = 2.2;
        double com_target_x_b = -0.020;
        double com_target_z_b = -0.172;
        double settle_yaw_kp = 6.0;
        double leg_kp = 120.0;
        double leg_kd = 2.5;
        double leg_torque_limit = 30.0;
        double max_delta_rad = 1.32;
        double fold_rate_rad_s = 4.0;
        double swing_rate_rad_s = 4.0;
    };

    explicit StepUpController(Config config)
        : config_(config) {
        if (!std::isfinite(config_.step_h_m) || config_.step_h_m <= 0.05 || config_.step_h_m > 0.35
            || !std::isfinite(config_.gas_ff_gain) || config_.gas_ff_gain < 0.
            || config_.gas_ff_gain > 1.2 || !std::isfinite(config_.min_trigger_speed)
            || config_.min_trigger_speed < 0. || !std::isfinite(config_.push_duration_s)
            || config_.push_duration_s <= 0. || !std::isfinite(config_.lift_timeout_s)
            || config_.lift_timeout_s <= 0. || !std::isfinite(config_.retract_duration_s)
            || config_.retract_duration_s <= 0.05 || !std::isfinite(config_.retract_timeout_s)
            || config_.retract_timeout_s <= 0. || !std::isfinite(config_.retract_wheel_tau_cap)
            || config_.retract_wheel_tau_cap < 0.
            || config_.retract_wheel_tau_cap > kWheelTorqueLimit
            || !std::isfinite(config_.leg_kp) || config_.leg_kp <= 0.
            || !std::isfinite(config_.leg_kd) || config_.leg_kd < 0.
            || !std::isfinite(config_.leg_torque_limit) || config_.leg_torque_limit <= 0.
            || config_.leg_torque_limit > kLegTorqueLimit
            || !std::isfinite(config_.max_delta_rad) || config_.max_delta_rad <= kDeltaMin + 0.1
            || config_.max_delta_rad > kDeltaMax
            || !std::isfinite(config_.lift_max_delta_rad)
            || config_.lift_max_delta_rad <= kDeltaMin + 0.1
            || config_.lift_max_delta_rad > config_.max_delta_rad
            || !std::isfinite(config_.fold_rate_rad_s) || config_.fold_rate_rad_s <= 0.
            || !std::isfinite(config_.swing_rate_rad_s) || config_.swing_rate_rad_s <= 0.) {
            throw std::invalid_argument("Step-up configuration parameter out of bounds");
        }
    }

    bool enabled() const { return config_.enabled; }
    bool active() const { return phase_ != Phase::kIdle; }
    Phase phase() const { return phase_; }

    static const char* phase_name(Phase p) {
        switch (p) {
        case Phase::kIdle:
            return "IDLE";
        case Phase::kPushTorso:
            return "PUSH_TORSO";
        case Phase::kLiftBackUp:
            return "LIFT_BACK_UP";
        case Phase::kRetractToCom:
            return "RETRACT_TO_COM";
        }
        return "UNKNOWN";
    }

    void reset() {
        phase_ = Phase::kIdle;
        phase_time_s_ = 0.;
        det_count_ = 0;
        speed_armed_ = false;
        has_base_xw_ = false;
        base_xw_ = 0.;
        base_x_rel_step_ = 0.;
        lift_hold_delta_ = 1.15;
        retract_start_xb_ = -0.32;
        retract_start_zb_ = -0.04;
        target_common_ = 0.;
        target_delta_ = 0.5;
        target_legs_ = kPolicyReferenceLegs;
        monitor_time_s_ = 0.;
    }

    // Called at PD rate (200 Hz) while RL is running normally.
    // Returns true on the exact tick that step impact triggers deterministic takeover.
    bool observe_running(
        double dt, const JointVector& q, const JointVector& dq, const Eigen::Vector3d& gravity,
        double vx_cmd, double accel_x) {
        if (!config_.enabled || phase_ != Phase::kIdle)
            return false;
        monitor_time_s_ += dt;
        const double pitch_rad = pitch_from_gravity(gravity);
        const double pitch_deg = pitch_rad * (180.0 / std::numbers::pi);
        const double dl = q[1] - q[0];
        const double dr = q[2] - q[3];
        const double delta_avg = 0.5 * (dl + dr);
        const double common_avg = wrapped_common_avg(q);
        const auto [xw_b, zw_b] = wheel_fk_body(common_avg, delta_avg);

        const double wheel_vx = 0.5 * (dq[4] - dq[5]) * kWheelRadius;
        if (vx_cmd >= config_.min_trigger_speed && wheel_vx >= config_.min_trigger_speed * 0.75) {
            speed_armed_ = true;
        } else if (vx_cmd < 0.25) {
            speed_armed_ = false;
            det_count_ = 0;
        }

        // Capture nominal wheel-to-body offset during steady high-height approach before impact.
        if (std::abs(wheel_vx) >= 0.35 && std::abs(pitch_deg) < 10.0) {
            base_xw_ = has_base_xw_ ? (0.9 * base_xw_ + 0.1 * xw_b) : xw_b;
            has_base_xw_ = true;
        }

        if (!speed_armed_ || !has_base_xw_)
            return false;

        const bool stalled = (wheel_vx < config_.impact_stall_vx) || (accel_x < -4.5);
        const bool pitch_jump = pitch_deg > config_.impact_pitch_deg;
        const bool wheel_lag = (xw_b - base_xw_ < -config_.impact_wheel_lag_m)
                            && (pitch_deg > config_.impact_wheel_lag_pitch_deg);
        if (stalled && (pitch_jump || wheel_lag)) {
            ++det_count_;
        } else {
            det_count_ = std::max(0, det_count_ - 1);
        }

        if (det_count_ >= 2) {
            phase_ = Phase::kPushTorso;
            phase_time_s_ = 0.;
            det_count_ = 0;
            for (int i = 0; i < 4; ++i)
                target_legs_[i] = q[i];
            target_common_ = common_avg;
            target_delta_ = std::clamp(delta_avg, kDeltaMin, config_.max_delta_rad);
            // Place virtual step edge directly ahead of the wheel at impact (wx = -Rw).
            const auto [xw_w, zw_w] = body_to_world_xz(xw_b, zw_b, pitch_rad);
            (void)zw_w;
            base_x_rel_step_ = -kWheelRadius - xw_w;
            return true;
        }
        return false;
    }

    // Runs one deterministic PD control tick (200 Hz).
    // Returns true when the step-up sequence has finished and RL should resume at kHeightMin.
    bool update(
        double dt, const JointVector& q, const JointVector& dq, const Eigen::Vector3d& gravity,
        double gimbal_yaw_rad, JointVector& torque_out) {
        if (phase_ == Phase::kIdle)
            return true;

        phase_time_s_ += dt;
        const double pitch_rad = pitch_from_gravity(gravity);
        const double dl = q[1] - q[0];
        const double dr = q[2] - q[3];
        const double delta_avg = 0.5 * (dl + dr);
        const double common_avg = wrapped_common_avg(q);
        const auto [xw_b, zw_b] = wheel_fk_body(common_avg, delta_avg);
        const auto [xw_w, zw_w] = body_to_world_xz(xw_b, zw_b, pitch_rad);
        // Wheel-bottom clearance above the step surface assuming chassis belly rests on step.
        const double wheel_clear_est = kBellyHeightOffset + zw_w - kWheelRadius;

        // Gimbal-to-chassis follow yaw error (same convention as WheelLegChassisController).
        const double yaw_err = std::remainder(gimbal_yaw_rad, 2.0 * std::numbers::pi);

        JointVector target{};
        double wheel_tau_cap = kWheelTorqueLimit;
        double c_des = target_common_;
        double d_des = target_delta_;
        double c_rate = config_.swing_rate_rad_s;
        double d_rate = config_.fold_rate_rad_s;

        if (phase_ == Phase::kPushTorso) {
            // Stage 1: Vault chassis belly onto the step while wheel stays planted at step riser.
            base_x_rel_step_ = std::max(base_x_rel_step_, -kWheelRadius - xw_w);
            const double push_frac = std::min(1.0, phase_time_s_ / 0.25);
            c_des = 0.25 + 0.55 * push_frac;
            d_des = std::min(config_.max_delta_rad, 1.20 + 0.12 * push_frac);
            c_rate = std::min(4.5, config_.swing_rate_rad_s);
            d_rate = std::min(4.5, config_.fold_rate_rad_s);
            target[4] = +6.0;
            target[5] = -6.0;
            wheel_tau_cap = config_.push_torque_cap;
            if ((base_x_rel_step_ >= 0.14 && phase_time_s_ >= 0.10)
                || phase_time_s_ >= config_.push_duration_s) {
                phase_ = Phase::kLiftBackUp;
                phase_time_s_ = 0.;
                lift_hold_delta_ = std::clamp(delta_avg, 0.90, config_.lift_max_delta_rad);
            }
        } else if (phase_ == Phase::kLiftBackUp) {
            // Stage 2: NEVER fold knee early. Hold delta extended and swing common back & up
            // (pure common-mode rotation, zero riser drag) until wheel bottom is above step top.
            d_des = lift_hold_delta_;
            const double dist_hold = dist_from_delta(d_des);
            const double zw_des = config_.lift_clearance_m + kWheelRadius - kBellyHeightOffset;
            const double cos_ang_w = std::clamp(-zw_des / std::max(dist_hold, 0.16), -0.30, 1.0);
            const double ang_w_des = std::acos(cos_ang_w);
            c_des = std::clamp(ang_w_des - kWheelAngleOffset - pitch_rad, 1.15, 1.60);
            c_rate = config_.swing_rate_rad_s;
            d_rate = std::min(2.0, config_.fold_rate_rad_s);
            target[4] = 0.;
            target[5] = 0.;
            wheel_tau_cap = 0.5;
            if ((wheel_clear_est >= config_.lift_min_clearance_m && common_avg >= 1.10
                 && phase_time_s_ >= 0.08)
                || phase_time_s_ >= config_.lift_timeout_s) {
                phase_ = Phase::kRetractToCom;
                phase_time_s_ = 0.;
                retract_start_xb_ = xw_b;
                retract_start_zb_ = zw_b;
            }
        } else if (phase_ == Phase::kRetractToCom) {
            // Stage 3: Smoothstep straight-line retract in body coordinates directly to under
            // the chassis CoM at minimum height, then hand off straight to RL.
            const double s_lin = std::min(1.0, phase_time_s_ / config_.retract_duration_s);
            const double s = s_lin * s_lin * (3.0 - 2.0 * s_lin);
            const double x_des = retract_start_xb_ + s * (config_.com_target_x_b - retract_start_xb_);
            const double z_des = retract_start_zb_ + s * (config_.com_target_z_b - retract_start_zb_);
            const auto [c_ik, d_ik] = wheel_ik_body(x_des, z_des, config_.max_delta_rad);
            c_des = c_ik;
            d_des = d_ik;
            c_rate = config_.swing_rate_rad_s;
            d_rate = config_.fold_rate_rad_s;
            const double yaw_corr = std::clamp(config_.settle_yaw_kp * yaw_err, -3.0, 3.0);
            target[4] = -yaw_corr;
            target[5] = -yaw_corr;
            wheel_tau_cap = config_.retract_wheel_tau_cap;
            const double err_xb = std::abs(xw_b - config_.com_target_x_b);
            const double err_zb = std::abs(zw_b - config_.com_target_z_b);
            const double err_c = std::abs(common_avg - c_des);
            if ((s_lin >= 1.0 && err_xb < 0.018 && err_zb < 0.020 && err_c < 0.10)
                || phase_time_s_ >= config_.retract_timeout_s) {
                reset();
                return true;
            }
        }

        target_common_ += std::clamp(c_des - target_common_, -c_rate * dt, c_rate * dt);
        target_delta_ += std::clamp(d_des - target_delta_, -d_rate * dt, d_rate * dt);
        target_delta_ = std::clamp(target_delta_, kDeltaMin, config_.max_delta_rad);
        const LegVector q_leg{q[0], q[1], q[2], q[3]};
        target_legs_ = build_leg_from_mid_delta(target_common_, target_delta_, q_leg);
        for (int i = 0; i < 4; ++i)
            target[i] = target_legs_[i];

        const LegVector kp{config_.leg_kp, config_.leg_kp, config_.leg_kp, config_.leg_kp};
        const LegVector kd{config_.leg_kd, config_.leg_kd, config_.leg_kd, config_.leg_kd};
        auto torque = pd_torque(target, q, dq, kp, kd);
        torque[4] = std::clamp(torque[4], -wheel_tau_cap, wheel_tau_cap);
        torque[5] = std::clamp(torque[5], -wheel_tau_cap, wheel_tau_cap);

        // Gas-spring relative-knee feedforward (derived from gas_spring_model.json).
        if (config_.gas_ff_gain > 0.) {
            const double ff_l = gas_spring_hip_ff(dl) * config_.gas_ff_gain;
            const double ff_r = gas_spring_hip_ff(dr) * config_.gas_ff_gain;
            torque[0] += ff_l;
            torque[1] -= ff_l;
            torque[2] -= ff_r;
            torque[3] += ff_r;
        }

        // Softer upper mechanical hinge guard (0.05 rad margin) + configurable leg torque cap
        // before motor-frame sign conversion.
        for (int side = 0; side < 2; ++side) {
            const int hip = 2 * side, knee = hip + 1;
            const double sign = side == 0 ? 1. : -1.;
            const double rel = sign * (q[knee] - q[hip]);
            const double outward = sign * (torque[knee] - torque[hip]);
            if ((rel >= kMechanicalBounds[side][1] - 0.05 && outward > 0.)
                || (rel <= kMechanicalBounds[side][0] + 0.03 && outward < 0.)) {
                torque[hip] += sign * outward * 0.5;
                torque[knee] -= sign * outward * 0.5;
            }
        }
        const double leg_lim = config_.leg_torque_limit;
        for (int i = 0; i < 4; ++i)
            torque[i] = std::clamp(torque[i], -leg_lim, leg_lim);
        for (int i = 4; i < 6; ++i)
            torque[i] = std::clamp(torque[i], -kWheelTorqueLimit, kWheelTorqueLimit);
        torque_out = motor_torque(torque);
        return false;
    }

private:
    static constexpr double kWheelRadius = 0.06;
    static constexpr double kL1 = 0.21;
    static constexpr double kL2 = 0.25;
    static constexpr double kDeltaMin = -0.14;
    static constexpr double kDeltaMax = 1.42;
    static constexpr double kBellyHeightOffset = 0.183;
    static constexpr double kWheelAngleOffset = 0.045;
    static constexpr LegVector kPolicyReferenceLegs{
        -0.42, 0.13722330866417465, 0.42, -0.13721605817245947};
    static constexpr double kBaseMidL = 0.5 * (kPolicyReferenceLegs[0] + kPolicyReferenceLegs[1]);
    static constexpr double kBaseMidR = 0.5 * (kPolicyReferenceLegs[2] + kPolicyReferenceLegs[3]);

    // 33-point uniform LUT over delta in [-0.140893, +1.428276] rad from gas_spring_model.json.
    static constexpr double kLutDeltaMin = -0.1408932677945942;
    static constexpr double kLutDeltaMax = 1.4282761689185115;
    static constexpr std::array<double, 33> kHipFfLut{
        11.6406, 12.4793, 13.3301, 14.1874, 15.0455, 15.8987, 16.7412, 17.5675, 18.3723,
        18.8912, 18.9006, 18.9426, 18.9450, 18.8629, 18.8434, 18.7441, 18.6001, 18.3920,
        18.1027, 17.7388, 17.3740, 17.0429, 16.6609, 16.2274, 15.7735, 15.3736, 15.0380,
        13.8256, 5.3803,  3.6897,  3.6537,  3.6110,  3.5617};

    // 29-point uniform LUT over inner knee angle beta in [40, 110] deg -> delta (rad).
    static constexpr std::array<double, 29> kBetaToDeltaLut{
        -0.14089, -0.06820, 0.00156, 0.06883, 0.13397, 0.19726, 0.25894, 0.31921, 0.37826, 0.43621,
        0.49319,  0.54932,  0.60467, 0.65932, 0.71336, 0.76683, 0.81978, 0.87228, 0.92435, 0.97603,
        1.02736,  1.07837,  1.12908, 1.17952, 1.22970, 1.27965, 1.32939, 1.37892, 1.42828};

    static double wrap_pi(double x) { return std::remainder(x, 2.0 * std::numbers::pi); }

    static double wrapped_common_avg(const JointVector& q) {
        const double c_l = wrap_pi(0.5 * (q[0] + q[1]) - kBaseMidL);
        const double c_r = wrap_pi(kBaseMidR - 0.5 * (q[2] + q[3]));
        return c_l + 0.5 * wrap_pi(c_r - c_l);
    }

    static double gas_spring_hip_ff(double delta) {
        const double d = std::clamp(delta, kLutDeltaMin, kLutDeltaMax);
        const double pos =
            (d - kLutDeltaMin) / (kLutDeltaMax - kLutDeltaMin) * (kHipFfLut.size() - 1);
        const auto i = std::min<std::size_t>(kHipFfLut.size() - 2, static_cast<std::size_t>(pos));
        const double f = pos - static_cast<double>(i);
        return kHipFfLut[i] * (1.0 - f) + kHipFfLut[i + 1] * f;
    }

    static double delta_from_dist(double dist_m) {
        const double d_cl = std::clamp(dist_m, 0.162, 0.377);
        const double cos_b =
            std::clamp((kL1 * kL1 + kL2 * kL2 - d_cl * d_cl) / (2.0 * kL1 * kL2), -1.0, 1.0);
        const double b_deg = std::acos(cos_b) * (180.0 / std::numbers::pi);
        const double pos = std::clamp((b_deg - 40.0) / 70.0, 0.0, 1.0) * (kBetaToDeltaLut.size() - 1);
        const auto i =
            std::min<std::size_t>(kBetaToDeltaLut.size() - 2, static_cast<std::size_t>(pos));
        const double f = pos - static_cast<double>(i);
        return kBetaToDeltaLut[i] * (1.0 - f) + kBetaToDeltaLut[i + 1] * f;
    }

    static double dist_from_delta(double delta) {
        const double d = std::clamp(delta, kLutDeltaMin, kLutDeltaMax);
        double b_deg = 40.0;
        for (std::size_t i = 0; i + 1 < kBetaToDeltaLut.size(); ++i) {
            if (d <= kBetaToDeltaLut[i + 1] || i + 2 == kBetaToDeltaLut.size()) {
                const double span = std::max(1e-6, kBetaToDeltaLut[i + 1] - kBetaToDeltaLut[i]);
                const double f = std::clamp((d - kBetaToDeltaLut[i]) / span, 0.0, 1.0);
                b_deg = 40.0 + (static_cast<double>(i) + f) * (70.0 / (kBetaToDeltaLut.size() - 1));
                break;
            }
        }
        const double b_rad = b_deg * (std::numbers::pi / 180.0);
        return std::sqrt(std::max(0.01, kL1 * kL1 + kL2 * kL2 - 2.0 * kL1 * kL2 * std::cos(b_rad)));
    }

    static std::pair<double, double> wheel_fk_body(double common_back, double delta) {
        const double dist = dist_from_delta(delta);
        const double ang = common_back + kWheelAngleOffset;
        return {-dist * std::sin(ang), -dist * std::cos(ang)};
    }

    static std::pair<double, double> wheel_ik_body(double x_b, double z_b, double max_delta) {
        const double dist = std::hypot(x_b, z_b);
        const double delta = std::clamp(delta_from_dist(dist), kDeltaMin, max_delta);
        const double common_back = std::atan2(-x_b, -z_b) - kWheelAngleOffset;
        return {std::clamp(common_back, -0.60, 1.70), delta};
    }

    static std::pair<double, double> body_to_world_xz(double x_b, double z_b, double pitch_rad) {
        // Ry(+pitch_rad) where nose-down pitch > 0 matches gravity_b.x = +sin(pitch).
        const double cp = std::cos(pitch_rad);
        const double sp = std::sin(pitch_rad);
        return {x_b * cp + z_b * sp, -x_b * sp + z_b * cp};
    }

    static double pitch_from_gravity(const Eigen::Vector3d& gravity) {
        // gravity_b = R^T * [0, 0, -1], so gravity_b.x() = +sin(pitch) for nose-down pitch.
        return std::asin(std::clamp(gravity.x(), -1.0, 1.0));
    }

    static LegVector build_leg_from_mid_delta(
        double common_back, double delta, const LegVector& q_ref) {
        const double mid_l = kBaseMidL + common_back;
        const double mid_r = kBaseMidR - common_back;
        LegVector out{
            mid_l - 0.5 * delta, mid_l + 0.5 * delta, mid_r + 0.5 * delta, mid_r - 0.5 * delta};
        constexpr double tau = 2.0 * std::numbers::pi;
        for (int side = 0; side < 2; ++side) {
            const int h = 2 * side;
            const double turns = std::round((q_ref[h] - out[h]) / tau);
            out[h] += turns * tau;
            out[h + 1] += turns * tau;
        }
        return out;
    }

    const Config config_;
    Phase phase_ = Phase::kIdle;
    double phase_time_s_ = 0.;
    double monitor_time_s_ = 0.;
    int det_count_ = 0;
    bool speed_armed_ = false;
    bool has_base_xw_ = false;
    double base_xw_ = 0.;
    double base_x_rel_step_ = 0.;
    double lift_hold_delta_ = 1.15;
    double retract_start_xb_ = -0.32;
    double retract_start_zb_ = -0.04;
    double target_common_ = 0.;
    double target_delta_ = 0.5;
    LegVector target_legs_{kPolicyReferenceLegs};
};

} // namespace rmcs_core::controller::chassis::wheel_leg
