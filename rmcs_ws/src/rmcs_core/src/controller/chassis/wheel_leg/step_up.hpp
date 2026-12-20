#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>

#include <eigen3/Eigen/Core>

#include "joint_control.hpp"
#include "joint_coordinates.hpp"

namespace rmcs_core::controller::chassis::wheel_leg {

// Impact-triggered deterministic 20 cm step-up maneuver verified in Isaac Sim 5.1
// (analytic L-shaped trajectory + PUSH_TORSO + gas-spring FF + SETTLE_FWD yaw hold).
// Default disabled in C++ (Config::enabled = false); opt in via YAML step_up_enabled: true.
//
// 2026-12-19 hardware log fixes (磕着上台阶，检测到后直接失能失败.csv):
// 1. Wrap left/right virtual common angles to [-pi, pi] so a +/-2*pi winding after
//    self-righting (e.g. cL=+6.54, cR=+0.24) never flips wheel FK upside-down.
// 2. Slew in virtual (common, delta) coordinates instead of raw (hip, knee) joints so
//    L_ACROSS Phase 1 folds delta FIRST instead of slamming both joints at -14 rad/s.
// 3. Keep delta target inside max_delta_rad (1.32 rad), apply softer upper hinge guard
//    margin (0.05 rad), and cap leg torque at leg_torque_limit (30 N*m) to prevent
//    DM-8009 1-second protection dropouts observed near 35-40 N*m at the 110 deg stop.
class StepUpController {
public:
    enum class Phase : int {
        kIdle = 0,
        kPushTorso = 1,
        kLUp = 2,
        kLAcross = 3,
        kSettleFwd = 4,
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
        double push_duration_s = 0.14;
        double l_up_timeout_s = 0.32;
        double l_across_timeout_s = 0.85;
        double settle_timeout_s = 0.90;
        double settle_yaw_kp = 12.0;
        double leg_kp = 120.0;
        double leg_kd = 2.5;
        double leg_torque_limit = 30.0;
        double max_delta_rad = 1.32;
        double fold_rate_rad_s = 4.0;
        double swing_rate_rad_s = 3.0;
    };

    explicit StepUpController(Config config)
        : config_(config) {
        if (!std::isfinite(config_.step_h_m) || config_.step_h_m <= 0.05 || config_.step_h_m > 0.35
            || !std::isfinite(config_.gas_ff_gain) || config_.gas_ff_gain < 0.
            || config_.gas_ff_gain > 1.2 || !std::isfinite(config_.min_trigger_speed)
            || config_.min_trigger_speed < 0. || !std::isfinite(config_.leg_kp)
            || config_.leg_kp <= 0. || !std::isfinite(config_.leg_kd) || config_.leg_kd < 0.
            || !std::isfinite(config_.leg_torque_limit) || config_.leg_torque_limit <= 0.
            || config_.leg_torque_limit > kLegTorqueLimit
            || !std::isfinite(config_.max_delta_rad) || config_.max_delta_rad <= kDeltaMin + 0.1
            || config_.max_delta_rad > kDeltaMax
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
        case Phase::kLUp:
            return "L_UP";
        case Phase::kLAcross:
            return "L_ACROSS";
        case Phase::kSettleFwd:
            return "SETTLE_FWD";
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
        wheel_x_rel_step_ = 0.;
        base_x_rel_step_ = 0.;
        base_z_est_ = 0.32;
        l_x_hold_ = -kWheelRadius - 0.020;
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
            // Place virtual step edge directly ahead of the wheel at impact.
            wheel_x_rel_step_ = -kWheelRadius;
            base_x_rel_step_ =
                wheel_x_rel_step_ - (xw_b * std::cos(pitch_rad) - zw_b * std::sin(pitch_rad));
            base_z_est_ = std::max(
                0.32, -(xw_b * std::sin(pitch_rad) + zw_b * std::cos(pitch_rad)) + kWheelRadius);
            l_x_hold_ = -kWheelRadius - 0.020;
            return true;
        }
        return false;
    }

    // Runs one deterministic PD control tick (200 Hz).
    // Returns true when the step-up sequence has finished and RL should resume.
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

        // Lightweight odometry relative to the detected step edge.
        const double wheel_vx = 0.5 * (dq[4] - dq[5]) * kWheelRadius;
        if (phase_ == Phase::kPushTorso || phase_ == Phase::kSettleFwd) {
            base_x_rel_step_ += wheel_vx * dt;
        }
        wheel_x_rel_step_ =
            base_x_rel_step_ + (xw_b * std::cos(pitch_rad) - zw_b * std::sin(pitch_rad));
        const double wheel_z_bot_est =
            base_z_est_ + (xw_b * std::sin(pitch_rad) + zw_b * std::cos(pitch_rad)) - kWheelRadius;

        // Gimbal-to-chassis follow yaw error (same convention as WheelLegChassisController).
        const double yaw_err = std::remainder(gimbal_yaw_rad, 2.0 * std::numbers::pi);

        JointVector target{};
        double wheel_tau_cap = kWheelTorqueLimit;
        const double z_clear = config_.step_h_m + kWheelRadius + 0.045;
        double c_des = target_common_;
        double d_des = target_delta_;
        double c_rate = 6.0;
        double d_rate = 6.0;

        if (phase_ == Phase::kPushTorso) {
            const double push_frac = std::min(1.0, phase_time_s_ / 0.28);
            c_des = 0.20 + 0.55 * push_frac;
            d_des = std::min(config_.max_delta_rad, 1.20 + 0.12 * push_frac);
            c_rate = 4.5;
            d_rate = 4.5;
            target[4] = +6.0;
            target[5] = -6.0;
            wheel_tau_cap = config_.push_torque_cap;
            if ((base_x_rel_step_ >= 0.065 && phase_time_s_ >= 0.08)
                || phase_time_s_ >= config_.push_duration_s) {
                phase_ = Phase::kLUp;
                phase_time_s_ = 0.;
                l_x_hold_ = std::min(wheel_x_rel_step_, -kWheelRadius - 0.020);
            }
        } else if (phase_ == Phase::kLUp) {
            const auto [c_ik, d_ik] = solve_cd_world_xz(
                l_x_hold_, z_clear, base_x_rel_step_, base_z_est_, pitch_rad,
                config_.max_delta_rad);
            c_des = c_ik;
            d_des = d_ik;
            c_rate = 6.0;
            d_rate = 9.0;
            target[4] = 0.;
            target[5] = 0.;
            if ((wheel_z_bot_est >= config_.step_h_m - 0.005 && phase_time_s_ >= 0.08)
                || phase_time_s_ >= config_.l_up_timeout_s) {
                phase_ = Phase::kLAcross;
                phase_time_s_ = 0.;
            }
        } else if (phase_ == Phase::kLAcross) {
            const double frac = std::min(1.0, phase_time_s_ / 0.16);
            if (wheel_x_rel_step_ < 0.04) {
                if (delta_avg > 0.30) {
                    // Phase 1: hold hip gently while folding knee FIRST in virtual space.
                    c_des = 0.20;
                    d_des = kDeltaMin;
                    c_rate = 4.0;
                    d_rate = config_.fold_rate_rad_s;
                } else {
                    // Phase 2: knee folded -> swing hip forward over the step top.
                    c_des = -0.55 * frac;
                    d_des = kDeltaMin;
                    c_rate = config_.swing_rate_rad_s;
                    d_rate = config_.fold_rate_rad_s;
                }
            } else {
                c_des = -0.20;
                d_des = 0.35;
                c_rate = 6.0;
                d_rate = 6.0;
            }
            target[4] = 0.;
            target[5] = 0.;
            if ((wheel_x_rel_step_ >= 0.04 && wheel_z_bot_est >= config_.step_h_m - 0.015
                 && phase_time_s_ >= 0.10)
                || phase_time_s_ >= config_.l_across_timeout_s) {
                phase_ = Phase::kSettleFwd;
                phase_time_s_ = 0.;
            }
        } else if (phase_ == Phase::kSettleFwd) {
            // Pull the tucked wheels onto the step top, then hold them tucked under the body
            // (c_des = 0, d_des = kDeltaMin) and hand directly back to RL at minimum height.
            if (wheel_x_rel_step_ < 0.22 && phase_time_s_ < 0.45) {
                c_des = -0.10;
                d_des = kDeltaMin;
                const double yaw_corr = std::clamp(config_.settle_yaw_kp * yaw_err, -6.0, 6.0);
                target[4] = +10.0 - yaw_corr;
                target[5] = -(10.0 + yaw_corr);
                wheel_tau_cap = 3.8;
                c_rate = 6.0;
                d_rate = 6.0;
            } else {
                c_des = 0.0;
                d_des = kDeltaMin;
                target[4] = 0.;
                target[5] = 0.;
                wheel_tau_cap = 1.5;
                c_rate = config_.swing_rate_rad_s;
                d_rate = config_.fold_rate_rad_s;
                if ((std::abs(common_avg) < 0.08 && delta_avg < 0.05)
                    || phase_time_s_ >= config_.settle_timeout_s) {
                    reset();
                    return true;
                }
            }
            if (phase_time_s_ >= config_.settle_timeout_s) {
                reset();
                return true;
            }
        }

        c_rate = std::min(c_rate, config_.swing_rate_rad_s);
        d_rate = std::min(d_rate, config_.fold_rate_rad_s);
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
        const double x_b = -dist * std::sin(common_back);
        const double z_b = -dist * std::cos(common_back);
        return {x_b, z_b};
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

    static std::pair<double, double> solve_cd_world_xz(
        double wx_des, double wz_des, double bx, double bz, double pitch_rad, double max_delta) {
        const double vx_w = wx_des - bx;
        const double vz_w = wz_des - bz;
        const double dist = std::hypot(vx_w, vz_w);
        const double delta_des = std::clamp(delta_from_dist(dist), kDeltaMin, max_delta);
        const double ang_w = std::atan2(-vx_w, -vz_w);
        const double common_des = std::clamp(ang_w + pitch_rad, -0.60, 0.95);
        return {common_des, delta_des};
    }

    const Config config_;
    Phase phase_ = Phase::kIdle;
    double phase_time_s_ = 0.;
    double monitor_time_s_ = 0.;
    int det_count_ = 0;
    bool speed_armed_ = false;
    bool has_base_xw_ = false;
    double base_xw_ = 0.;
    double wheel_x_rel_step_ = 0.;
    double base_x_rel_step_ = 0.;
    double base_z_est_ = 0.32;
    double l_x_hold_ = -kWheelRadius - 0.020;
    double target_common_ = 0.;
    double target_delta_ = 0.5;
    LegVector target_legs_{kPolicyReferenceLegs};
};

} // namespace rmcs_core::controller::chassis::wheel_leg
