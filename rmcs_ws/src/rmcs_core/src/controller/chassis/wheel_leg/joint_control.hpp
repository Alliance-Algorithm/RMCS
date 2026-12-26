#pragma once

#include <algorithm>
#include <array>
#include <cmath>

#include "joint_coordinates.hpp"

namespace rmcs_core::controller::chassis::wheel_leg {

inline constexpr double kLegTorqueLimit = 40.;
inline constexpr double kWheelTorqueLimit = 4.5;
inline constexpr double kHingeMargin = .03;
// Normal running uses the same exported soft hinge limits on both sides.
inline constexpr LegBounds kRunningTorqueBounds{
    {{-0.14084732125908495, 1.4282761689185115}, {-0.14084732125908495, 1.4282761689185115}}};

// M3508 wheel-side electrical input. Never credit braking power to the other drive.
struct WheelPowerModel {
    double torque_loss, speed_loss, mechanical_factor, idle_power, budget_fraction;

    bool valid() const {
        return std::isfinite(torque_loss) && torque_loss > 0. && std::isfinite(speed_loss)
            && speed_loss >= 0. && std::isfinite(mechanical_factor) && mechanical_factor > 0.
            && std::isfinite(idle_power) && idle_power >= 0. && budget_fraction > 0.
            && budget_fraction <= 1.;
    }

    struct Result {
        double scale, requested, delivered;
    };

    Result constrain(JointVector& torque, const JointVector& velocity, double limit) const {
        double floor = idle_power;
        std::array<double, 2> a{}, b{};
        for (int side : {0, 1}) {
            const int i = 4 + side;
            const double w = velocity[i];
            if (!std::isfinite(w) || !std::isfinite(torque[i])) {
                torque[4] = torque[5] = 0.;
                return {};
            }
            const double t = std::clamp(torque[i], -kWheelTorqueLimit, kWheelTorqueLimit);
            torque[i] = t;
            a[side] = torque_loss * t * t;
            b[side] = mechanical_factor * t * w;
            floor += speed_loss * w * w;
        }
        const auto power = [&](double s) {
            return floor + s * (std::max(0., a[0] * s + b[0]) + std::max(0., a[1] * s + b[1]));
        };
        const double available = budget_fraction * limit - floor;
        double scale = 0.;
        if (std::isfinite(available) && available > 0.) {
            // max(0,L) + max(0,R) = max(0,L,R,L+R). Bound each positive root.
            const auto bound = [available](double quadratic, double linear) {
                if (quadratic + linear <= available)
                    return 1.;
                const double disc = std::sqrt(linear * linear + 4. * quadratic * available);
                return linear >= 0. ? 2. * available / (linear + disc)
                                    : (disc - linear) / (2. * quadratic);
            };
            scale =
                std::min({bound(a[0], b[0]), bound(a[1], b[1]), bound(a[0] + a[1], b[0] + b[1])});
        }
        torque[4] *= scale;
        torque[5] *= scale;
        return {scale, power(1.), power(scale)};
    }
};

inline JointVector pd_torque(
    const JointVector& target, const JointVector& q, const JointVector& dq, const LegVector& leg_kp,
    const LegVector& leg_kd) {
    JointVector torque;
    for (int i = 0; i < 4; ++i)
        torque[i] = leg_kp[i] * (target[i] - q[i]) - leg_kd[i] * dq[i];
    for (int i = 4; i < 6; ++i)
        torque[i] = std::clamp(.5 * (target[i] - dq[i]), -kWheelTorqueLimit, kWheelTorqueLimit);
    return torque;
}

inline JointVector limit_torque(
    JointVector torque, const JointVector& q, const LegBounds& bounds = kRunningTorqueBounds) {
    for (int i = 0; i < 4; ++i)
        torque[i] = std::clamp(torque[i], -kLegTorqueLimit, kLegTorqueLimit);
    for (int side = 0; side < 2; ++side) {
        const int hip = 2 * side, knee = hip + 1;
        const double sign = side == 0 ? 1. : -1.;
        const double relative = sign * (q[knee] - q[hip]);
        const double outward = sign * (torque[knee] - torque[hip]);
        if ((relative >= bounds[side][1] - kHingeMargin && outward > 0.)
            || (relative <= bounds[side][0] + kHingeMargin && outward < 0.)) {
            torque[hip] += sign * outward / 2.;
            torque[knee] -= sign * outward / 2.;
        }
    }
    double scale = 1.;
    for (int i = 0; i < 4; ++i)
        if (std::abs(torque[i]) > kLegTorqueLimit)
            scale = std::min(scale, kLegTorqueLimit / std::abs(torque[i]));
    for (int i = 0; i < 4; ++i)
        torque[i] *= scale;
    for (int i = 4; i < 6; ++i)
        torque[i] = std::clamp(torque[i], -kWheelTorqueLimit, kWheelTorqueLimit);
    return motor_torque(torque);
}

} // namespace rmcs_core::controller::chassis::wheel_leg
