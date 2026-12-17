#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include <eigen3/Eigen/Dense>

#include "controller/chassis/qcp_solver.hpp"

namespace rmcs_core::controller::chassis {

class OmniWheelAllocator {
public:
    // Wheel order is LF, LB, RB, RF. Demand is translation magnitude and signed yaw torque.
    static Eigen::Vector4d allocate(
        const Eigen::Vector4d& velocities, const Eigen::Vector2d& demand,
        const Eigen::Vector2d& lambda, const Eigen::Vector4d& pid, const Eigen::Vector4d& limits,
        double power_limit) {
        if (!velocities.allFinite() || !demand.allFinite() || demand.x() < 0.0
            || !lambda.allFinite() || !pid.allFinite() || !limits.allFinite()
            || limits.minCoeff() < 0.0 || std::isnan(power_limit) || power_limit < 0.0)
            return Eigen::Vector4d::Zero();

        // Boost mode can request unlimited power. Keep the QCP finite using the box upper bound.
        const double losses = k2_ * velocities.squaredNorm() - no_load_power_;
        const double power_bound = k1_ * limits.squaredNorm() + velocities.cwiseAbs().dot(limits);
        if (!std::isfinite(losses) || !std::isfinite(power_bound))
            return Eigen::Vector4d::Zero();
        const double budget = std::min(power_limit - losses, power_bound);
        auto excess = [&](const Eigen::Vector4d& torque) {
            return k1_ * torque.squaredNorm() + velocities.dot(torque) - budget;
        };
        auto feasible = [&](const Eigen::Vector4d& torque) {
            return torque.allFinite() && (torque.cwiseAbs() - limits).maxCoeff() <= epsilon_
                && excess(torque) <= epsilon_;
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
            const double a = k1_ * step.squaredNorm();
            const double b = (velocities + 2 * k1_ * start).dot(step);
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
        if (!requested.allFinite())
            return Eigen::Vector4d::Zero();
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
            const Eigen::Vector4d gradient = velocities + 2 * k1_ * bias;
            const Eigen::Vector2d result = QcpSolver::solve(
                {1.0, 1.0}, {demand.x(), std::abs(demand.y())}, planes,
                {k1_ * translation.squaredNorm(), 0.0, 4 * k1_, translation.dot(gradient),
                 sign * gradient.sum(), excess(bias)});
            const Eigen::Vector4d torque =
                (bias + result.x() * translation).array() + sign * result.y();
            if (result.allFinite() && result.minCoeff() >= -epsilon_
                && (result - demand.cwiseAbs()).maxCoeff() <= epsilon_ && feasible(torque))
                return torque;
        }

        // Clipping can collapse the polygon to a line or point. Preserve the requested ratio.
        const Eigen::Vector4d fallback = along_ray(bias, requested);
        return feasible(fallback) ? fallback : Eigen::Vector4d::Zero();
    }

private:
    static constexpr double k1_ = 2.958580e+00, k2_ = 3.082190e-03, no_load_power_ = 2.7;
    static constexpr double epsilon_ = 1e-8;
};

} // namespace rmcs_core::controller::chassis
