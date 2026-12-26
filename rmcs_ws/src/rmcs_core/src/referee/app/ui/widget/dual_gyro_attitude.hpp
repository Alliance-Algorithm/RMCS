#pragma once

#include <algorithm>
#include <cmath>
#include <numbers>

#include <eigen3/Eigen/Geometry>

#include "referee/app/ui/kit/ui_kit.hpp"

namespace rmcs_core::referee::app::ui {

// Aerospace-inspired spherical dual-IMU attitude dial (inspired by flight horizon globes):
// - Outer bezel ring: 20 deg tilt boundary (radius = kOuterRadius)
// - Inner concentric scale ring: 10 deg (radius = kOuterRadius / 2)
// - Fine glass cross-reticle (+X = roll right, +Y = pitch nose-up)
// - Chassis IMU (primary): larger hollow circle (color shifts by tilt severity)
// - Gimbal IMU (secondary): compact solid dot inside the same dial
// - Outer yaw-rate arc gauge (Z-up right-hand rule): anchored at bottom (0 rpm),
//   sweeps left for +omega_z and right for -omega_z; left/right ticks = 100 rpm, top = 200 rpm
class DualGyroAttitude : public kit::Node {
public:
    static constexpr double kOuterRadius = 34.0;
    static constexpr double kYawArcRadius = 40.0;
    static constexpr double kMaxTiltDeg = 20.0;
    static constexpr double kMaxYawRateRpm = 200.0;

    DualGyroAttitude() {
        // Static dial bezel (20 deg) and inner 10 deg concentric scale ring.
        outer_ring_20_.set_radius(kOuterRadius);
        outer_ring_20_.set_stroke_width(2.0);
        outer_ring_20_.set_color(kit::Color::WHITE);
        outer_ring_20_.set_priority(kit::PriorityTier::DECORATIVE);
        add_child(outer_ring_20_);

        inner_ring_10_.set_radius(kOuterRadius * (10.0 / kMaxTiltDeg));
        inner_ring_10_.set_stroke_width(1.0);
        inner_ring_10_.set_color(kit::Color::WHITE);
        inner_ring_10_.set_priority(kit::PriorityTier::DECORATIVE);
        add_child(inner_ring_10_);

        // Fine instrument glass crosshair reticle.
        horizontal_reticle_.set_points({-kOuterRadius, 0.0}, {kOuterRadius, 0.0});
        horizontal_reticle_.set_stroke_width(1.0);
        horizontal_reticle_.set_color(kit::Color::WHITE);
        horizontal_reticle_.set_priority(kit::PriorityTier::DECORATIVE);
        add_child(horizontal_reticle_);

        vertical_reticle_.set_points({0.0, -kOuterRadius}, {0.0, kOuterRadius});
        vertical_reticle_.set_stroke_width(1.0);
        vertical_reticle_.set_color(kit::Color::WHITE);
        vertical_reticle_.set_priority(kit::PriorityTier::DECORATIVE);
        add_child(vertical_reticle_);

        // Outer yaw-rate scale ticks (no text): bottom=0, left/right=100 rpm, top=200 rpm.
        yaw_tick_zero_.set_points({0.0, -kOuterRadius - 2.0}, {0.0, -kYawArcRadius - 4.0});
        yaw_tick_zero_.set_stroke_width(2.0);
        yaw_tick_zero_.set_color(kit::Color::WHITE);
        yaw_tick_zero_.set_priority(kit::PriorityTier::DECORATIVE);
        add_child(yaw_tick_zero_);

        yaw_tick_left_100_.set_points({-kOuterRadius - 2.0, 0.0}, {-kYawArcRadius - 3.0, 0.0});
        yaw_tick_left_100_.set_stroke_width(1.0);
        yaw_tick_left_100_.set_color(kit::Color::WHITE);
        yaw_tick_left_100_.set_priority(kit::PriorityTier::DECORATIVE);
        add_child(yaw_tick_left_100_);

        yaw_tick_right_100_.set_points({kOuterRadius + 2.0, 0.0}, {kYawArcRadius + 3.0, 0.0});
        yaw_tick_right_100_.set_stroke_width(1.0);
        yaw_tick_right_100_.set_color(kit::Color::WHITE);
        yaw_tick_right_100_.set_priority(kit::PriorityTier::DECORATIVE);
        add_child(yaw_tick_right_100_);

        yaw_tick_top_200_.set_points({0.0, kOuterRadius + 2.0}, {0.0, kYawArcRadius + 3.0});
        yaw_tick_top_200_.set_stroke_width(1.0);
        yaw_tick_top_200_.set_color(kit::Color::WHITE);
        yaw_tick_top_200_.set_priority(kit::PriorityTier::DECORATIVE);
        add_child(yaw_tick_top_200_);

        yaw_rate_arc_.set_radius(kYawArcRadius);
        yaw_rate_arc_.set_stroke_width(3.0);
        yaw_rate_arc_.set_color(kit::Color::CYAN);
        yaw_rate_arc_.set_priority(kit::PriorityTier::DYNAMIC);
        yaw_rate_arc_.set_visible(false);
        add_child(yaw_rate_arc_);

        // Primary indicator: chassis pitch/roll hollow circle (larger than gimbal dot).
        chassis_indicator_.set_radius(kChassisRingRadius);
        chassis_indicator_.set_stroke_width(2.0);
        chassis_indicator_.set_color(kit::Color::CYAN);
        chassis_indicator_.set_priority(kit::PriorityTier::CRITICAL);
        chassis_indicator_.set_visible(false);
        add_child(chassis_indicator_);

        // Secondary indicator: gimbal IMU simplified solid dot.
        gimbal_indicator_.set_radius(kGimbalDotRadius);
        gimbal_indicator_.set_stroke_width(3.0);
        gimbal_indicator_.set_color(kit::Color::GREEN);
        gimbal_indicator_.set_priority(kit::PriorityTier::DYNAMIC);
        gimbal_indicator_.set_visible(false);
        add_child(gimbal_indicator_);
    }

    // Update chassis indicator from world-to-body up vector (u = q_world_from_body^* * +Z_world).
    void update_chassis_up(const Eigen::Vector3d& up_body) noexcept {
        update_marker(up_body, chassis_indicator_, true);
    }

    void update_chassis_quaternion(const Eigen::Quaterniond& q_world_from_body) noexcept {
        if (!std::isfinite(q_world_from_body.w()) || !std::isfinite(q_world_from_body.x())
            || !std::isfinite(q_world_from_body.y()) || !std::isfinite(q_world_from_body.z())
            || q_world_from_body.squaredNorm() < 1e-12) {
            chassis_indicator_.set_visible(false);
            return;
        }
        const Eigen::Vector3d up_body =
            q_world_from_body.normalized().conjugate() * Eigen::Vector3d::UnitZ();
        update_chassis_up(up_body);
    }

    void set_chassis_visible(bool visible) noexcept { chassis_indicator_.set_visible(visible); }

    // Update gimbal dot from world-to-gimbal up vector (+Z_world expressed in PitchLink frame).
    void update_gimbal_up(const Eigen::Vector3d& up_body) noexcept {
        update_marker(up_body, gimbal_indicator_, false);
    }

    void set_gimbal_visible(bool visible) noexcept { gimbal_indicator_.set_visible(visible); }

    // Update outer Z-axis angular-velocity arc from chassis IMU omega_z [rad/s] (Z-up right-hand):
    // +omega_z -> sweeps left from 6 o'clock (180 -> 270 -> 360/0 deg)
    // -omega_z -> sweeps right from 6 o'clock (180 -> 90 -> 0 deg)
    void update_chassis_yaw_rate_rad_s(double omega_z_rad_s) noexcept {
        if (!std::isfinite(omega_z_rad_s)) {
            yaw_rate_arc_.set_visible(false);
            return;
        }
        const double rpm = omega_z_rad_s * (60.0 / (2.0 * std::numbers::pi_v<double>));
        const double abs_rpm = std::abs(rpm);
        const double span_deg = std::round(std::clamp(abs_rpm / kMaxYawRateRpm, 0.0, 1.0) * 180.0);
        if (span_deg < 1.0) {
            yaw_rate_arc_.set_visible(false);
            return;
        }
        if (rpm > 0.0)
            yaw_rate_arc_.set_angles(180.0, 180.0 + span_deg);
        else
            yaw_rate_arc_.set_angles(180.0 - span_deg, 180.0);

        if (abs_rpm >= 160.0)
            yaw_rate_arc_.set_color(kit::Color::ORANGE);
        else if (abs_rpm >= 100.0)
            yaw_rate_arc_.set_color(kit::Color::GREEN);
        else
            yaw_rate_arc_.set_color(kit::Color::CYAN);
        yaw_rate_arc_.set_visible(true);
    }

    void set_yaw_rate_visible(bool visible) noexcept { yaw_rate_arc_.set_visible(visible); }

private:
    static constexpr double kChassisRingRadius = 5.0;
    static constexpr double kGimbalDotRadius = 1.0;
    static constexpr double kRadToDeg = 180.0 / std::numbers::pi_v<double>;

    static void update_marker(
        const Eigen::Vector3d& up_body, kit::CircleItem& marker, bool tint_by_tilt) noexcept {
        if (!up_body.allFinite() || up_body.squaredNorm() < 1e-12) {
            marker.set_visible(false);
            return;
        }
        const Eigen::Vector3d u = up_body.normalized();
        // In REP-103 body frame (+X forward, +Y left, +Z up):
        //   u.x() > 0 => nose pitched up   => +Y on screen
        //   u.y() > 0 => rolled right      => +X on screen
        const double lateral = std::hypot(u.x(), u.y());
        const double tilt_deg = std::atan2(lateral, u.z()) * kRadToDeg;
        const double radius = kOuterRadius * std::clamp(tilt_deg / kMaxTiltDeg, 0.0, 1.0);

        double dx = 0.0;
        double dy = 0.0;
        if (lateral > 1e-9) {
            dx = -std::round(radius * (u.y() / lateral));
            dy = -std::round(radius * (u.x() / lateral));
        }

        marker.set_pos(dx, dy);
        if (tint_by_tilt) {
            if (tilt_deg >= 16.0)
                marker.set_color(kit::Color::PINK);
            else if (tilt_deg >= 10.0)
                marker.set_color(kit::Color::YELLOW);
            else
                marker.set_color(kit::Color::CYAN);
        }
        marker.set_visible(true);
    }

    kit::CircleItem outer_ring_20_{};
    kit::CircleItem inner_ring_10_{};
    kit::LineItem horizontal_reticle_{};
    kit::LineItem vertical_reticle_{};
    kit::LineItem yaw_tick_zero_{};
    kit::LineItem yaw_tick_left_100_{};
    kit::LineItem yaw_tick_right_100_{};
    kit::LineItem yaw_tick_top_200_{};
    kit::ArcItem yaw_rate_arc_{};
    kit::CircleItem chassis_indicator_{};
    kit::CircleItem gimbal_indicator_{};
};

} // namespace rmcs_core::referee::app::ui
