#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>

#include <eigen3/Eigen/Geometry>
#include <rmcs_description/wheel_leg.hpp>

#include "controller/chassis/wheel_leg/support_observer.hpp"
#include "referee/app/ui/kit/ui_kit.hpp"

namespace rmcs_core::referee::app::ui {

// Scene-graph side-view wheel-leg posture widget built on kit::Node.
// Local origin is the bottom attitude-cluster center; left/right hips sit symmetrically outside the
// dual-gyro dial at (-/+ kHipSpacing, kHipOffsetY) with outward-facing knees (< (O) >) and slim
// flat capsule-style rods/joints.
class WheelLegPosture : public kit::Node {
public:
    WheelLegPosture()
        : left_(-kHipSpacing, kHipOffsetY, 1)
        , right_(kHipSpacing, kHipOffsetY, -1) {
        add_child(left_);
        add_child(right_);
    }

    void update(const rmcs_description::wheel_leg::JointVector& position) noexcept {
        left_.update(position[0], position[1], geometry_[0]);
        right_.update(position[2], position[3], geometry_[1]);
    }

private:
    using LegGeometry = controller::chassis::wheel_leg::ClosedChainLegGeometry;

    static constexpr double kHipSpacing = 104.0;
    static constexpr double kHipOffsetY = 26.0;
    static constexpr float kPixelsPerMeter = 215.0f;
    static constexpr double kRodWidth = 5.0;
    static constexpr double kCapRadius = 1.0;
    static constexpr double kCapStrokeWidth = 3.0;
    static constexpr double kKneeRadius = 2.0;
    static constexpr double kKneeStrokeWidth = 5.0;
    static constexpr double kWheelOuterRadius = 7.0;
    static constexpr double kWheelOuterStrokeWidth = 2.0;
    static constexpr kit::Color kColor = kit::Color::WHITE;

    class Leg : public kit::Node {
    public:
        Leg(double offset_x, double offset_y, int mirror)
            : mirror_(mirror) {
            set_pos(offset_x, offset_y);

            hip_cap_.set_radius(kCapRadius);
            hip_cap_.set_stroke_width(kCapStrokeWidth);
            hip_cap_.set_color(kColor);
            hip_cap_.set_visible(false);
            add_child(hip_cap_);

            thigh_.set_color(kColor);
            thigh_.set_stroke_width(kRodWidth);
            thigh_.set_visible(false);
            add_child(thigh_);

            knee_joint_.set_radius(kKneeRadius);
            knee_joint_.set_stroke_width(kKneeStrokeWidth);
            knee_joint_.set_color(kColor);
            knee_joint_.set_visible(false);
            add_child(knee_joint_);

            shank_.set_color(kColor);
            shank_.set_stroke_width(kRodWidth);
            shank_.set_visible(false);
            add_child(shank_);

            wheel_hub_.set_radius(kCapRadius);
            wheel_hub_.set_stroke_width(kCapStrokeWidth);
            wheel_hub_.set_color(kColor);
            wheel_hub_.set_visible(false);
            add_child(wheel_hub_);

            wheel_outer_.set_radius(kWheelOuterRadius);
            wheel_outer_.set_stroke_width(kWheelOuterStrokeWidth);
            wheel_outer_.set_color(kColor);
            wheel_outer_.set_visible(false);
            add_child(wheel_outer_);
        }

        void update(double hip, double auxiliary, const LegGeometry& geometry) noexcept {
            const auto delta = static_cast<float>(auxiliary - hip);
            const bool valid = std::isfinite(hip) && std::isfinite(delta);
            if (valid) {
                const auto& knots = geometry.delta_rad;
                const auto found = std::lower_bound(knots.begin(), knots.end(), delta);
                const auto upper =
                    std::clamp<std::size_t>(found - knots.begin(), 1, knots.size() - 1);
                const auto lower = upper - 1;
                const auto fraction =
                    std::clamp((delta - knots[lower]) / (knots[upper] - knots[lower]), 0.0f, 1.0f);
                const Eigen::Vector3f wheel_at_reference =
                    geometry.wheel_center_b_m[lower]
                    + fraction
                          * (geometry.wheel_center_b_m[upper] - geometry.wheel_center_b_m[lower])
                    - geometry.hip_origin_b_m;

                // At the v2.0.2 model reference, the 210 mm thigh points rearward.
                const auto angle =
                    std::remainder(hip - geometry.hip_reference_rad, 2.0 * std::numbers::pi);
                const Eigen::AngleAxisf rotation{static_cast<float>(angle), geometry.hip_axis_b};
                const kit::Vec2 knee = project(rotation * Eigen::Vector3f{-0.21f, 0.0f, 0.0f});
                const kit::Vec2 axle = project(rotation * wheel_at_reference);

                thigh_.set_points({0.0, 0.0}, knee);
                knee_joint_.set_pos(knee);
                shank_.set_points(knee, axle);
                wheel_hub_.set_pos(axle);
                wheel_outer_.set_pos(axle);
            }
            hip_cap_.set_visible(valid);
            thigh_.set_visible(valid);
            knee_joint_.set_visible(valid);
            shank_.set_visible(valid);
            wheel_hub_.set_visible(valid);
            wheel_outer_.set_visible(valid);
        }

    private:
        kit::Vec2 project(const Eigen::Vector3f& body) const noexcept {
            return {
                static_cast<double>(mirror_ * std::lround(body.x() * kPixelsPerMeter)),
                static_cast<double>(std::lround(body.z() * kPixelsPerMeter)),
            };
        }

        int mirror_;
        kit::CircleItem hip_cap_{};
        kit::LineItem thigh_{};
        kit::CircleItem knee_joint_{};
        kit::LineItem shank_{};
        kit::CircleItem wheel_hub_{};
        kit::CircleItem wheel_outer_{};
    };

    std::array<LegGeometry, 2> geometry_ = controller::chassis::wheel_leg::recovery_leg_geometry();
    Leg left_;
    Leg right_;
};

} // namespace rmcs_core::referee::app::ui
