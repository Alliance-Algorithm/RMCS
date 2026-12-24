#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <span>
#include <stdexcept>

#include "joint_coordinates.hpp"
#include "control_data/jump_policy.hpp"

namespace rmcs_core::controller::chassis::wheel_leg {

inline constexpr double kCrouchExtraSecondsPerMeter = 0.;

namespace jump_policy {
inline constexpr double default_crouch_extra_seconds_per_m() { return kCrouchExtraSecondsPerMeter; }
} // namespace jump_policy

class JumpCommand {
public:
    enum class Phase { kIdle, kCrouch, kPush, kFlight, kRecover };

    explicit JumpCommand(
        double apex, double request_duration = jump_policy::kRequestDuration,
        double min_apex = jump_policy::kMinimumApex, double max_apex = jump_policy::kMaximumApex,
        double crouch_extra_seconds_per_m = jump_policy::default_crouch_extra_seconds_per_m())
        : apex_(apex)
        , request_duration_(request_duration)
        , crouch_extra_seconds_per_m_(crouch_extra_seconds_per_m) {
        if (!std::isfinite(min_apex) || !std::isfinite(max_apex)
            || min_apex <= jump_policy::kReleaseHeight || min_apex > max_apex)
            throw std::invalid_argument(
                "Jump apex range must be finite, above release height, and min <= max");
        if (!std::isfinite(apex_) || apex_ < min_apex || apex_ > max_apex)
            throw std::invalid_argument("Jump apex is outside the configured range");
        if (!std::isfinite(request_duration_) || request_duration_ <= 0.)
            throw std::invalid_argument("Jump request duration must be finite and positive");
        if (!std::isfinite(crouch_extra_seconds_per_m_) || crouch_extra_seconds_per_m_ < 0.)
            throw std::invalid_argument(
                "Jump crouch extra seconds per meter must be finite and non-negative");
        const double flight_duration = 2. * release_velocity() / 9.81;
        const double minimum_duration =
            std::max(
                crouch_duration_for(jump_policy::kHeightMin)
                    + push_duration_for(crouch_height_for(jump_policy::kHeightMin)),
                crouch_duration_for(jump_policy::kHeightMax)
                    + push_duration_for(crouch_height_for(jump_policy::kHeightMax)))
            + flight_duration;
        if (request_duration_ < minimum_duration)
            throw std::invalid_argument(
                "Jump request duration must cover crouch, push, and flight phases");
    }

    void reset() {
        active_ = false;
        started_ = 0.;
        start_height_ = jump_policy::kStandingHeight;
    }

    bool request(double now, double start_height = jump_policy::kStandingHeight) {
        if (active_ || !std::isfinite(start_height))
            return false;
        started_ = now;
        start_height_ = std::clamp(start_height, jump_policy::kHeightMin, jump_policy::kHeightMax);
        active_ = true;
        return true;
    }

    void update(double now) {
        if (active_ && (now < started_ || now - started_ >= request_duration_))
            reset();
    }

    bool active() const { return active_; }
    double apex() const { return apex_; }
    double start_height() const { return start_height_; }
    double crouch_height() const { return crouch_height_for(start_height_); }
    double crouch_duration() const { return crouch_duration_for(start_height_); }
    double elapsed(double now) const {
        return active_ ? std::clamp(now - started_, 0., request_duration_) : 0.;
    }

    Phase phase(double now) const {
        if (!active_)
            return Phase::kIdle;
        const double t = elapsed(now);
        const double crouch_s = crouch_duration();
        if (t < crouch_s)
            return Phase::kCrouch;
        const double push_s = push_duration();
        if (t - crouch_s <= push_s)
            return Phase::kPush;
        if (t - crouch_s < push_s + 2. * release_velocity() / 9.81)
            return Phase::kFlight;
        return Phase::kRecover;
    }

    double height(double now) const {
        const double t = elapsed(now);
        const double crouch_s = crouch_duration();
        const double crouch_h = crouch_height();
        switch (phase(now)) {
        case Phase::kCrouch: {
            const double p = t / crouch_s;
            return start_height_ + (crouch_h - start_height_) * (3. * p * p - 2. * p * p * p);
        }
        case Phase::kPush: {
            const double p = t - crouch_s;
            return crouch_h + .5 * release_velocity() / push_duration() * p * p;
        }
        case Phase::kFlight: return jump_policy::kReleaseHeight;
        default: return jump_policy::kStandingHeight;
        }
    }

private:
    static double crouch_height_for(double start_height) {
        return std::min(start_height, jump_policy::kCrouchHeight);
    }
    double crouch_duration_for(double start_height) const {
        return jump_policy::kCrouchSeconds
             + std::max(0., start_height - jump_policy::kStandingHeight)
                   * crouch_extra_seconds_per_m_;
    }
    double release_velocity() const {
        return std::sqrt(2. * 9.81 * (apex_ - jump_policy::kReleaseHeight));
    }
    double push_duration_for(double crouch_h) const {
        return 2. * (jump_policy::kReleaseHeight - crouch_h) / release_velocity();
    }
    double push_duration() const { return push_duration_for(crouch_height()); }

    double apex_, request_duration_, crouch_extra_seconds_per_m_;
    double started_ = 0., start_height_ = jump_policy::kStandingHeight;
    bool active_ = false;
};

inline LegBounds jump_target_bounds(bool active) {
    static_assert(kWindingBounds == jump_policy::kBounds);
    auto bounds = kWindingBounds;
    if (active)
        for (auto& side : bounds) {
            side[0] -= jump_policy::kOvertravel;
            side[1] += jump_policy::kOvertravel;
        }
    return bounds;
}

inline LegVector
    tuck_torque(const LegVector& q, const LegVector& target, const LegVector& pd, bool flight) {
    LegVector torque{};
    if (!flight)
        return torque;

    const auto interpolate = []<typename Knot>(
                                 std::span<const Knot> knots, double x, double Knot::* key,
                                 double Knot::* value) {
        auto upper =
            std::lower_bound(knots.begin() + 1, knots.end(), x, [key](const Knot& knot, double x) {
                return knot.*key < x;
            });
        upper = std::min(upper, knots.end() - 1);
        const auto& hi = *upper;
        const auto& lo = *(upper - 1);
        return std::lerp(lo.*value, hi.*value, (x - lo.*key) / (hi.*key - lo.*key));
    };
    const auto smooth_ramp = [](double value) {
        const double x = std::clamp(value, 0., 1.);
        return x * x * (3. - 2. * x);
    };

    for (int side = 0; side < 2; ++side) {
        const int hip = 2 * side, knee = hip + 1;
        const double sign = side == 0 ? 1. : -1.;
        const double delta = sign * (q[knee] - q[hip]);
        const std::span<const jump_policy::GeometryKnot> geometry{
            side == 0 ? jump_policy::kLeft : jump_policy::kRight};
        if (delta < geometry.front().delta_rad || delta > geometry.back().delta_rad)
            continue;

        using Geometry = jump_policy::GeometryKnot;
        using Force = jump_policy::ForceKnot;
        const double compression =
            interpolate(geometry, delta, &Geometry::delta_rad, &Geometry::compression_m);
        const std::span<const Force> curve{jump_policy::kForce};
        double force = interpolate(curve, compression, &Force::compression_m, &Force::force_n);
        if (compression < curve.front().compression_m)
            force =
                curve.front().force_n
                * std::exp(
                    jump_policy::kLowCompressionRate * (compression - curve.front().compression_m));
        else if (compression > curve.back().compression_m)
            force = curve.back().force_n
                  + jump_policy::kHighCompressionSlope * (compression - curve.back().compression_m);
        const double holding_hip =
            -force
            * interpolate(geometry, delta, &Geometry::delta_rad, &Geometry::hip_length_jacobian);
        const double holding_knee =
            -force
            * interpolate(geometry, delta, &Geometry::delta_rad, &Geometry::knee_length_jacobian);

        const double error = sign * ((q[knee] - q[hip]) - (target[knee] - target[hip]));
        const double inward_pd = -.5 * sign * (pd[knee] - pd[hip]);
        const double gate =
            smooth_ramp(
                (error - jump_policy::kErrorOn) / (jump_policy::kErrorFull - jump_policy::kErrorOn))
            * smooth_ramp(inward_pd / jump_policy::kInwardPdFull);
        const double inward = std::max(0., -.5 * sign * (holding_knee - holding_hip));
        const double magnitude =
            std::min(inward * jump_policy::kTuckGain, jump_policy::kTuckCap) * gate;
        torque[hip] = sign * magnitude;
        torque[knee] = -sign * magnitude;
    }
    return torque;
}

} // namespace rmcs_core::controller::chassis::wheel_leg
