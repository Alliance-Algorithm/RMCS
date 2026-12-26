#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

#include "control_data/jump_policy.hpp"
#include "joint_coordinates.hpp"

namespace rmcs_core::controller::chassis::wheel_leg {

inline constexpr double kCrouchExtraSecondsPerMeter = 0.;
inline constexpr double kPushHeightTarget = 0.;

namespace jump_policy {
inline constexpr double default_crouch_extra_seconds_per_m() { return kCrouchExtraSecondsPerMeter; }
inline constexpr double default_push_height_target() { return kPushHeightTarget; }
} // namespace jump_policy

class JumpCommand {
public:
    enum class Phase { kIdle, kCrouch, kPush, kFlight, kRecover };

    explicit JumpCommand(
        double apex, double request_duration = jump_policy::kRequestDuration,
        double min_apex = jump_policy::kMinimumApex, double max_apex = jump_policy::kMaximumApex,
        double crouch_extra_seconds_per_m = jump_policy::default_crouch_extra_seconds_per_m(),
        double push_height_target = jump_policy::default_push_height_target())
        : apex_(apex)
        , request_duration_(request_duration)
        , crouch_extra_seconds_per_m_(crouch_extra_seconds_per_m)
        , push_height_target_(push_height_target) {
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
        if (!std::isfinite(push_height_target_)
            || (push_height_target_ != 0.
                && (push_height_target_ < jump_policy::kReleaseHeight
                    || push_height_target_ > jump_policy::kHeightMax + 1e-6)))
            throw std::invalid_argument(
                "Jump push height target must be 0 or within [kReleaseHeight, kHeightMax]");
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
            if (push_height_target_ > 0.)
                return push_height_target_;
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

    double apex_, request_duration_, crouch_extra_seconds_per_m_, push_height_target_;
    double started_ = 0., start_height_ = jump_policy::kStandingHeight;
    bool active_ = false;
};

inline LegBounds jump_target_bounds(bool active, double overtravel = jump_policy::kOvertravel) {
    static_assert(kWindingBounds == jump_policy::kBounds);
    auto bounds = kWindingBounds;
    if (active)
        for (auto& side : bounds) {
            side[0] -= overtravel;
            side[1] += overtravel;
        }
    return bounds;
}

} // namespace rmcs_core::controller::chassis::wheel_leg
