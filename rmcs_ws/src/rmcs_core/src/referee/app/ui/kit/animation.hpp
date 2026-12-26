#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>

#include "referee/app/ui/kit/types.hpp"

namespace rmcs_core::referee::app::ui::kit {

enum class Easing : uint8_t {
    LINEAR = 0,
    EASE_IN_QUAD = 1,
    EASE_OUT_QUAD = 2,
    EASE_IN_OUT_QUAD = 3,
    EASE_IN_OUT_CUBIC = 4,
    EASE_OUT_QUART = 5,
    EASE_OUT_BACK = 6,
};

inline double evaluate_easing(Easing easing, double t) noexcept {
    t = std::clamp(t, 0.0, 1.0);
    switch (easing) {
    case Easing::LINEAR: return t;
    case Easing::EASE_IN_QUAD: return t * t;
    case Easing::EASE_OUT_QUAD: return 1.0 - (1.0 - t) * (1.0 - t);
    case Easing::EASE_IN_OUT_QUAD:
        return t < 0.5 ? (2.0 * t * t) : (1.0 - std::pow(-2.0 * t + 2.0, 2.0) * 0.5);
    case Easing::EASE_IN_OUT_CUBIC:
        return t < 0.5 ? (4.0 * t * t * t) : (1.0 - std::pow(-2.0 * t + 2.0, 3.0) * 0.5);
    case Easing::EASE_OUT_QUART: return 1.0 - std::pow(1.0 - t, 4.0);
    case Easing::EASE_OUT_BACK: {
        constexpr double c1 = 1.70158;
        constexpr double c3 = c1 + 1.0;
        return 1.0 + c3 * std::pow(t - 1.0, 3.0) + c1 * std::pow(t - 1.0, 2.0);
    }
    default: return t;
    }
}

namespace detail {
constexpr double lerp_value(double a, double b, double t) noexcept { return a + (b - a) * t; }
constexpr Vec2 lerp_value(const Vec2& a, const Vec2& b, double t) noexcept {
    return Vec2::lerp(a, b, t);
}
inline bool approx_equal(double a, double b, double eps = 1e-6) noexcept {
    return std::abs(a - b) <= eps;
}
inline bool approx_equal(const Vec2& a, const Vec2& b, double eps = 1e-6) noexcept {
    return std::abs(a.x - b.x) <= eps && std::abs(a.y - b.y) <= eps;
}
} // namespace detail

// Bandwidth-aware property tween with frame-rate quantization and automatic settle reporting.
template <typename T>
class Tween {
public:
    explicit Tween(T initial = T{}, bool decorative = false) noexcept
        : start_(initial)
        , target_(initial)
        , value_(initial)
        , decorative_(decorative) {}

    void reset(T value) noexcept {
        initialized_ = false;
        active_ = false;
        start_ = value;
        target_ = value;
        value_ = value;
    }

    void set_decorative(bool decorative) noexcept { decorative_ = decorative; }

    void set_target(
        T target, Clock::time_point now, double duration_s = 0.35,
        Easing easing = Easing::EASE_IN_OUT_CUBIC) noexcept {
        if (!initialized_) {
            initialized_ = true;
            start_ = target;
            target_ = target;
            value_ = target;
            start_time_ = now;
            last_emit_time_ = now;
            duration_s_ = std::max(0.0, duration_s);
            easing_ = easing;
            active_ = false;
            return;
        }
        if (detail::approx_equal(target_, target))
            return;

        start_ = value_;
        target_ = target;
        start_time_ = now;
        last_emit_time_ = Clock::time_point::min();
        duration_s_ = std::max(0.0, duration_s);
        easing_ = easing;
        active_ = duration_s_ > 0.0;
        if (!active_)
            value_ = target_;
    }

    const T& update(Clock::time_point now, const BandwidthBudget& budget) noexcept {
        if (!active_)
            return value_;

        if (decorative_ && budget.snap_decorative_animations()) {
            value_ = target_;
            active_ = false;
            return value_;
        }

        const double elapsed = std::chrono::duration<double>{now - start_time_}.count();
        if (duration_s_ <= 0.0 || elapsed >= duration_s_) {
            value_ = target_;
            active_ = false;
            last_emit_time_ = now;
            return value_;
        }

        // Quantize intermediate animation steps according to live 0x0301 bandwidth budget.
        const double step_period_s = budget.animation_step_period_s();
        if (last_emit_time_ != Clock::time_point::min()) {
            const double since_emit = std::chrono::duration<double>{now - last_emit_time_}.count();
            if (since_emit < step_period_s)
                return value_;
        }

        const double progress = evaluate_easing(easing_, elapsed / duration_s_);
        value_ = detail::lerp_value(start_, target_, progress);
        last_emit_time_ = now;
        return value_;
    }

    const T& value() const noexcept { return value_; }
    const T& target() const noexcept { return target_; }
    bool is_active() const noexcept { return active_; }

private:
    T start_{};
    T target_{};
    T value_{};
    Clock::time_point start_time_{};
    Clock::time_point last_emit_time_ = Clock::time_point::min();
    double duration_s_ = 0.35;
    Easing easing_ = Easing::EASE_IN_OUT_CUBIC;
    bool initialized_ = false;
    bool active_ = false;
    bool decorative_ = false;
};

// Bandwidth-aware boolean state transition (drop-in upgrade over AnimatedToggle).
class StateTransition {
public:
    explicit StateTransition(
        double duration_s = 0.5, Easing easing = Easing::EASE_IN_OUT_CUBIC,
        bool decorative = false) noexcept
        : in_duration_s_(std::max(0.0, duration_s))
        , out_duration_s_(std::max(0.0, duration_s))
        , easing_(easing)
        , tween_(0.0, decorative) {}

    void set_durations(double in_s, double out_s) noexcept {
        in_duration_s_ = std::max(0.0, in_s);
        out_duration_s_ = std::max(0.0, out_s);
    }

    void set_easing(Easing easing) noexcept { easing_ = easing; }
    void set_decorative(bool decorative) noexcept { tween_.set_decorative(decorative); }

    void reset(bool active) noexcept {
        target_active_ = active;
        tween_.reset(active ? 1.0 : 0.0);
    }

    double update(Clock::time_point now, bool active, const BandwidthBudget& budget) noexcept {
        target_active_ = active;
        tween_.set_target(
            active ? 1.0 : 0.0, now, active ? in_duration_s_ : out_duration_s_, easing_);
        return tween_.update(now, budget);
    }

    double value() const noexcept { return tween_.value(); }
    bool is_active() const noexcept { return tween_.is_active(); }
    bool target() const noexcept { return target_active_; }

private:
    double in_duration_s_ = 0.5;
    double out_duration_s_ = 0.5;
    Easing easing_ = Easing::EASE_IN_OUT_CUBIC;
    bool target_active_ = false;
    Tween<double> tween_;
};

// Second-order spring transition with automatic bandwidth-aware settle.
class SpringValue {
public:
    explicit SpringValue(double stiffness = 120.0, double damping = 20.0) noexcept
        : stiffness_(stiffness)
        , damping_(damping) {}

    void reset(double value) noexcept {
        value_ = value;
        target_ = value;
        velocity_ = 0.0;
        initialized_ = false;
        active_ = false;
    }

    double update(Clock::time_point now, double target, const BandwidthBudget& budget) noexcept {
        if (!initialized_) {
            initialized_ = true;
            value_ = target;
            target_ = target;
            velocity_ = 0.0;
            last_time_ = now;
            active_ = false;
            return value_;
        }

        if (std::abs(target - target_) > 1e-6) {
            target_ = target;
            active_ = true;
        }
        if (!active_) {
            last_time_ = now;
            return value_;
        }

        const double dt =
            std::clamp(std::chrono::duration<double>{now - last_time_}.count(), 0.0, 0.05);
        if (dt < budget.animation_step_period_s())
            return value_;
        last_time_ = now;

        const double accel = stiffness_ * (target_ - value_) - damping_ * velocity_;
        velocity_ += accel * dt;
        value_ += velocity_ * dt;

        if (std::abs(target_ - value_) < 1e-3 && std::abs(velocity_) < 1e-2) {
            value_ = target_;
            velocity_ = 0.0;
            active_ = false;
        }
        return value_;
    }

    double value() const noexcept { return value_; }
    bool is_active() const noexcept { return active_; }

private:
    double stiffness_ = 120.0;
    double damping_ = 20.0;
    double value_ = 0.0;
    double target_ = 0.0;
    double velocity_ = 0.0;
    Clock::time_point last_time_{};
    bool initialized_ = false;
    bool active_ = false;
};

// Low-frequency periodic blink helper for warning states (never exceeds safe packet budget).
class BlinkEffect {
public:
    explicit BlinkEffect(double hz = 2.0) noexcept
        : half_period_s_(0.5 / std::clamp(hz, 0.25, 5.0)) {}

    bool update(Clock::time_point now, bool enabled) noexcept {
        if (!enabled) {
            initialized_ = false;
            phase_on_ = true;
            return true;
        }
        if (!initialized_) {
            initialized_ = true;
            toggle_time_ = now;
            phase_on_ = true;
            return true;
        }
        const double elapsed = std::chrono::duration<double>{now - toggle_time_}.count();
        if (elapsed >= half_period_s_) {
            phase_on_ = !phase_on_;
            toggle_time_ = now;
        }
        return phase_on_;
    }

private:
    double half_period_s_ = 0.25;
    Clock::time_point toggle_time_{};
    bool initialized_ = false;
    bool phase_on_ = true;
};

// Bandwidth-aware sinusoidal breathing / scale pulse effect in [min_val, max_val].
class PulseEffect {
public:
    explicit PulseEffect(
        double min_val = 0.92, double max_val = 1.08, double period_s = 1.2) noexcept
        : min_val_(min_val)
        , max_val_(max_val)
        , period_s_(std::max(0.2, period_s)) {}

    double update(Clock::time_point now, bool enabled, const BandwidthBudget& budget) noexcept {
        if (!enabled || budget.snap_decorative_animations()) {
            initialized_ = false;
            value_ = 1.0;
            return value_;
        }
        if (!initialized_) {
            initialized_ = true;
            start_time_ = now;
            last_emit_time_ = now;
            value_ = min_val_;
            return value_;
        }
        const double since_emit = std::chrono::duration<double>{now - last_emit_time_}.count();
        if (since_emit < budget.animation_step_period_s())
            return value_;

        const double elapsed = std::chrono::duration<double>{now - start_time_}.count();
        const double phase = std::fmod(elapsed, period_s_) / period_s_;
        const double wave = 0.5 - 0.5 * std::cos(phase * 2.0 * std::numbers::pi_v<double>);
        value_ = min_val_ + (max_val_ - min_val_) * wave;
        last_emit_time_ = now;
        return value_;
    }

    double value() const noexcept { return value_; }

private:
    double min_val_ = 0.92;
    double max_val_ = 1.08;
    double period_s_ = 1.2;
    Clock::time_point start_time_{};
    Clock::time_point last_emit_time_{};
    double value_ = 1.0;
    bool initialized_ = false;
};

} // namespace rmcs_core::referee::app::ui::kit
