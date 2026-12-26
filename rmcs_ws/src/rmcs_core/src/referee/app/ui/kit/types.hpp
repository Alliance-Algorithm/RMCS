#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <numbers>

#include "referee/app/ui/shape/shape.hpp"

namespace rmcs_core::referee::app::ui::kit {

using Color = Shape::Color;
using Clock = std::chrono::steady_clock;

inline constexpr uint16_t kScreenWidth = screen_width;
inline constexpr uint16_t kScreenHeight = screen_height;
inline constexpr double kScreenCenterX = static_cast<double>(x_center);
inline constexpr double kScreenCenterY = static_cast<double>(y_center);
inline constexpr size_t kMaxRemoteShapes = 201;

struct Vec2 {
    double x = 0.0;
    double y = 0.0;

    constexpr Vec2 operator+(const Vec2& rhs) const noexcept { return {x + rhs.x, y + rhs.y}; }
    constexpr Vec2 operator-(const Vec2& rhs) const noexcept { return {x - rhs.x, y - rhs.y}; }
    constexpr Vec2 operator*(double scalar) const noexcept { return {x * scalar, y * scalar}; }
    constexpr Vec2 operator/(double scalar) const noexcept { return {x / scalar, y / scalar}; }
    constexpr Vec2& operator+=(const Vec2& rhs) noexcept {
        x += rhs.x;
        y += rhs.y;
        return *this;
    }
    constexpr Vec2& operator-=(const Vec2& rhs) noexcept {
        x -= rhs.x;
        y -= rhs.y;
        return *this;
    }
    constexpr bool operator==(const Vec2& rhs) const noexcept { return x == rhs.x && y == rhs.y; }

    double length() const noexcept { return std::hypot(x, y); }

    Vec2 rotated(double angle_rad) const noexcept {
        const double c = std::cos(angle_rad);
        const double s = std::sin(angle_rad);
        return {x * c - y * s, x * s + y * c};
    }

    static constexpr Vec2 lerp(const Vec2& a, const Vec2& b, double t) noexcept {
        return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t};
    }
};

constexpr Vec2 operator*(double scalar, const Vec2& v) noexcept { return v * scalar; }

struct Size2 {
    double width = 0.0;
    double height = 0.0;

    constexpr bool operator==(const Size2& rhs) const noexcept {
        return width == rhs.width && height == rhs.height;
    }
};

enum class Anchor : uint8_t {
    TOP_LEFT = 0,
    TOP_CENTER = 1,
    TOP_RIGHT = 2,
    CENTER_LEFT = 3,
    CENTER = 4,
    CENTER_RIGHT = 5,
    BOTTOM_LEFT = 6,
    BOTTOM_CENTER = 7,
    BOTTOM_RIGHT = 8,
};

enum class TextAlign : uint8_t {
    LEFT = 0,
    CENTER = 1,
    RIGHT = 2,
};

// Maps semantic importance onto RMCS CfsScheduler priority (larger = scheduled more often).
enum class PriorityTier : uint8_t {
    CRITICAL = 0,
    DYNAMIC = 1,
    NORMAL = 2,
    DECORATIVE = 3,
};

constexpr uint8_t priority_to_cfs(PriorityTier tier) noexcept {
    switch (tier) {
    case PriorityTier::CRITICAL: return 240;
    case PriorityTier::DYNAMIC: return 192;
    case PriorityTier::NORMAL: return 64;
    case PriorityTier::DECORATIVE:
    default: return 15;
    }
}

struct Rect {
    // Bottom-left origin matching RoboMaster referee screen coordinates (+Y up).
    double x = 0.0;
    double y = 0.0;
    double width = 0.0;
    double height = 0.0;

    constexpr double left() const noexcept { return x; }
    constexpr double right() const noexcept { return x + width; }
    constexpr double bottom() const noexcept { return y; }
    constexpr double top() const noexcept { return y + height; }
    constexpr Vec2 center() const noexcept { return {x + width * 0.5, y + height * 0.5}; }

    constexpr Vec2 anchor_point(Anchor anchor) const noexcept {
        switch (anchor) {
        case Anchor::TOP_LEFT: return {left(), top()};
        case Anchor::TOP_CENTER: return {x + width * 0.5, top()};
        case Anchor::TOP_RIGHT: return {right(), top()};
        case Anchor::CENTER_LEFT: return {left(), y + height * 0.5};
        case Anchor::CENTER: return center();
        case Anchor::CENTER_RIGHT: return {right(), y + height * 0.5};
        case Anchor::BOTTOM_LEFT: return {left(), bottom()};
        case Anchor::BOTTOM_CENTER: return {x + width * 0.5, bottom()};
        case Anchor::BOTTOM_RIGHT: return {right(), bottom()};
        default: return center();
        }
    }
};

constexpr Vec2 anchor_fraction(Anchor anchor) noexcept {
    switch (anchor) {
    case Anchor::TOP_LEFT: return {0.0, 1.0};
    case Anchor::TOP_CENTER: return {0.5, 1.0};
    case Anchor::TOP_RIGHT: return {1.0, 1.0};
    case Anchor::CENTER_LEFT: return {0.0, 0.5};
    case Anchor::CENTER: return {0.5, 0.5};
    case Anchor::CENTER_RIGHT: return {1.0, 0.5};
    case Anchor::BOTTOM_LEFT: return {0.0, 0.0};
    case Anchor::BOTTOM_CENTER: return {0.5, 0.0};
    case Anchor::BOTTOM_RIGHT: return {1.0, 0.0};
    default: return {0.5, 0.5};
    }
}

struct Transform2D {
    Vec2 position{0.0, 0.0};
    Vec2 scale{1.0, 1.0};
    double rotation_rad = 0.0;
    Vec2 pivot{0.0, 0.0};

    constexpr bool operator==(const Transform2D& rhs) const noexcept {
        return position == rhs.position && scale == rhs.scale && rotation_rad == rhs.rotation_rad
            && pivot == rhs.pivot;
    }
};

// 2D affine matrix: [ a  c  tx ; b  d  ty ; 0  0  1 ]
struct Mat2D {
    double a = 1.0;
    double b = 0.0;
    double c = 0.0;
    double d = 1.0;
    double tx = 0.0;
    double ty = 0.0;

    static constexpr Mat2D identity() noexcept { return {}; }

    static Mat2D from_transform(const Transform2D& t) noexcept {
        const double cos_r = std::cos(t.rotation_rad);
        const double sin_r = std::sin(t.rotation_rad);
        const double a = cos_r * t.scale.x;
        const double b = sin_r * t.scale.x;
        const double c = -sin_r * t.scale.y;
        const double d = cos_r * t.scale.y;
        // Apply pivot: T(position) * R * S * T(-pivot)
        const double tx = t.position.x - (a * t.pivot.x + c * t.pivot.y);
        const double ty = t.position.y - (b * t.pivot.x + d * t.pivot.y);
        return {a, b, c, d, tx, ty};
    }

    constexpr Mat2D operator*(const Mat2D& rhs) const noexcept {
        return {
            a * rhs.a + c * rhs.b, b * rhs.a + d * rhs.b,        a * rhs.c + c * rhs.d,
            b * rhs.c + d * rhs.d, a * rhs.tx + c * rhs.ty + tx, b * rhs.tx + d * rhs.ty + ty,
        };
    }

    constexpr Vec2 apply(const Vec2& p) const noexcept {
        return {a * p.x + c * p.y + tx, b * p.x + d * p.y + ty};
    }

    double scale_x() const noexcept { return std::hypot(a, b); }
    double scale_y() const noexcept { return std::hypot(c, d); }
    double uniform_scale() const noexcept { return 0.5 * (scale_x() + scale_y()); }
    double rotation_rad() const noexcept { return std::atan2(b, a); }
};

inline uint16_t clamp_screen_x(double x) noexcept {
    if (!std::isfinite(x))
        return 0;
    return static_cast<uint16_t>(
        std::clamp(static_cast<int>(std::lround(x)), 0, static_cast<int>(kScreenWidth - 1)));
}

inline uint16_t clamp_screen_y(double y) noexcept {
    if (!std::isfinite(y))
        return 0;
    return static_cast<uint16_t>(
        std::clamp(static_cast<int>(std::lround(y)), 0, static_cast<int>(kScreenHeight - 1)));
}

inline uint16_t clamp_stroke_width(double width) noexcept {
    if (!std::isfinite(width))
        return 1;
    return static_cast<uint16_t>(std::clamp(static_cast<int>(std::lround(width)), 1, 1023));
}

inline uint16_t clamp_radius(double radius) noexcept {
    if (!std::isfinite(radius))
        return 0;
    return static_cast<uint16_t>(std::clamp(static_cast<int>(std::lround(radius)), 0, 2047));
}

inline uint16_t wrap_deg_360(double deg) noexcept {
    if (!std::isfinite(deg))
        return 0;
    int wrapped = static_cast<int>(std::lround(deg)) % 360;
    if (wrapped < 0)
        wrapped += 360;
    return static_cast<uint16_t>(wrapped);
}

// Convert CCW radians (0 = +X or 0 = forward depending on caller convention) to RM referee deg:
// Matches existing RMCS convention: 0 rad -> 0 deg (12 o'clock), +angle CCW -> clockwise decrement.
inline uint16_t ccw_rad_to_referee_deg(double angle_rad) noexcept {
    return wrap_deg_360(
        (2.0 * std::numbers::pi_v<double> - angle_rad) * (180.0 / std::numbers::pi_v<double>));
}

// Coordinates bandwidth-aware animation pacing and 2027 base-HP logistics scaling.
class BandwidthBudget {
public:
    void set_bandwidth_scale(double lambda) noexcept {
        bandwidth_scale_ = std::clamp(std::isfinite(lambda) ? lambda : 1.0, 0.5, 1.0);
    }
    double bandwidth_scale() const noexcept { return bandwidth_scale_; }

    void set_max_packet_hz(double hz) noexcept { max_packet_hz_ = std::clamp(hz, 5.0, 30.0); }
    double max_packet_hz() const noexcept { return max_packet_hz_; }

    void begin_frame(Clock::time_point now) noexcept {
        now_ = now;
        last_animated_shapes_ = current_animated_shapes_;
        current_animated_shapes_ = 0;
    }

    void note_animated_shapes(size_t count) noexcept { current_animated_shapes_ += count; }

    Clock::time_point now() const noexcept { return now_; }

    // Recommended step period for animations based on 0x0104 (7 shapes/pkt) and lambda.
    double animation_step_period_s() const noexcept {
        const double effective_shapes_per_s = 7.0 * max_packet_hz_ * bandwidth_scale_ * 0.65;
        const double active = static_cast<double>(std::max<size_t>(last_animated_shapes_, 1));
        const double target_hz = std::clamp(effective_shapes_per_s / active, 4.0, 20.0);
        return 1.0 / target_hz;
    }

    // When base HP is critically low, decorative transitions snap directly to final state.
    bool snap_decorative_animations() const noexcept { return bandwidth_scale_ < 0.6; }

    double pixel_deadband() const noexcept { return bandwidth_scale_ < 0.75 ? 2.0 : 1.0; }

private:
    double bandwidth_scale_ = 1.0;
    double max_packet_hz_ = 25.0;
    size_t last_animated_shapes_ = 0;
    size_t current_animated_shapes_ = 0;
    Clock::time_point now_{};
};

} // namespace rmcs_core::referee::app::ui::kit
