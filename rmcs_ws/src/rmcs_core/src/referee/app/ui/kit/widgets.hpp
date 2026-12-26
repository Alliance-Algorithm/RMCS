#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>

#include "referee/app/ui/kit/layout.hpp"
#include "referee/app/ui/kit/primitives.hpp"
#include "referee/app/ui/kit/typography.hpp"

namespace rmcs_core::referee::app::ui::kit {

// Arc progress gauge supporting clockwise or counter-clockwise fill (1 shape slot).
class ArcGauge : public Node {
public:
    enum class Direction : uint8_t { CLOCKWISE = 0, COUNTER_CLOCKWISE = 1 };

    ArcGauge() { add_child(arc_); }

    void configure(
        double radius, double stroke_width, double anchor_deg, double max_span_deg,
        Direction direction, Color color = Color::PINK) noexcept {
        anchor_deg_ = anchor_deg;
        max_span_deg_ = std::clamp(max_span_deg, 1.0, 359.0);
        direction_ = direction;
        arc_.set_radius(radius);
        arc_.set_stroke_width(stroke_width);
        arc_.set_color(color);
        set_ratio(ratio_);
    }

    void set_ratio(double ratio) noexcept {
        ratio_ = std::clamp(std::isfinite(ratio) ? ratio : 0.0, 0.0, 1.0);
        const double span = std::max(1.0, max_span_deg_ * ratio_ + 1.0);
        if (direction_ == Direction::CLOCKWISE)
            arc_.set_angles(anchor_deg_, anchor_deg_ + span);
        else
            arc_.set_angles(anchor_deg_ - span, anchor_deg_);
    }

    void set_value(double value, double min_val, double max_val) noexcept {
        const double denom = max_val - min_val;
        if (denom <= 1e-9) {
            set_ratio(0.0);
            return;
        }
        set_ratio((value - min_val) / denom);
    }

    void set_energy_value(double voltage, double cutoff_voltage, double full_voltage) noexcept {
        const double clamped = std::clamp(voltage, cutoff_voltage, full_voltage);
        const double num = clamped * clamped - cutoff_voltage * cutoff_voltage;
        const double den = full_voltage * full_voltage - cutoff_voltage * cutoff_voltage;
        set_ratio(den > 1e-9 ? (num / den) : 0.0);
    }

    void set_color(Color color) noexcept { arc_.set_color(color); }
    void set_stroke_width(double width) noexcept { arc_.set_stroke_width(width); }
    ArcItem& arc() noexcept { return arc_; }

private:
    double anchor_deg_ = 0.0;
    double max_span_deg_ = 40.0;
    double ratio_ = 1.0;
    Direction direction_ = Direction::CLOCKWISE;
    ArcItem arc_{};
};

// Linear horizontal progress bar (2 shape slots: border rect + thick fill line).
class ProgressBar : public Node {
public:
    ProgressBar() {
        add_child(frame_);
        add_child(fill_);
        rebuild_geometry();
    }

    void configure(
        double width, double height, Color frame_color = Color::WHITE,
        Color fill_color = Color::GREEN, double border_width = 2.0) noexcept {
        width_ = std::max(width, 8.0);
        height_ = std::max(height, 4.0);
        border_width_ = std::max(border_width, 1.0);
        frame_.set_color(frame_color);
        frame_.set_stroke_width(border_width_);
        fill_.set_color(fill_color);
        set_size(width_, height_);
        rebuild_geometry();
    }

    void set_ratio(double ratio) noexcept {
        ratio = std::clamp(std::isfinite(ratio) ? ratio : 0.0, 0.0, 1.0);
        if (std::abs(ratio - ratio_) < 1e-3)
            return;
        ratio_ = ratio;
        rebuild_geometry();
    }

    void set_fill_color(Color color) noexcept { fill_.set_color(color); }
    void set_frame_color(Color color) noexcept { frame_.set_color(color); }

private:
    void rebuild_geometry() noexcept {
        frame_.set_rect({0.0, 0.0, width_, height_});
        const double pad = border_width_ + 1.0;
        const double inner_w = std::max(1.0, width_ - 2.0 * pad);
        const double inner_h = std::max(1.0, height_ - 2.0 * pad);
        const double fill_len = inner_w * ratio_;
        fill_.set_visible(fill_len >= 1.0);
        fill_.set_stroke_width(inner_h);
        fill_.set_points({pad, height_ * 0.5}, {pad + fill_len, height_ * 0.5});
    }

    double width_ = 120.0;
    double height_ = 14.0;
    double border_width_ = 2.0;
    double ratio_ = 1.0;
    RectItem frame_{};
    LineItem fill_{};
};

// Compact bordered status badge using protocol-native or vector label.
class StatusBadge : public Node {
public:
    StatusBadge() {
        add_child(frame_);
        add_child(label_);
        label_.set_align(TextAlign::CENTER);
        configure(96.0, 30.0, "READY", 16.0);
    }

    void configure(
        double width, double height, std::string_view text, double font_size = 16.0,
        Color frame_color = Color::WHITE, Color text_color = Color::WHITE) noexcept {
        width_ = width;
        height_ = height;
        set_size(width_, height_);
        frame_.set_rect({-width_ * 0.5, -height_ * 0.5, width_, height_});
        frame_.set_color(frame_color);
        frame_.set_stroke_width(2.0);
        label_.set_pos(0.0, font_size * 0.35);
        label_.set_font_size(font_size);
        label_.set_color(text_color);
        label_.set_text(text);
    }

    void set_text(std::string_view text) noexcept { label_.set_text(text); }
    void set_colors(Color frame_color, Color text_color) noexcept {
        frame_.set_color(frame_color);
        label_.set_color(text_color);
    }

private:
    double width_ = 96.0;
    double height_ = 30.0;
    RectItem frame_{};
    NativeLabel label_{};
};

// Visual-parity scene-graph replacement for RMCS StatusRing (all 4 gauges, ticks, and brackets).
// Local origin is ring center (typically screen center 960, 540).
class StatusRingView : public Node {
public:
    StatusRingView(
        double supercap_limit = 26.5, double battery_limit = 26.5, double friction_limit = 600.0,
        int16_t bullet_limit = 300, bool show_supercap = true, bool show_battery = true)
        : show_supercap_(show_supercap)
        , show_battery_(show_battery) {
        init_children();
        set_limits(supercap_limit, battery_limit, friction_limit, bullet_limit);
    }

    void set_limits(
        double supercap_limit, double battery_limit, double friction_limit,
        int16_t bullet_limit) noexcept {
        supercap_limit_ = supercap_limit;
        battery_limit_ = battery_limit;
        friction_limit_ = friction_limit;
        bullet_limit_ = bullet_limit;

        int scale_angle = 5;
        double value = 0.0;
        for (size_t i = 0; i < 4; ++i) {
            scale_angle += kVisibleAngle / 4;
            value += static_cast<double>(bullet_limit_) / 4.0;

            bullet_scales_[i].set_radius(kVisibleRadius - kRingWidth - 30);
            bullet_scales_[i].set_angles(90 + scale_angle - 1, 90 + scale_angle);
            bullet_scales_[i].set_stroke_width(kRingWidth + 10);
            bullet_scales_[i].set_color(Color::WHITE);

            const double r = static_cast<double>(kVisibleRadius - kRingWidth + 30);
            const double angle =
                static_cast<double>(-scale_angle) * std::numbers::pi_v<double> / 180.0;
            bullet_scale_numbers_[i].set_pos(r * std::cos(angle), r * std::sin(angle));
            bullet_scale_numbers_[i].set_color(Color::WHITE);
            bullet_scale_numbers_[i].set_font_size(15);
            bullet_scale_numbers_[i].set_stroke_width(2);
            bullet_scale_numbers_[i].set_value(static_cast<int32_t>(value));
        }
    }

    void update_auto_aim_enable(bool enable) noexcept {
        update_static_enable(enable, enable ? Color::GREEN : Color::WHITE);
    }

    void update_static_enable(bool enable, Color color) noexcept {
        for (auto& bracket : corner_brackets_)
            bracket.set_color(color);
        if (enable == last_static_enable_)
            return;
        last_static_enable_ = enable;

        const double width = static_cast<double>(kRingWidth + (enable ? 50 : 10));
        const double span = enable ? 1.0 : 2.0;
        for (auto& bracket : corner_brackets_)
            bracket.set_stroke_width(width);

        corner_brackets_[0].set_angles(275 + kVisibleAngle + 1, 275 + kVisibleAngle + 1 + span);
        corner_brackets_[1].set_angles(265 - kVisibleAngle - 1 - span, 265 - kVisibleAngle - 1);
        corner_brackets_[2].set_angles(85 - kVisibleAngle - 1 - span, 85 - kVisibleAngle - 1);
        corner_brackets_[3].set_angles(95 + kVisibleAngle + 1, 95 + kVisibleAngle + 1 + span);
    }

    void update_supercap(double voltage, bool enable) noexcept {
        supercap_gauge_.set_value(voltage, 8.0, supercap_limit_);
        apply_supercap_color(voltage, enable);
    }

    void update_supercap_energy(double voltage, bool enable, double cutoff_voltage) noexcept {
        supercap_gauge_.set_energy_value(voltage, cutoff_voltage, supercap_limit_);
        apply_supercap_color(voltage, enable);
    }

    void update_battery_power(double voltage) noexcept {
        if (!std::isfinite(voltage))
            return;
        if (dual_voltage_enabled_) {
            battery_gauge_.arc().set_angles(voltage_arc_start(voltage), kBatteryArcEnd);
        } else {
            battery_gauge_.set_value(voltage, 20.0, 25.7);
        }
        if (voltage > 23.18)
            battery_gauge_.set_color(Color::GREEN);
        else if (voltage > 22.05)
            battery_gauge_.set_color(Color::YELLOW);
        else if (voltage > 21.40)
            battery_gauge_.set_color(Color::ORANGE);
        else
            battery_gauge_.set_color(Color::PINK);
    }

    void enable_dual_voltage_scale() noexcept {
        if (!dual_voltage_enabled_) {
            dual_voltage_enabled_ = true;
            dual_voltage_scale_.set_visible(show_battery_);
        }
    }

    void update_buffer_capacitor_voltage(double voltage) noexcept {
        if (!dual_voltage_enabled_)
            return;
        const bool valid = std::isfinite(voltage);
        buffer_cap_arc_.set_visible(show_battery_ && valid);
        if (valid)
            buffer_cap_arc_.set_angles(voltage_arc_start(voltage), kBatteryArcEnd);
    }

    void update_friction_wheel_speed(double velocity, bool enable) noexcept {
        friction_gauge_.set_value(velocity, 0.0, friction_limit_);
        friction_gauge_.set_color(enable ? Color::GREEN : Color::PINK);
    }

    void update_bullet_allowance(uint16_t raw_value) noexcept {
        const auto allowance = std::bit_cast<int16_t>(raw_value);
        bullet_gauge_.set_value(
            static_cast<double>(allowance), 0.0, static_cast<double>(bullet_limit_));
        if (allowance < bullet_limit_ / 8)
            bullet_gauge_.set_color(Color::PINK);
        else if (allowance < bullet_limit_ / 4)
            bullet_gauge_.set_color(Color::ORANGE);
        else
            bullet_gauge_.set_color(Color::GREEN);
    }

private:
    static constexpr int kRingWidth = 15;
    static constexpr int kVisibleRadius = 400;
    static constexpr int kVisibleAngle = 40;
    static constexpr double kBatteryArcEnd = 265.0;
    static constexpr double kVoltageMin = 20.0;
    static constexpr double kVoltageMax = 30.0;
    static constexpr size_t kVoltageTickCount = 2;
    static constexpr double kVoltageLabelFontSize = 15.0;
    static constexpr double kCapacitorRadius = kVisibleRadius - kRingWidth - 17;

    static double voltage_angle(double voltage) noexcept {
        const double ratio = std::clamp(voltage - kVoltageMin, 0.0, kVoltageMax - kVoltageMin)
                           / (kVoltageMax - kVoltageMin);
        return kBatteryArcEnd - std::round(static_cast<double>(kVisibleAngle) * ratio);
    }

    static double voltage_arc_start(double voltage) noexcept {
        return std::min(voltage_angle(voltage), kBatteryArcEnd - 1.0);
    }

    void init_children() noexcept {
        const double r = static_cast<double>(kVisibleRadius - kRingWidth);

        supercap_gauge_.configure(
            r, kRingWidth, 275.0, kVisibleAngle, ArcGauge::Direction::CLOCKWISE, Color::PINK);
        supercap_gauge_.set_visible(show_supercap_);
        supercap_gauge_.set_priority(PriorityTier::DYNAMIC);
        add_child(supercap_gauge_);

        battery_gauge_.configure(
            r, kRingWidth, 265.0, kVisibleAngle, ArcGauge::Direction::COUNTER_CLOCKWISE,
            Color::PINK);
        battery_gauge_.set_visible(show_battery_);
        battery_gauge_.set_priority(PriorityTier::NORMAL);
        add_child(battery_gauge_);

        friction_gauge_.configure(
            r, kRingWidth, 85.0, kVisibleAngle, ArcGauge::Direction::COUNTER_CLOCKWISE,
            Color::PINK);
        friction_gauge_.set_priority(PriorityTier::DYNAMIC);
        add_child(friction_gauge_);

        bullet_gauge_.configure(
            r, kRingWidth, 95.0, kVisibleAngle, ArcGauge::Direction::CLOCKWISE, Color::PINK);
        bullet_gauge_.set_priority(PriorityTier::DYNAMIC);
        add_child(bullet_gauge_);

        line_left_center_.set_points(
            {-static_cast<double>(kVisibleRadius), 0.0},
            {-static_cast<double>(kVisibleRadius) + kRingWidth + 10.0, 0.0});
        line_left_center_.set_stroke_width(40.0);
        line_left_center_.set_color(Color::WHITE);
        line_left_center_.set_priority(PriorityTier::DECORATIVE);
        add_child(line_left_center_);

        line_right_center_.set_points(
            {static_cast<double>(kVisibleRadius), 0.0},
            {static_cast<double>(kVisibleRadius) - kRingWidth - 10.0, 0.0});
        line_right_center_.set_stroke_width(40.0);
        line_right_center_.set_color(Color::WHITE);
        line_right_center_.set_priority(PriorityTier::DECORATIVE);
        add_child(line_right_center_);

        for (auto& bracket : corner_brackets_) {
            bracket.set_radius(r);
            bracket.set_stroke_width(kRingWidth + 10);
            bracket.set_color(Color::WHITE);
            bracket.set_priority(PriorityTier::NORMAL);
            add_child(bracket);
        }
        corner_brackets_[0].set_angles(275 + kVisibleAngle + 1, 275 + kVisibleAngle + 3);
        corner_brackets_[1].set_angles(265 - kVisibleAngle - 3, 265 - kVisibleAngle - 1);
        corner_brackets_[2].set_angles(85 - kVisibleAngle - 3, 85 - kVisibleAngle - 1);
        corner_brackets_[3].set_angles(95 + kVisibleAngle + 1, 95 + kVisibleAngle + 3);

        for (size_t i = 0; i < 4; ++i) {
            bullet_scales_[i].set_priority(PriorityTier::DECORATIVE);
            bullet_scale_numbers_[i].set_priority(PriorityTier::DECORATIVE);
            add_child(bullet_scales_[i]);
            add_child(bullet_scale_numbers_[i]);
        }

        // Optional 20V-30V dual voltage scale for battery + buffer capacitor (hidden until
        // enabled).
        dual_voltage_scale_.set_visible(false);
        add_child(dual_voltage_scale_);

        static constexpr std::array<int32_t, kVoltageTickCount> kVoltageMarks = {22, 26};
        const double label_radius = static_cast<double>(kVisibleRadius - kRingWidth + 30);
        for (size_t i = 0; i < kVoltageTickCount; ++i) {
            const double voltage = static_cast<double>(kVoltageMarks[i]);
            const double angle = voltage_angle(voltage);

            voltage_ticks_[i].set_radius(kVisibleRadius - kRingWidth - 30);
            voltage_ticks_[i].set_angles(angle, angle + 1.0);
            voltage_ticks_[i].set_stroke_width(14.0);
            voltage_ticks_[i].set_color(Color::WHITE);
            voltage_ticks_[i].set_priority(PriorityTier::DECORATIVE);
            dual_voltage_scale_.add_child(voltage_ticks_[i]);

            const double radians = (270.0 - angle) * std::numbers::pi_v<double> / 180.0;
            voltage_labels_[i].set_pos(
                -std::round(label_radius * std::cos(radians)) - 2.0 * kVoltageLabelFontSize,
                -std::round(label_radius * std::sin(radians)));
            voltage_labels_[i].set_font_size(kVoltageLabelFontSize);
            voltage_labels_[i].set_stroke_width(2.0);
            voltage_labels_[i].set_color(Color::WHITE);
            voltage_labels_[i].set_value(kVoltageMarks[i]);
            voltage_labels_[i].set_priority(PriorityTier::DECORATIVE);
            dual_voltage_scale_.add_child(voltage_labels_[i]);
        }

        buffer_cap_arc_.set_radius(kCapacitorRadius);
        buffer_cap_arc_.set_stroke_width(7.0);
        buffer_cap_arc_.set_color(Color::CYAN);
        buffer_cap_arc_.set_angles(kBatteryArcEnd - 1.0, kBatteryArcEnd);
        buffer_cap_arc_.set_priority(PriorityTier::DYNAMIC);
        buffer_cap_arc_.set_visible(false);
        dual_voltage_scale_.add_child(buffer_cap_arc_);
    }

    void apply_supercap_color(double voltage, bool enable) noexcept {
        if (voltage > 20.0)
            supercap_gauge_.set_color(enable ? Color::CYAN : Color::GREEN);
        else if (voltage > 13.5)
            supercap_gauge_.set_color(enable ? Color::YELLOW : Color::ORANGE);
        else
            supercap_gauge_.set_color(enable ? Color::PURPLE : Color::PINK);
    }

    double supercap_limit_ = 26.5;
    double battery_limit_ = 26.5;
    double friction_limit_ = 600.0;
    int16_t bullet_limit_ = 300;
    bool show_supercap_ = true;
    bool show_battery_ = true;
    bool last_static_enable_ = false;
    bool dual_voltage_enabled_ = false;

    ArcGauge supercap_gauge_{};
    ArcGauge battery_gauge_{};
    ArcGauge friction_gauge_{};
    ArcGauge bullet_gauge_{};

    LineItem line_left_center_{};
    LineItem line_right_center_{};
    std::array<ArcItem, 4> corner_brackets_{};
    std::array<ArcItem, 4> bullet_scales_{};
    std::array<NativeInt, 4> bullet_scale_numbers_{};

    GroupNode dual_voltage_scale_{};
    std::array<ArcItem, kVoltageTickCount> voltage_ticks_{};
    std::array<NativeInt, kVoltageTickCount> voltage_labels_{};
    ArcItem buffer_cap_arc_{};
};

// Reusable chassis heading + 4-leg deformable top-view indicator (visual parity with legacy
// widget).
class ChassisOverlayView : public Node {
public:
    ChassisOverlayView() {
        direction_arc_.set_radius(84.0);
        direction_arc_.set_stroke_width(8.0);
        direction_arc_.set_color(Color::PINK);
        direction_arc_.set_midpoint_span(0.0, 30.0);
        direction_arc_.set_priority(PriorityTier::CRITICAL);
        add_child(direction_arc_);

        for (auto& leg : legs_) {
            leg.set_priority(PriorityTier::DYNAMIC);
            leg.set_visible(false);
            add_child(leg);
        }
    }

    void set_direction_style(
        Color color, double midpoint_deg = 0.0, double half_span_deg = 30.0) noexcept {
        direction_arc_.set_color(color);
        direction_arc_.set_midpoint_span(midpoint_deg, half_span_deg);
    }

    void set_leg_angle_range(double min_angle_deg, double max_angle_deg) noexcept {
        min_angle_rad_ = min_angle_deg * (std::numbers::pi_v<double> / 180.0);
        max_angle_rad_ = max_angle_deg * (std::numbers::pi_v<double> / 180.0);
        if (min_angle_rad_ > max_angle_rad_)
            std::swap(min_angle_rad_, max_angle_rad_);
    }

    void set_legs_visible(bool visible) noexcept {
        for (auto& leg : legs_)
            leg.set_visible(visible);
    }

    void update_legs(
        double chassis_angle_rad, const std::array<double, 4>& leg_angles_rad,
        bool active_suspension) noexcept {
        if (max_angle_rad_ - min_angle_rad_ <= 1e-6) {
            set_legs_visible(false);
            return;
        }
        if (std::isfinite(chassis_angle_rad))
            last_chassis_angle_rad_ = chassis_angle_rad;

        const Color leg_color = active_suspension ? Color::YELLOW : Color::WHITE;
        for (size_t i = 0; i < 4; ++i) {
            if (std::isfinite(leg_angles_rad[i]))
                last_leg_angles_rad_[i] = leg_angles_rad[i];

            const double norm = std::clamp(
                (last_leg_angles_rad_[i] - min_angle_rad_) / (max_angle_rad_ - min_angle_rad_), 0.0,
                1.0);
            const double radius = kLegRadiusFar - norm * (kLegRadiusFar - kLegRadiusNear);
            const double half_angle =
                kProneHalfAngleDeg - norm * (kProneHalfAngleDeg - kUprightHalfAngleDeg);
            const double width = kProneLegWidth + norm * (kUprightLegWidth - kProneLegWidth);
            const double midpoint_deg = static_cast<double>(
                ccw_rad_to_referee_deg(last_chassis_angle_rad_ + kLegBaseMidAnglesRad[i]));

            legs_[i].set_visible(true);
            legs_[i].set_radius(radius);
            legs_[i].set_stroke_width(width);
            legs_[i].set_color(leg_color);
            legs_[i].set_midpoint_span(midpoint_deg, half_angle);
        }
    }

private:
    static constexpr double kDegToRad = std::numbers::pi_v<double> / 180.0;
    static constexpr double kLegRadiusNear = 102.0;
    static constexpr double kLegRadiusFar = 132.0;
    static constexpr double kProneLegWidth = 6.0;
    static constexpr double kUprightLegWidth = 16.0;
    static constexpr double kUprightHalfAngleDeg = 10.0;
    static constexpr double kProneHalfAngleDeg = 6.0;
    static constexpr double kPairOffsetDeg = 28.0;

    static constexpr std::array<double, 4> kLegBaseMidAnglesRad = {
        kPairOffsetDeg * kDegToRad,
        std::numbers::pi_v<double> - kPairOffsetDeg * kDegToRad,
        std::numbers::pi_v<double> + kPairOffsetDeg * kDegToRad,
        -kPairOffsetDeg * kDegToRad,
    };

    double min_angle_rad_ = 8.0 * kDegToRad;
    double max_angle_rad_ = 58.0 * kDegToRad;
    double last_chassis_angle_rad_ = 0.0;
    std::array<double, 4> last_leg_angles_rad_ = {
        58.0 * kDegToRad,
        58.0 * kDegToRad,
        58.0 * kDegToRad,
        58.0 * kDegToRad,
    };

    ArcItem direction_arc_{};
    std::array<ArcItem, 4> legs_{};
};

} // namespace rmcs_core::referee::app::ui::kit
