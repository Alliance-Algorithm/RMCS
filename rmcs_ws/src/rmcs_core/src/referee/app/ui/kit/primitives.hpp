#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>

#include "referee/app/ui/kit/node.hpp"
#include "referee/app/ui/shape/shape.hpp"

namespace rmcs_core::referee::app::ui::kit {

inline void apply_shape_sync_state(Shape& shape, const SyncState& state) noexcept {
    shape.set_layer(state.layer);
    shape.set_priority(priority_to_cfs(state.priority));
    shape.set_sync_redundancy(state.animating ? 1 : 4);
    shape.set_visible(state.visible);
}

class LineItem : public Node {
public:
    LineItem() = default;
    LineItem(Vec2 p1, Vec2 p2, Color color = Color::WHITE, double stroke_width = 2.0)
        : p1_(p1)
        , p2_(p2)
        , color_(color)
        , stroke_width_(stroke_width) {}

    void set_points(Vec2 p1, Vec2 p2) noexcept {
        if (p1_ == p1 && p2_ == p2)
            return;
        p1_ = p1;
        p2_ = p2;
        mark_content_dirty();
    }

    void set_color(Color color) noexcept {
        if (color_ == color)
            return;
        color_ = color;
        mark_content_dirty();
    }
    Color color() const noexcept { return color_; }

    void set_stroke_width(double width) noexcept {
        if (stroke_width_ == width)
            return;
        stroke_width_ = width;
        mark_content_dirty();
    }

    size_t shape_slot_count() const noexcept override { return 1; }

protected:
    void on_sync(const SyncState& state, BandwidthBudget&) override {
        apply_shape_sync_state(line_, state);
        if (!state.visible)
            return;
        const Vec2 wp1 = state.world_matrix.apply(p1_);
        const Vec2 wp2 = state.world_matrix.apply(p2_);
        line_.set_color(color_);
        line_.set_width(clamp_stroke_width(stroke_width_ * state.world_matrix.uniform_scale()));
        line_.set_xy(clamp_screen_x(wp1.x), clamp_screen_y(wp1.y));
        line_.set_x2y2(clamp_screen_x(wp2.x), clamp_screen_y(wp2.y));
    }

private:
    Vec2 p1_{0.0, 0.0};
    Vec2 p2_{0.0, 0.0};
    Color color_ = Color::WHITE;
    double stroke_width_ = 2.0;
    Line line_{};
};

// Axis-aligned protocol Rectangle (1 shape slot). Use PolygonItem<4> if arbitrary rotation is
// needed.
class RectItem : public Node {
public:
    RectItem() = default;
    RectItem(Rect local_rect, Color color = Color::WHITE, double stroke_width = 2.0)
        : local_rect_(local_rect)
        , color_(color)
        , stroke_width_(stroke_width) {
        set_size(local_rect.width, local_rect.height);
    }

    void set_rect(Rect rect) noexcept {
        if (local_rect_.x == rect.x && local_rect_.y == rect.y && local_rect_.width == rect.width
            && local_rect_.height == rect.height)
            return;
        local_rect_ = rect;
        set_size(rect.width, rect.height);
        mark_content_dirty();
    }

    void set_color(Color color) noexcept {
        if (color_ == color)
            return;
        color_ = color;
        mark_content_dirty();
    }
    Color color() const noexcept { return color_; }

    void set_stroke_width(double width) noexcept {
        if (stroke_width_ == width)
            return;
        stroke_width_ = width;
        mark_content_dirty();
    }

    size_t shape_slot_count() const noexcept override { return 1; }

protected:
    void on_sync(const SyncState& state, BandwidthBudget&) override {
        apply_shape_sync_state(rect_, state);
        if (!state.visible)
            return;
        const Vec2 p1 = state.world_matrix.apply({local_rect_.left(), local_rect_.bottom()});
        const Vec2 p2 = state.world_matrix.apply({local_rect_.right(), local_rect_.top()});
        rect_.set_color(color_);
        rect_.set_width(clamp_stroke_width(stroke_width_ * state.world_matrix.uniform_scale()));
        rect_.set_xy(clamp_screen_x(p1.x), clamp_screen_y(p1.y));
        rect_.set_x2y2(clamp_screen_x(p2.x), clamp_screen_y(p2.y));
    }

private:
    Rect local_rect_{0.0, 0.0, 40.0, 20.0};
    Color color_ = Color::WHITE;
    double stroke_width_ = 2.0;
    Rectangle rect_{};
};

class CircleItem : public Node {
public:
    CircleItem() = default;
    CircleItem(double radius, Color color = Color::WHITE, double stroke_width = 2.0)
        : rx_(radius)
        , ry_(radius)
        , color_(color)
        , stroke_width_(stroke_width) {
        set_size(radius * 2.0, radius * 2.0);
    }

    void set_radius(double r) noexcept { set_radii(r, r); }
    void set_radii(double rx, double ry) noexcept {
        if (rx_ == rx && ry_ == ry)
            return;
        rx_ = rx;
        ry_ = ry;
        set_size(rx * 2.0, ry * 2.0);
        mark_content_dirty();
    }

    void set_color(Color color) noexcept {
        if (color_ == color)
            return;
        color_ = color;
        mark_content_dirty();
    }
    Color color() const noexcept { return color_; }

    void set_stroke_width(double width) noexcept {
        if (stroke_width_ == width)
            return;
        stroke_width_ = width;
        mark_content_dirty();
    }

    size_t shape_slot_count() const noexcept override { return 1; }

protected:
    void on_sync(const SyncState& state, BandwidthBudget&) override {
        apply_shape_sync_state(circle_, state);
        if (!state.visible)
            return;
        const Vec2 center = state.world_matrix.apply({0.0, 0.0});
        circle_.set_color(color_);
        circle_.set_width(clamp_stroke_width(stroke_width_ * state.world_matrix.uniform_scale()));
        circle_.set_xy(clamp_screen_x(center.x), clamp_screen_y(center.y));
        circle_.set_rx(clamp_radius(rx_ * state.world_matrix.scale_x()));
        circle_.set_ry(clamp_radius(ry_ * state.world_matrix.scale_y()));
    }

private:
    double rx_ = 10.0;
    double ry_ = 10.0;
    Color color_ = Color::WHITE;
    double stroke_width_ = 2.0;
    Circle circle_{};
};

using EllipseItem = CircleItem;

// Protocol Arc: 0 deg = 12 o'clock, increasing clockwise; inherits parent rotation cleanly.
class ArcItem : public Node {
public:
    ArcItem() = default;
    ArcItem(
        double radius, double start_deg, double end_deg, Color color = Color::WHITE,
        double stroke_width = 4.0)
        : rx_(radius)
        , ry_(radius)
        , start_deg_(start_deg)
        , end_deg_(end_deg)
        , color_(color)
        , stroke_width_(stroke_width) {
        set_size(radius * 2.0, radius * 2.0);
    }

    void set_radius(double r) noexcept { set_radii(r, r); }
    void set_radii(double rx, double ry) noexcept {
        if (rx_ == rx && ry_ == ry)
            return;
        rx_ = rx;
        ry_ = ry;
        set_size(rx * 2.0, ry * 2.0);
        mark_content_dirty();
    }

    void set_angles(double start_deg, double end_deg) noexcept {
        if (start_deg_ == start_deg && end_deg_ == end_deg)
            return;
        start_deg_ = start_deg;
        end_deg_ = end_deg;
        mark_content_dirty();
    }

    void set_midpoint_span(double midpoint_deg, double half_span_deg) noexcept {
        set_angles(midpoint_deg - half_span_deg, midpoint_deg + half_span_deg);
    }

    void set_color(Color color) noexcept {
        if (color_ == color)
            return;
        color_ = color;
        mark_content_dirty();
    }
    Color color() const noexcept { return color_; }

    void set_stroke_width(double width) noexcept {
        if (stroke_width_ == width)
            return;
        stroke_width_ = width;
        mark_content_dirty();
    }

    size_t shape_slot_count() const noexcept override { return 1; }

protected:
    void on_sync(const SyncState& state, BandwidthBudget&) override {
        apply_shape_sync_state(arc_, state);
        if (!state.visible)
            return;
        const Vec2 center = state.world_matrix.apply({0.0, 0.0});
        // World rotation is CCW radians; referee arc angle is CW degrees.
        const double cw_rot_deg =
            -state.world_matrix.rotation_rad() * (180.0 / std::numbers::pi_v<double>);
        arc_.set_color(color_);
        arc_.set_width(clamp_stroke_width(stroke_width_ * state.world_matrix.uniform_scale()));
        arc_.set_xy(clamp_screen_x(center.x), clamp_screen_y(center.y));
        arc_.set_rx(clamp_radius(rx_ * state.world_matrix.scale_x()));
        arc_.set_ry(clamp_radius(ry_ * state.world_matrix.scale_y()));
        arc_.set_angle_start(wrap_deg_360(start_deg_ + cw_rot_deg));
        arc_.set_angle_end(wrap_deg_360(end_deg_ + cw_rot_deg));
    }

private:
    double rx_ = 50.0;
    double ry_ = 50.0;
    double start_deg_ = 0.0;
    double end_deg_ = 90.0;
    Color color_ = Color::WHITE;
    double stroke_width_ = 4.0;
    Arc arc_{};
};

// Fixed-capacity polyline or closed polygon supporting arbitrary 2D rotation/scaling.
template <size_t MaxVertices, bool Closed = false>
class PolylineItem : public Node {
public:
    static constexpr size_t kMaxSegments =
        Closed ? MaxVertices : (MaxVertices > 0 ? MaxVertices - 1 : 0);

    PolylineItem() = default;

    void set_vertices(std::initializer_list<Vec2> pts) noexcept {
        count_ = std::min(pts.size(), MaxVertices);
        size_t i = 0;
        for (const auto& pt : pts) {
            if (i >= count_)
                break;
            vertices_[i++] = pt;
        }
        mark_content_dirty();
    }

    void set_vertex(size_t index, Vec2 pt) noexcept {
        if (index >= MaxVertices)
            return;
        if (index >= count_)
            count_ = index + 1;
        if (vertices_[index] == pt)
            return;
        vertices_[index] = pt;
        mark_content_dirty();
    }

    void set_vertex_count(size_t count) noexcept {
        count = std::min(count, MaxVertices);
        if (count_ == count)
            return;
        count_ = count;
        mark_content_dirty();
    }

    void set_color(Color color) noexcept {
        if (color_ == color)
            return;
        color_ = color;
        mark_content_dirty();
    }

    void set_stroke_width(double width) noexcept {
        if (stroke_width_ == width)
            return;
        stroke_width_ = width;
        mark_content_dirty();
    }

    size_t shape_slot_count() const noexcept override { return active_segment_count(); }

protected:
    void on_sync(const SyncState& state, BandwidthBudget&) override {
        const size_t segs = active_segment_count();
        const uint16_t width =
            clamp_stroke_width(stroke_width_ * state.world_matrix.uniform_scale());
        for (size_t i = 0; i < kMaxSegments; ++i) {
            SyncState seg_state = state;
            seg_state.visible = state.visible && (i < segs);
            apply_shape_sync_state(segments_[i], seg_state);
            if (!seg_state.visible)
                continue;
            const Vec2 a = state.world_matrix.apply(vertices_[i]);
            const Vec2 b = state.world_matrix.apply(vertices_[(i + 1) % count_]);
            segments_[i].set_color(color_);
            segments_[i].set_width(width);
            segments_[i].set_xy(clamp_screen_x(a.x), clamp_screen_y(a.y));
            segments_[i].set_x2y2(clamp_screen_x(b.x), clamp_screen_y(b.y));
        }
    }

private:
    size_t active_segment_count() const noexcept {
        if (count_ < 2)
            return 0;
        return Closed ? count_ : (count_ - 1);
    }

    std::array<Vec2, MaxVertices> vertices_{};
    size_t count_ = 0;
    Color color_ = Color::WHITE;
    double stroke_width_ = 2.0;
    std::array<Line, kMaxSegments> segments_{};
};

template <size_t MaxVertices>
using PolygonItem = PolylineItem<MaxVertices, true>;

// Chamfered 8-edge tactical frame centered on local origin (rotatable & scalable, 8 Line slots).
class RoundedBoxItem : public Node {
public:
    RoundedBoxItem() { rebuild_vertices(); }
    RoundedBoxItem(
        double width, double height, double chamfer = 8.0, Color color = Color::WHITE,
        double stroke_width = 2.0)
        : width_(width)
        , height_(height)
        , chamfer_(chamfer) {
        poly_.set_color(color);
        poly_.set_stroke_width(stroke_width);
        add_child(poly_);
        rebuild_vertices();
    }

    void set_box(double width, double height, double chamfer = 8.0) noexcept {
        if (width_ == width && height_ == height && chamfer_ == chamfer)
            return;
        width_ = width;
        height_ = height;
        chamfer_ = chamfer;
        rebuild_vertices();
    }

    void set_color(Color color) noexcept { poly_.set_color(color); }
    void set_stroke_width(double w) noexcept { poly_.set_stroke_width(w); }

    size_t shape_slot_count() const noexcept override { return 0; }

private:
    void rebuild_vertices() noexcept {
        if (poly_.parent() == nullptr)
            add_child(poly_);
        const double hw = width_ * 0.5;
        const double hh = height_ * 0.5;
        const double c = std::clamp(chamfer_, 0.0, std::min(hw, hh));
        set_size(width_, height_);
        poly_.set_vertices({
            {-hw + c, -hh},
            {hw - c, -hh},
            {hw, -hh + c},
            {hw, hh - c},
            {hw - c, hh},
            {-hw + c, hh},
            {-hw, hh - c},
            {-hw, -hh + c},
        });
    }

    double width_ = 80.0;
    double height_ = 32.0;
    double chamfer_ = 6.0;
    PolygonItem<8> poly_{};
};

// Reusable linear or radial tick ruler.
template <size_t MaxTicks>
class TickScaleItem : public Node {
public:
    enum class Mode : uint8_t { LINEAR_HORIZONTAL = 0, LINEAR_VERTICAL = 1, RADIAL = 2 };

    TickScaleItem() = default;

    void configure_linear(
        Mode mode, size_t count, double spacing, double minor_len, double major_len,
        size_t major_every = 2, Color color = Color::WHITE, double stroke_width = 2.0) noexcept {
        mode_ = mode;
        count_ = std::min(count, MaxTicks);
        spacing_ = spacing;
        minor_len_ = minor_len;
        major_len_ = major_len;
        major_every_ = std::max<size_t>(major_every, 1);
        color_ = color;
        stroke_width_ = stroke_width;
        mark_content_dirty();
    }

    void configure_radial(
        size_t count, double inner_radius, double minor_len, double major_len, double start_deg,
        double step_deg, size_t major_every = 2, Color color = Color::WHITE,
        double stroke_width = 2.0) noexcept {
        mode_ = Mode::RADIAL;
        count_ = std::min(count, MaxTicks);
        inner_radius_ = inner_radius;
        minor_len_ = minor_len;
        major_len_ = major_len;
        start_deg_ = start_deg;
        step_deg_ = step_deg;
        major_every_ = std::max<size_t>(major_every, 1);
        color_ = color;
        stroke_width_ = stroke_width;
        mark_content_dirty();
    }

    void set_color(Color color) noexcept {
        if (color_ == color)
            return;
        color_ = color;
        mark_content_dirty();
    }

    size_t shape_slot_count() const noexcept override { return count_; }

protected:
    void on_sync(const SyncState& state, BandwidthBudget&) override {
        const uint16_t width =
            clamp_stroke_width(stroke_width_ * state.world_matrix.uniform_scale());
        for (size_t i = 0; i < MaxTicks; ++i) {
            SyncState tick_state = state;
            tick_state.visible = state.visible && (i < count_);
            apply_shape_sync_state(ticks_[i], tick_state);
            if (!tick_state.visible)
                continue;
            const double len = (i % major_every_ == 0) ? major_len_ : minor_len_;
            Vec2 p1{}, p2{};
            if (mode_ == Mode::LINEAR_HORIZONTAL) {
                const double x = static_cast<double>(i) * spacing_;
                p1 = {x, -len * 0.5};
                p2 = {x, len * 0.5};
            } else if (mode_ == Mode::LINEAR_VERTICAL) {
                const double y = static_cast<double>(i) * spacing_;
                p1 = {-len * 0.5, y};
                p2 = {len * 0.5, y};
            } else {
                const double deg = start_deg_ + static_cast<double>(i) * step_deg_;
                const double rad = deg * (std::numbers::pi_v<double> / 180.0);
                const Vec2 dir{std::sin(rad), std::cos(rad)};
                p1 = dir * inner_radius_;
                p2 = dir * (inner_radius_ + len);
            }
            const Vec2 wp1 = state.world_matrix.apply(p1);
            const Vec2 wp2 = state.world_matrix.apply(p2);
            ticks_[i].set_color(color_);
            ticks_[i].set_width(width);
            ticks_[i].set_xy(clamp_screen_x(wp1.x), clamp_screen_y(wp1.y));
            ticks_[i].set_x2y2(clamp_screen_x(wp2.x), clamp_screen_y(wp2.y));
        }
    }

private:
    Mode mode_ = Mode::LINEAR_HORIZONTAL;
    size_t count_ = 0;
    double spacing_ = 20.0;
    double inner_radius_ = 360.0;
    double minor_len_ = 8.0;
    double major_len_ = 16.0;
    double start_deg_ = 0.0;
    double step_deg_ = 10.0;
    size_t major_every_ = 2;
    Color color_ = Color::WHITE;
    double stroke_width_ = 2.0;
    std::array<Line, MaxTicks> ticks_{};
};

// Configurable crosshair supporting CIRCLE (1 slot), PLUS (5 slots), or CIRCLE_PLUS (5 slots).
class CrosshairItem : public Node {
public:
    enum class Style : uint8_t { CIRCLE = 0, PLUS = 1, CIRCLE_PLUS = 2 };

    CrosshairItem() = default;
    CrosshairItem(
        Style style, Color color = Color::WHITE, double radius = 8.0, double stroke_width = 2.0,
        double arm_gap = 8.0, double arm_length = 16.0)
        : style_(style)
        , color_(color)
        , radius_(radius)
        , stroke_width_(stroke_width)
        , arm_gap_(arm_gap)
        , arm_length_(arm_length) {}

    void set_style(Style style) noexcept {
        if (style_ == style)
            return;
        style_ = style;
        mark_content_dirty();
    }

    void set_color(Color color) noexcept {
        if (color_ == color)
            return;
        color_ = color;
        mark_content_dirty();
    }

    void set_radius(double radius) noexcept {
        if (radius_ == radius)
            return;
        radius_ = radius;
        mark_content_dirty();
    }

    void set_stroke_width(double width) noexcept {
        if (stroke_width_ == width)
            return;
        stroke_width_ = width;
        mark_content_dirty();
    }

    void set_arms(double gap, double length) noexcept {
        if (arm_gap_ == gap && arm_length_ == length)
            return;
        arm_gap_ = gap;
        arm_length_ = length;
        mark_content_dirty();
    }

    size_t shape_slot_count() const noexcept override { return style_ == Style::CIRCLE ? 1 : 5; }

protected:
    void on_sync(const SyncState& state, BandwidthBudget&) override {
        const uint16_t width =
            clamp_stroke_width(stroke_width_ * state.world_matrix.uniform_scale());
        const Vec2 center = state.world_matrix.apply({0.0, 0.0});

        SyncState circle_state = state;
        apply_shape_sync_state(center_circle_, circle_state);
        if (circle_state.visible) {
            const double r = (style_ == Style::PLUS) ? 1.0 : radius_;
            center_circle_.set_color(color_);
            center_circle_.set_width(width);
            center_circle_.set_xy(clamp_screen_x(center.x), clamp_screen_y(center.y));
            center_circle_.set_rx(clamp_radius(r * state.world_matrix.scale_x()));
            center_circle_.set_ry(clamp_radius(r * state.world_matrix.scale_y()));
        }

        const bool show_arms = state.visible && (style_ != Style::CIRCLE);
        const double inner = arm_gap_;
        const double outer = arm_gap_ + arm_length_;
        const std::array<std::pair<Vec2, Vec2>, 4> local_arms = {{
            {{-outer, 0.0}, {-inner, 0.0}},
            {{inner, 0.0}, {outer, 0.0}},
            {{0.0, inner}, {0.0, outer}},
            {{0.0, -outer}, {0.0, -inner}},
        }};
        for (size_t i = 0; i < 4; ++i) {
            SyncState arm_state = state;
            arm_state.visible = show_arms;
            apply_shape_sync_state(arms_[i], arm_state);
            if (!show_arms)
                continue;
            const Vec2 a = state.world_matrix.apply(local_arms[i].first);
            const Vec2 b = state.world_matrix.apply(local_arms[i].second);
            arms_[i].set_color(color_);
            arms_[i].set_width(width);
            arms_[i].set_xy(clamp_screen_x(a.x), clamp_screen_y(a.y));
            arms_[i].set_x2y2(clamp_screen_x(b.x), clamp_screen_y(b.y));
        }
    }

private:
    Style style_ = Style::CIRCLE;
    Color color_ = Color::WHITE;
    double radius_ = 8.0;
    double stroke_width_ = 2.0;
    double arm_gap_ = 8.0;
    double arm_length_ = 16.0;

    Circle center_circle_{};
    std::array<Line, 4> arms_{};
};

// Symmetric horizontal or vertical line pair centered on local origin (2 Line slots).
class MirrorLinePair : public Node {
public:
    enum class Axis : uint8_t { HORIZONTAL = 0, VERTICAL = 1 };

    MirrorLinePair() = default;
    MirrorLinePair(
        Axis axis, double inner_offset, double outer_offset, Color color = Color::WHITE,
        double stroke_width = 2.0)
        : axis_(axis)
        , inner_offset_(inner_offset)
        , outer_offset_(outer_offset)
        , color_(color)
        , stroke_width_(stroke_width) {}

    void configure(
        Axis axis, double inner_offset, double outer_offset, Color color = Color::WHITE,
        double stroke_width = 2.0) noexcept {
        axis_ = axis;
        inner_offset_ = inner_offset;
        outer_offset_ = outer_offset;
        color_ = color;
        stroke_width_ = stroke_width;
        mark_content_dirty();
    }

    void set_span(double inner_offset, double outer_offset) noexcept {
        if (inner_offset_ == inner_offset && outer_offset_ == outer_offset)
            return;
        inner_offset_ = inner_offset;
        outer_offset_ = outer_offset;
        mark_content_dirty();
    }

    void set_color(Color color) noexcept {
        if (color_ == color)
            return;
        color_ = color;
        mark_content_dirty();
    }

    void set_stroke_width(double width) noexcept {
        if (stroke_width_ == width)
            return;
        stroke_width_ = width;
        mark_content_dirty();
    }

    size_t shape_slot_count() const noexcept override { return 2; }

protected:
    void on_sync(const SyncState& state, BandwidthBudget&) override {
        const uint16_t width =
            clamp_stroke_width(stroke_width_ * state.world_matrix.uniform_scale());
        const Vec2 a0 =
            axis_ == Axis::HORIZONTAL ? Vec2{-outer_offset_, 0.0} : Vec2{0.0, outer_offset_};
        const Vec2 a1 =
            axis_ == Axis::HORIZONTAL ? Vec2{-inner_offset_, 0.0} : Vec2{0.0, inner_offset_};
        const Vec2 b0 =
            axis_ == Axis::HORIZONTAL ? Vec2{inner_offset_, 0.0} : Vec2{0.0, -inner_offset_};
        const Vec2 b1 =
            axis_ == Axis::HORIZONTAL ? Vec2{outer_offset_, 0.0} : Vec2{0.0, -outer_offset_};
        const std::array<std::pair<Vec2, Vec2>, 2> segs = {{{a0, a1}, {b0, b1}}};
        for (size_t i = 0; i < 2; ++i) {
            apply_shape_sync_state(lines_[i], state);
            if (!state.visible)
                continue;
            const Vec2 wp1 = state.world_matrix.apply(segs[i].first);
            const Vec2 wp2 = state.world_matrix.apply(segs[i].second);
            lines_[i].set_color(color_);
            lines_[i].set_width(width);
            lines_[i].set_xy(clamp_screen_x(wp1.x), clamp_screen_y(wp1.y));
            lines_[i].set_x2y2(clamp_screen_x(wp2.x), clamp_screen_y(wp2.y));
        }
    }

private:
    Axis axis_ = Axis::HORIZONTAL;
    double inner_offset_ = 110.0;
    double outer_offset_ = 360.0;
    Color color_ = Color::WHITE;
    double stroke_width_ = 2.0;
    std::array<Line, 2> lines_{};
};

} // namespace rmcs_core::referee::app::ui::kit
