#pragma once

#include <cmath>
#include <cstdint>
#include <numbers>

#include "referee/app/ui/kit/node.hpp"

namespace rmcs_core::referee::app::ui::kit {

class GroupNode : public Node {};

// Positions direct children according to each child's Anchor + anchor_offset within this node's
// size.
class AnchorLayoutNode : public Node {
public:
    AnchorLayoutNode() = default;
    explicit AnchorLayoutNode(Size2 size) { set_size(size); }

protected:
    void on_layout() override {
        const Rect bounds{0.0, 0.0, size().width, size().height};
        for (Node* child = first_child(); child != nullptr; child = child->next_sibling()) {
            const Vec2 anchor_pt = bounds.anchor_point(child->anchor());
            child->set_pos(anchor_pt + child->anchor_offset());
        }
    }
};

// Qt QHBoxLayout / QVBoxLayout equivalent for panel rows and columns.
class LinearLayoutNode : public Node {
public:
    enum class Orientation : uint8_t {
        HORIZONTAL = 0,
        VERTICAL = 1,
    };

    enum class CrossAlign : uint8_t {
        START = 0,
        CENTER = 1,
        END = 2,
    };

    LinearLayoutNode() = default;
    LinearLayoutNode(
        Orientation orientation, double spacing = 8.0, CrossAlign cross_align = CrossAlign::CENTER)
        : orientation_(orientation)
        , spacing_(spacing)
        , cross_align_(cross_align) {}

    void set_orientation(Orientation orientation) noexcept {
        if (orientation_ == orientation)
            return;
        orientation_ = orientation;
        mark_layout_dirty();
    }

    void set_spacing(double spacing) noexcept {
        if (spacing_ == spacing)
            return;
        spacing_ = spacing;
        mark_layout_dirty();
    }

    void set_cross_align(CrossAlign align) noexcept {
        if (cross_align_ == align)
            return;
        cross_align_ = align;
        mark_layout_dirty();
    }

    void set_padding(Vec2 padding) noexcept {
        if (padding_ == padding)
            return;
        padding_ = padding;
        mark_layout_dirty();
    }

protected:
    void on_layout() override {
        double max_cross = 0.0;
        for (Node* child = first_child(); child != nullptr; child = child->next_sibling()) {
            const double cross = orientation_ == Orientation::HORIZONTAL ? child->size().height
                                                                         : child->size().width;
            if (cross > max_cross)
                max_cross = cross;
        }

        double cursor = orientation_ == Orientation::HORIZONTAL ? padding_.x : -padding_.y;
        for (Node* child = first_child(); child != nullptr; child = child->next_sibling()) {
            const Size2 cs = child->size();
            if (orientation_ == Orientation::HORIZONTAL) {
                double y = padding_.y;
                if (cross_align_ == CrossAlign::CENTER)
                    y += (max_cross - cs.height) * 0.5;
                else if (cross_align_ == CrossAlign::END)
                    y += (max_cross - cs.height);
                child->set_pos(cursor + child->anchor_offset().x, y + child->anchor_offset().y);
                cursor += cs.width + spacing_;
            } else {
                // Vertical stacks top-to-bottom in +Y-up screen coordinates.
                double x = padding_.x;
                if (cross_align_ == CrossAlign::CENTER)
                    x += (max_cross - cs.width) * 0.5;
                else if (cross_align_ == CrossAlign::END)
                    x += (max_cross - cs.width);
                child->set_pos(
                    x + child->anchor_offset().x, cursor - cs.height + child->anchor_offset().y);
                cursor -= (cs.height + spacing_);
            }
        }
    }

private:
    Orientation orientation_ = Orientation::HORIZONTAL;
    double spacing_ = 8.0;
    CrossAlign cross_align_ = CrossAlign::CENTER;
    Vec2 padding_{0.0, 0.0};
};

// Polar / circular layout around local origin (ideal for center HUD rings and chassis overlays).
// Angle convention: 0 deg = 12 o'clock, increasing clockwise (matching RM referee protocol).
class RadialLayoutNode : public Node {
public:
    RadialLayoutNode() = default;
    RadialLayoutNode(double radius, double start_angle_deg = 0.0, double step_angle_deg = 90.0)
        : radius_(radius)
        , start_angle_deg_(start_angle_deg)
        , step_angle_deg_(step_angle_deg) {}

    void set_radius(double radius) noexcept {
        if (radius_ == radius)
            return;
        radius_ = radius;
        mark_layout_dirty();
    }

    void set_start_angle_deg(double deg) noexcept {
        if (start_angle_deg_ == deg)
            return;
        start_angle_deg_ = deg;
        mark_layout_dirty();
    }

    void set_step_angle_deg(double deg) noexcept {
        if (step_angle_deg_ == deg)
            return;
        step_angle_deg_ = deg;
        mark_layout_dirty();
    }

    void set_orient_tangent(bool enable) noexcept {
        if (orient_tangent_ == enable)
            return;
        orient_tangent_ = enable;
        mark_layout_dirty();
    }

protected:
    void on_layout() override {
        size_t index = 0;
        for (Node* child = first_child(); child != nullptr;
             child = child->next_sibling(), ++index) {
            const double cw_deg = start_angle_deg_ + static_cast<double>(index) * step_angle_deg_;
            const double cw_rad = cw_deg * (std::numbers::pi_v<double> / 180.0);
            // 0 deg = 12 o'clock (+Y), 90 deg = 3 o'clock (+X).
            const Vec2 polar{radius_ * std::sin(cw_rad), radius_ * std::cos(cw_rad)};
            child->set_pos(polar + child->anchor_offset());
            if (orient_tangent_)
                child->set_rotation_rad(-cw_rad);
        }
    }

private:
    double radius_ = 100.0;
    double start_angle_deg_ = 0.0;
    double step_angle_deg_ = 90.0;
    bool orient_tangent_ = false;
};

} // namespace rmcs_core::referee::app::ui::kit
