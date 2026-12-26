#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>

#include "referee/app/ui/kit/types.hpp"

namespace rmcs_core::referee::app::ui::kit {

struct SyncState {
    Mat2D world_matrix = Mat2D::identity();
    bool visible = true;
    uint8_t layer = 0;
    PriorityTier priority = PriorityTier::NORMAL;
    bool animating = false;
    bool parent_transform_changed = true;
    bool parent_style_changed = true;
};

// Qt QGraphicsItem / QML-style scene-graph base node. Zero heap allocation in update/sync.
class Node {
public:
    Node() = default;
    virtual ~Node() = default;

    Node(const Node&) = delete;
    Node& operator=(const Node&) = delete;
    Node(Node&&) = delete;
    Node& operator=(Node&&) = delete;

    void add_child(Node& child) noexcept {
        if (child.parent_ == this)
            return;
        if (child.parent_ != nullptr)
            child.parent_->remove_child(child);

        child.parent_ = this;
        child.next_sibling_ = nullptr;
        if (last_child_ == nullptr) {
            first_child_ = &child;
            last_child_ = &child;
        } else {
            last_child_->next_sibling_ = &child;
            last_child_ = &child;
        }
        mark_layout_dirty();
        child.mark_transform_dirty();
        child.mark_style_dirty();
    }

    void remove_child(Node& child) noexcept {
        if (child.parent_ != this)
            return;
        Node* prev = nullptr;
        for (Node* cur = first_child_; cur != nullptr; prev = cur, cur = cur->next_sibling_) {
            if (cur == &child) {
                if (prev == nullptr)
                    first_child_ = cur->next_sibling_;
                else
                    prev->next_sibling_ = cur->next_sibling_;
                if (last_child_ == cur)
                    last_child_ = prev;
                cur->parent_ = nullptr;
                cur->next_sibling_ = nullptr;
                mark_layout_dirty();
                return;
            }
        }
    }

    Node* parent() const noexcept { return parent_; }
    Node* first_child() const noexcept { return first_child_; }
    Node* next_sibling() const noexcept { return next_sibling_; }

    const Transform2D& transform() const noexcept { return transform_; }

    Vec2 pos() const noexcept { return transform_.position; }
    void set_pos(Vec2 pos) noexcept {
        if (transform_.position == pos)
            return;
        transform_.position = pos;
        mark_transform_dirty();
    }
    void set_pos(double x, double y) noexcept { set_pos({x, y}); }
    void move_by(Vec2 delta) noexcept { set_pos(transform_.position + delta); }
    void move_by(double dx, double dy) noexcept { move_by({dx, dy}); }

    Vec2 scale() const noexcept { return transform_.scale; }
    void set_scale(double uniform) noexcept { set_scale({uniform, uniform}); }
    void set_scale(Vec2 s) noexcept {
        if (transform_.scale == s)
            return;
        transform_.scale = s;
        mark_transform_dirty();
    }
    void scale_by(double factor) noexcept { set_scale(transform_.scale * factor); }

    double rotation_rad() const noexcept { return transform_.rotation_rad; }
    void set_rotation_rad(double rad) noexcept {
        if (transform_.rotation_rad == rad)
            return;
        transform_.rotation_rad = rad;
        mark_transform_dirty();
    }
    void set_rotation_deg(double deg) noexcept {
        set_rotation_rad(deg * (std::numbers::pi_v<double> / 180.0));
    }
    void rotate_by_deg(double delta_deg) noexcept {
        set_rotation_rad(
            transform_.rotation_rad + delta_deg * (std::numbers::pi_v<double> / 180.0));
    }

    Vec2 pivot() const noexcept { return transform_.pivot; }
    void set_pivot(Vec2 pivot) noexcept {
        if (transform_.pivot == pivot)
            return;
        transform_.pivot = pivot;
        mark_transform_dirty();
    }

    Size2 size() const noexcept { return size_; }
    void set_size(Size2 size) noexcept {
        if (size_ == size)
            return;
        size_ = size;
        mark_layout_dirty();
        if (parent_ != nullptr)
            parent_->mark_layout_dirty();
    }
    void set_size(double width, double height) noexcept { set_size({width, height}); }

    Anchor anchor() const noexcept { return anchor_; }
    void set_anchor(Anchor anchor) noexcept {
        if (anchor_ == anchor)
            return;
        anchor_ = anchor;
        if (parent_ != nullptr)
            parent_->mark_layout_dirty();
    }

    Vec2 anchor_offset() const noexcept { return anchor_offset_; }
    void set_anchor_offset(Vec2 offset) noexcept {
        if (anchor_offset_ == offset)
            return;
        anchor_offset_ = offset;
        if (parent_ != nullptr)
            parent_->mark_layout_dirty();
    }

    bool visible() const noexcept { return visible_; }
    void set_visible(bool visible) noexcept {
        if (visible_ == visible)
            return;
        visible_ = visible;
        mark_style_dirty();
    }

    uint8_t layer() const noexcept { return layer_; }
    void set_layer(uint8_t layer) noexcept {
        layer = std::min<uint8_t>(layer, 9);
        if (layer_ == layer)
            return;
        layer_ = layer;
        has_own_layer_ = true;
        mark_style_dirty();
    }
    void inherit_layer() noexcept {
        if (!has_own_layer_)
            return;
        has_own_layer_ = false;
        mark_style_dirty();
    }

    PriorityTier priority() const noexcept { return priority_; }
    void set_priority(PriorityTier priority) noexcept {
        if (priority_ == priority)
            return;
        priority_ = priority;
        has_own_priority_ = true;
        mark_style_dirty();
    }

    bool animating() const noexcept { return animating_; }
    void set_animating(bool animating) noexcept {
        if (animating_ == animating)
            return;
        animating_ = animating;
        mark_style_dirty();
    }

    const Mat2D& world_matrix() const noexcept { return cached_world_matrix_; }
    Vec2 world_pos() const noexcept { return cached_world_matrix_.apply({0.0, 0.0}); }

    virtual size_t shape_slot_count() const noexcept { return 0; }

    size_t total_shape_slots() const noexcept {
        if (!visible_)
            return 0;
        size_t total = shape_slot_count();
        for (const Node* child = first_child_; child != nullptr; child = child->next_sibling_)
            total += child->total_shape_slots();
        return total;
    }

    // Root entry point called once per component update().
    void sync(Clock::time_point now, BandwidthBudget& budget) {
        budget.begin_frame(now);
        const SyncState root_state{
            .world_matrix = Mat2D::identity(),
            .visible = true,
            .layer = 0,
            .priority = PriorityTier::NORMAL,
            .animating = false,
            .parent_transform_changed = false,
            .parent_style_changed = false,
        };
        sync_recursive(root_state, budget);
    }

    void mark_transform_dirty() noexcept { transform_dirty_ = true; }
    void mark_style_dirty() noexcept { style_dirty_ = true; }
    void mark_layout_dirty() noexcept { layout_dirty_ = true; }

protected:
    virtual void on_layout() {}
    virtual void on_sync(const SyncState& state, BandwidthBudget& budget) {
        (void)state;
        (void)budget;
    }

private:
    void sync_recursive(const SyncState& parent_state, BandwidthBudget& budget) {
        if (layout_dirty_) {
            on_layout();
            layout_dirty_ = false;
        }

        const bool transform_changed = parent_state.parent_transform_changed || transform_dirty_;
        const bool style_changed = parent_state.parent_style_changed || style_dirty_;

        if (transform_changed) {
            cached_world_matrix_ = parent_state.world_matrix * Mat2D::from_transform(transform_);
        }

        const SyncState current_state{
            .world_matrix = cached_world_matrix_,
            .visible = parent_state.visible && visible_,
            .layer = has_own_layer_ ? layer_ : parent_state.layer,
            .priority = has_own_priority_ ? priority_ : parent_state.priority,
            .animating = parent_state.animating || animating_,
            .parent_transform_changed = transform_changed,
            .parent_style_changed = style_changed,
        };

        if (current_state.animating && current_state.visible)
            budget.note_animated_shapes(shape_slot_count());

        if (transform_changed || style_changed || content_dirty_) {
            on_sync(current_state, budget);
            transform_dirty_ = false;
            style_dirty_ = false;
            content_dirty_ = false;
        }

        for (Node* child = first_child_; child != nullptr; child = child->next_sibling_)
            child->sync_recursive(current_state, budget);
    }

protected:
    void mark_content_dirty() noexcept { content_dirty_ = true; }

private:
    Node* parent_ = nullptr;
    Node* first_child_ = nullptr;
    Node* last_child_ = nullptr;
    Node* next_sibling_ = nullptr;

    Transform2D transform_{};
    Mat2D cached_world_matrix_ = Mat2D::identity();
    Size2 size_{0.0, 0.0};
    Anchor anchor_ = Anchor::CENTER;
    Vec2 anchor_offset_{0.0, 0.0};

    uint8_t layer_ = 0;
    PriorityTier priority_ = PriorityTier::NORMAL;
    bool visible_ = true;
    bool animating_ = false;
    bool has_own_layer_ = false;
    bool has_own_priority_ = false;

    bool transform_dirty_ = true;
    bool style_dirty_ = true;
    bool layout_dirty_ = true;
    bool content_dirty_ = true;
};

} // namespace rmcs_core::referee::app::ui::kit
