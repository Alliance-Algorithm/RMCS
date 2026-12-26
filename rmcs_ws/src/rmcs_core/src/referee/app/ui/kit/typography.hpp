#pragma once

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string_view>

#include "referee/app/ui/kit/node.hpp"
#include "referee/app/ui/kit/primitives.hpp"
#include "referee/app/ui/kit/vector_font_data.hpp"
#include "referee/app/ui/shape/shape.hpp"

namespace rmcs_core::referee::app::ui::kit {

// Protocol-native 0x0110 text node with deduplication, alignment, and refresh-interval throttling.
class NativeLabel : public Node {
public:
    NativeLabel() = default;
    NativeLabel(
        std::string_view text, double font_size = 18.0, Color color = Color::WHITE,
        double stroke_width = 2.0, TextAlign align = TextAlign::LEFT)
        : font_size_(font_size)
        , stroke_width_(stroke_width)
        , color_(color)
        , align_(align) {
        set_text(text);
    }

    void set_text(std::string_view text) noexcept {
        const size_t len = std::min(text.size(), Text::max_text_length);
        if (len == length_ && std::memcmp(pending_.data(), text.data(), len) == 0)
            return;
        if (len > 0)
            std::memcpy(pending_.data(), text.data(), len);
        pending_[len] = '\0';
        length_ = static_cast<uint8_t>(len);
        update_estimated_size();
        mark_content_dirty();
    }

    std::string_view text() const noexcept { return {pending_.data(), length_}; }

    void set_font_size(double font_size) noexcept {
        if (font_size_ == font_size)
            return;
        font_size_ = font_size;
        update_estimated_size();
        mark_content_dirty();
    }

    void set_stroke_width(double width) noexcept {
        if (stroke_width_ == width)
            return;
        stroke_width_ = width;
        mark_content_dirty();
    }

    void set_color(Color color) noexcept {
        if (color_ == color)
            return;
        color_ = color;
        mark_content_dirty();
    }

    void set_align(TextAlign align) noexcept {
        if (align_ == align)
            return;
        align_ = align;
        mark_content_dirty();
    }

    // Throttles dynamic text mutations to avoid starving 0x0104 graphic packets.
    void set_min_refresh_interval_s(double seconds) noexcept {
        min_refresh_interval_s_ = std::max(0.0, seconds);
    }

    size_t shape_slot_count() const noexcept override { return 1; }

protected:
    void on_sync(const SyncState& state, BandwidthBudget& budget) override {
        const auto now = budget.now();
        if (has_synced_ && min_refresh_interval_s_ > 0.0 && state.visible) {
            const double elapsed = std::chrono::duration<double>{now - last_sync_time_}.count();
            if (elapsed < min_refresh_interval_s_ && text_.visible()) {
                // Keep dirty so it flushes once throttle window expires.
                mark_content_dirty();
                return;
            }
        }
        has_synced_ = true;
        last_sync_time_ = now;

        apply_shape_sync_state(text_, state);
        if (!state.visible)
            return;

        const double scaled_font =
            std::clamp(font_size_ * state.world_matrix.uniform_scale(), 4.0, 511.0);
        const double est_width = estimate_width(scaled_font, length_);
        const Vec2 origin = state.world_matrix.apply({0.0, 0.0});
        double x = origin.x;
        if (align_ == TextAlign::CENTER)
            x -= est_width * 0.5;
        else if (align_ == TextAlign::RIGHT)
            x -= est_width;

        text_.set_color(color_);
        text_.set_font_size(static_cast<uint16_t>(std::lround(scaled_font)));
        text_.set_width(clamp_stroke_width(stroke_width_ * state.world_matrix.uniform_scale()));
        text_.set_xy(clamp_screen_x(x), clamp_screen_y(origin.y));
        text_.set_value(std::string_view{pending_.data(), length_});
    }

private:
    static double estimate_width(double font_size, size_t chars) noexcept {
        return font_size * static_cast<double>(chars) * 0.65;
    }

    void update_estimated_size() noexcept {
        set_size(estimate_width(font_size_, length_), font_size_);
    }

    double font_size_ = 18.0;
    double stroke_width_ = 2.0;
    Color color_ = Color::WHITE;
    TextAlign align_ = TextAlign::LEFT;
    double min_refresh_interval_s_ = 0.08;

    std::array<char, Text::max_text_length + 1> pending_{};
    uint8_t length_ = 0;
    bool has_synced_ = false;
    Clock::time_point last_sync_time_{};

    Text text_{};
};

// Protocol-native integer (1 graphic slot, packable into 0x0104 7-shape packets).
class NativeInt : public Node {
public:
    NativeInt() = default;
    NativeInt(
        int32_t value, double font_size = 20.0, Color color = Color::WHITE,
        double stroke_width = 2.0, TextAlign align = TextAlign::LEFT)
        : value_(value)
        , font_size_(font_size)
        , stroke_width_(stroke_width)
        , color_(color)
        , align_(align) {}

    int32_t value() const noexcept { return value_; }
    void set_value(int32_t value) noexcept {
        if (value_ == value)
            return;
        value_ = value;
        mark_content_dirty();
    }

    void set_font_size(double font_size) noexcept {
        if (font_size_ == font_size)
            return;
        font_size_ = font_size;
        mark_content_dirty();
    }

    void set_stroke_width(double width) noexcept {
        if (stroke_width_ == width)
            return;
        stroke_width_ = width;
        mark_content_dirty();
    }

    void set_color(Color color) noexcept {
        if (color_ == color)
            return;
        color_ = color;
        mark_content_dirty();
    }

    void set_align(TextAlign align) noexcept {
        if (align_ == align)
            return;
        align_ = align;
        mark_content_dirty();
    }

    size_t shape_slot_count() const noexcept override { return 1; }

protected:
    void on_sync(const SyncState& state, BandwidthBudget&) override {
        apply_shape_sync_state(integer_, state);
        if (!state.visible)
            return;

        const double scaled_font =
            std::clamp(font_size_ * state.world_matrix.uniform_scale(), 4.0, 511.0);
        const auto font_u16 = static_cast<uint16_t>(std::lround(scaled_font));
        const Vec2 origin = state.world_matrix.apply({0.0, 0.0});

        integer_.set_color(color_);
        integer_.set_font_size(font_u16);
        integer_.set_width(clamp_stroke_width(stroke_width_ * state.world_matrix.uniform_scale()));
        integer_.set_value(value_);
        integer_.set_y(clamp_screen_y(origin.y));

        if (align_ == TextAlign::CENTER) {
            integer_.set_center_x(clamp_screen_x(origin.x));
        } else if (align_ == TextAlign::RIGHT) {
            const int digits = count_digits(value_);
            integer_.set_x(clamp_screen_x(origin.x - static_cast<double>(font_u16 * digits)));
        } else {
            integer_.set_x(clamp_screen_x(origin.x));
        }
    }

private:
    static int count_digits(int32_t v) noexcept {
        int digits = v <= 0 ? 1 : 0;
        while (v != 0) {
            v /= 10;
            ++digits;
        }
        return digits;
    }

    int32_t value_ = 0;
    double font_size_ = 20.0;
    double stroke_width_ = 2.0;
    Color color_ = Color::WHITE;
    TextAlign align_ = TextAlign::LEFT;
    Integer integer_{};
};

// Protocol-native float (1 graphic slot, with decimal quantization to suppress sensor jitter).
class NativeFloat : public Node {
public:
    NativeFloat() = default;
    NativeFloat(
        double value, double font_size = 20.0, Color color = Color::WHITE,
        double stroke_width = 2.0, TextAlign align = TextAlign::LEFT, uint8_t decimals = 2)
        : font_size_(font_size)
        , stroke_width_(stroke_width)
        , color_(color)
        , align_(align)
        , decimals_(std::min<uint8_t>(decimals, 3)) {
        set_value(value);
    }

    void set_value(double value) noexcept {
        if (!std::isfinite(value))
            return;
        const double scale = decimal_scale(decimals_);
        const double quantized = std::round(value * scale) / scale;
        const int32_t milli = static_cast<int32_t>(std::lround(quantized * 1000.0));
        if (milli_value_ == milli)
            return;
        milli_value_ = milli;
        mark_content_dirty();
    }

    void set_decimals(uint8_t decimals) noexcept {
        decimals = std::min<uint8_t>(decimals, 3);
        if (decimals_ == decimals)
            return;
        decimals_ = decimals;
        mark_content_dirty();
    }

    void set_font_size(double font_size) noexcept {
        if (font_size_ == font_size)
            return;
        font_size_ = font_size;
        mark_content_dirty();
    }

    void set_stroke_width(double width) noexcept {
        if (stroke_width_ == width)
            return;
        stroke_width_ = width;
        mark_content_dirty();
    }

    void set_color(Color color) noexcept {
        if (color_ == color)
            return;
        color_ = color;
        mark_content_dirty();
    }

    void set_align(TextAlign align) noexcept {
        if (align_ == align)
            return;
        align_ = align;
        mark_content_dirty();
    }

    size_t shape_slot_count() const noexcept override { return 1; }

protected:
    void on_sync(const SyncState& state, BandwidthBudget&) override {
        apply_shape_sync_state(float_shape_, state);
        if (!state.visible)
            return;

        const double scaled_font =
            std::clamp(font_size_ * state.world_matrix.uniform_scale(), 4.0, 511.0);
        const auto font_u16 = static_cast<uint16_t>(std::lround(scaled_font));
        const Vec2 origin = state.world_matrix.apply({0.0, 0.0});

        float_shape_.set_color(color_);
        float_shape_.set_font_size(font_u16);
        float_shape_.set_width(
            clamp_stroke_width(stroke_width_ * state.world_matrix.uniform_scale()));
        float_shape_.set_value(milli_value_);
        float_shape_.set_y(clamp_screen_y(origin.y));

        if (align_ == TextAlign::CENTER) {
            float_shape_.set_center_x(clamp_screen_x(origin.x));
        } else {
            float_shape_.set_x(clamp_screen_x(origin.x));
        }
    }

private:
    static constexpr double decimal_scale(uint8_t decimals) noexcept {
        switch (decimals) {
        case 0: return 1.0;
        case 1: return 10.0;
        case 2: return 100.0;
        default: return 1000.0;
        }
    }

    int32_t milli_value_ = 0;
    double font_size_ = 20.0;
    double stroke_width_ = 2.0;
    Color color_ = Color::WHITE;
    TextAlign align_ = TextAlign::LEFT;
    uint8_t decimals_ = 2;
    Float float_shape_{};
};

// Scalable, rotatable vector stroke text (0-9, A-Z, symbols) packable into 0x0104 7-shape packets.
// Uses the same stroke table as tools/ui_studio/shared/vector_font_spec.json.
template <size_t MaxChars, size_t MaxStrokes = MaxChars * 8>
class VectorText : public Node {
public:
    VectorText() = default;
    VectorText(
        std::string_view text, double font_height = 24.0, Color color = Color::WHITE,
        double stroke_width = 2.0, TextAlign align = TextAlign::LEFT)
        : font_height_(font_height)
        , stroke_width_(stroke_width)
        , color_(color)
        , align_(align) {
        set_text(text);
    }

    void set_text(std::string_view text) noexcept {
        const size_t len = std::min(text.size(), MaxChars);
        if (len == length_ && std::memcmp(chars_.data(), text.data(), len) == 0)
            return;
        if (len > 0)
            std::memcpy(chars_.data(), text.data(), len);
        length_ = len;
        update_metrics();
        mark_content_dirty();
    }

    std::string_view text() const noexcept { return {chars_.data(), length_}; }

    void set_font_height(double height) noexcept {
        if (font_height_ == height)
            return;
        font_height_ = height;
        update_metrics();
        mark_content_dirty();
    }

    void set_stroke_width(double width) noexcept {
        if (stroke_width_ == width)
            return;
        stroke_width_ = width;
        mark_content_dirty();
    }

    void set_letter_spacing(double ratio) noexcept {
        if (letter_spacing_ == ratio)
            return;
        letter_spacing_ = ratio;
        update_metrics();
        mark_content_dirty();
    }

    void set_skew(double shear_x) noexcept {
        if (skew_ == shear_x)
            return;
        skew_ = shear_x;
        mark_content_dirty();
    }

    void set_color(Color color) noexcept {
        if (color_ == color)
            return;
        color_ = color;
        mark_content_dirty();
    }

    void set_align(TextAlign align) noexcept {
        if (align_ == align)
            return;
        align_ = align;
        mark_content_dirty();
    }

    void set_vertical_center(bool centered) noexcept {
        if (vertical_center_ == centered)
            return;
        vertical_center_ = centered;
        mark_content_dirty();
    }

    size_t active_stroke_count() const noexcept { return active_strokes_; }
    size_t shape_slot_count() const noexcept override { return active_strokes_; }

protected:
    void on_sync(const SyncState& state, BandwidthBudget&) override {
        const double char_w = font_height_ * detail::kVectorFontAspectRatio;
        const double step_x = char_w + font_height_ * letter_spacing_;
        const double total_w =
            length_ == 0 ? 0.0 : (static_cast<double>(length_ - 1) * step_x + char_w);

        double start_x = 0.0;
        if (align_ == TextAlign::CENTER)
            start_x = -total_w * 0.5;
        else if (align_ == TextAlign::RIGHT)
            start_x = -total_w;
        const double start_y = vertical_center_ ? (-font_height_ * 0.5) : 0.0;

        const uint16_t width =
            clamp_stroke_width(stroke_width_ * state.world_matrix.uniform_scale());

        size_t stroke_idx = 0;
        for (size_t ci = 0; ci < length_ && stroke_idx < MaxStrokes; ++ci) {
            const auto glyph = detail::lookup_vector_glyph(chars_[ci]);
            const double gx = start_x + static_cast<double>(ci) * step_x;
            for (const auto& s : glyph) {
                if (stroke_idx >= MaxStrokes)
                    break;
                const Vec2 lp1{
                    gx + static_cast<double>(s.x1) * char_w
                        + static_cast<double>(s.y1) * skew_ * font_height_,
                    start_y + static_cast<double>(s.y1) * font_height_,
                };
                const Vec2 lp2{
                    gx + static_cast<double>(s.x2) * char_w
                        + static_cast<double>(s.y2) * skew_ * font_height_,
                    start_y + static_cast<double>(s.y2) * font_height_,
                };
                const Vec2 wp1 = state.world_matrix.apply(lp1);
                const Vec2 wp2 = state.world_matrix.apply(lp2);

                SyncState seg_state = state;
                apply_shape_sync_state(strokes_[stroke_idx], seg_state);
                if (seg_state.visible) {
                    strokes_[stroke_idx].set_color(color_);
                    strokes_[stroke_idx].set_width(width);
                    strokes_[stroke_idx].set_xy(clamp_screen_x(wp1.x), clamp_screen_y(wp1.y));
                    strokes_[stroke_idx].set_x2y2(clamp_screen_x(wp2.x), clamp_screen_y(wp2.y));
                }
                ++stroke_idx;
            }
        }
        active_strokes_ = stroke_idx;

        for (size_t i = stroke_idx; i < MaxStrokes; ++i) {
            SyncState hidden = state;
            hidden.visible = false;
            apply_shape_sync_state(strokes_[i], hidden);
        }
    }

private:
    void update_metrics() noexcept {
        const double char_w = font_height_ * detail::kVectorFontAspectRatio;
        const double step_x = char_w + font_height_ * letter_spacing_;
        const double total_w =
            length_ == 0 ? 0.0 : (static_cast<double>(length_ - 1) * step_x + char_w);
        set_size(total_w, font_height_);

        size_t needed = 0;
        for (size_t i = 0; i < length_; ++i)
            needed += detail::lookup_vector_glyph(chars_[i]).size();
        active_strokes_ = std::min(needed, MaxStrokes);
    }

    std::array<char, MaxChars> chars_{};
    size_t length_ = 0;
    size_t active_strokes_ = 0;

    double font_height_ = 24.0;
    double stroke_width_ = 2.0;
    double letter_spacing_ = detail::kVectorFontDefaultSpacing;
    double skew_ = 0.0;
    Color color_ = Color::WHITE;
    TextAlign align_ = TextAlign::LEFT;
    bool vertical_center_ = false;

    std::array<Line, MaxStrokes> strokes_{};
};

// Zero-allocation scalable vector number built on VectorText.
template <size_t MaxDigits = 6, size_t MaxStrokes = MaxDigits * 9>
class VectorNumber : public VectorText<MaxDigits + 2, MaxStrokes> {
public:
    using Base = VectorText<MaxDigits + 2, MaxStrokes>;
    using Base::Base;

    void set_int(int32_t value) noexcept {
        if (has_int_ && last_int_ == value)
            return;
        has_int_ = true;
        last_int_ = value;

        std::array<char, MaxDigits + 2> buf{};
        const auto [ptr, ec] = std::to_chars(buf.data(), buf.data() + buf.size(), value);
        if (ec == std::errc{})
            Base::set_text(std::string_view{buf.data(), static_cast<size_t>(ptr - buf.data())});
    }

    void set_fixed(double value, uint8_t decimals = 1) noexcept {
        if (!std::isfinite(value))
            return;
        decimals = std::min<uint8_t>(decimals, 2);
        const int scale = decimals == 0 ? 1 : (decimals == 1 ? 10 : 100);
        const int32_t scaled = static_cast<int32_t>(std::lround(value * scale));
        if (has_fixed_ && last_fixed_ == scaled && last_decimals_ == decimals)
            return;
        has_fixed_ = true;
        last_fixed_ = scaled;
        last_decimals_ = decimals;

        if (decimals == 0) {
            set_int(scaled);
            return;
        }

        std::array<char, MaxDigits + 4> buf{};
        size_t pos = 0;
        int32_t mag = scaled;
        if (mag < 0) {
            buf[pos++] = '-';
            mag = -mag;
        }
        const int32_t whole = mag / scale;
        const int32_t frac = mag % scale;

        const auto [p1, ec1] = std::to_chars(buf.data() + pos, buf.data() + buf.size(), whole);
        if (ec1 != std::errc{})
            return;
        pos = static_cast<size_t>(p1 - buf.data());
        if (pos + 1 + decimals > buf.size())
            return;
        buf[pos++] = '.';
        if (decimals == 2) {
            buf[pos++] = static_cast<char>('0' + (frac / 10));
            buf[pos++] = static_cast<char>('0' + (frac % 10));
        } else {
            buf[pos++] = static_cast<char>('0' + frac);
        }
        Base::set_text(std::string_view{buf.data(), pos});
    }

private:
    bool has_int_ = false;
    int32_t last_int_ = 0;
    bool has_fixed_ = false;
    int32_t last_fixed_ = 0;
    uint8_t last_decimals_ = 1;
};

} // namespace rmcs_core::referee::app::ui::kit
