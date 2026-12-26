#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <map>
#include <numbers>
#include <sstream>
#include <string>
#include <string_view>

#include "referee/app/ui/kit/ui_kit.hpp"
#include "referee/app/ui/shape/cfs_scheduler.hpp"
#include "referee/app/ui/shape/remote_shape.hpp"
#include "referee/app/ui/shape/shape.hpp"

using namespace rmcs_core::referee::app::ui;

namespace {

struct WireShape {
    uint8_t id = 0;
    uint8_t op = 0;
    uint8_t shape_type = 0;
    uint8_t layer = 0;
    uint8_t color = 0;
    uint16_t details_a = 0;
    uint16_t details_b = 0;
    uint16_t width = 0;
    uint16_t x = 0;
    uint16_t y = 0;
    uint16_t details_c = 0;
    uint16_t details_d = 0;
    uint16_t details_e = 0;
    int32_t raw_int32 = 0;
    std::string text{};
};

struct RawDesc {
    uint8_t name[3];
    struct __attribute__((packed)) Part1 {
        uint8_t op     : 3;
        uint8_t type   : 3;
        uint8_t layer  : 4;
        uint8_t color  : 4;
        uint16_t det_a : 9;
        uint16_t det_b : 9;
    } part1;
    struct __attribute__((packed)) Part2 {
        uint16_t width : 10;
        uint16_t x     : 11;
        uint16_t y     : 11;
    } part2;
    struct __attribute__((packed)) Part3 {
        uint16_t det_c : 10;
        uint16_t det_d : 11;
        uint16_t det_e : 11;
    } part3;
};

static_assert(sizeof(RawDesc) == 15);

std::string json_escape(std::string_view s) {
    std::string out;
    out.reserve(s.size() + 4);
    for (unsigned char c : s) {
        if (c == '\\')
            out += "\\\\";
        else if (c == '"')
            out += "\\\"";
        else if (c == '\n')
            out += "\\n";
        else if (c < 0x20)
            continue;
        else
            out.push_back(static_cast<char>(c));
    }
    return out;
}

WireShape decode_wire_shape(const std::byte* buf, size_t len) {
    RawDesc raw{};
    std::memcpy(&raw, buf, sizeof(RawDesc));
    WireShape s{};
    s.id = raw.name[0];
    s.op = raw.part1.op;
    s.shape_type = raw.part1.type;
    s.layer = raw.part1.layer;
    s.color = raw.part1.color;
    s.details_a = raw.part1.det_a;
    s.details_b = raw.part1.det_b;
    s.width = raw.part2.width;
    s.x = raw.part2.x;
    s.y = raw.part2.y;
    s.details_c = raw.part3.det_c;
    s.details_d = raw.part3.det_d;
    s.details_e = raw.part3.det_e;
    s.raw_int32 = std::bit_cast<int32_t>(raw.part3);
    if (s.shape_type == 7 && len >= sizeof(RawDesc) + 30) {
        const size_t n = std::min<size_t>(s.details_b, 30);
        s.text.assign(reinterpret_cast<const char*>(buf + sizeof(RawDesc)), n);
    }
    return s;
}

struct InputParams {
    std::string scene = "deformable_infantry";
    int64_t t_ms = 0;
    bool ctrl = false;
    bool auto_aim = false;
    bool spin_fast = false;
    bool active_susp = false;
    bool use_vector = false;
    bool friction_on = true;
    double chassis_deg = 0.0;
    double leg_deg = 38.0;
    double cap_v = 21.5;
    double bat_v = 24.6;
    double friction_v = 560.0;
    int bullets = 220;
    int base_hp = 10000;
    double max_hz = 25.0;
};

double get_num(const std::map<std::string, std::string>& kv, const std::string& k, double def) {
    auto it = kv.find(k);
    if (it == kv.end())
        return def;
    try {
        return std::stod(it->second);
    } catch (...) {
        return def;
    }
}

bool get_bool(const std::map<std::string, std::string>& kv, const std::string& k, bool def) {
    auto it = kv.find(k);
    if (it == kv.end())
        return def;
    return it->second == "1" || it->second == "true";
}

std::string get_str(
    const std::map<std::string, std::string>& kv, const std::string& k, const std::string& def) {
    auto it = kv.find(k);
    return it == kv.end() ? def : it->second;
}

std::map<std::string, std::string> parse_kv_line(const std::string& line) {
    std::map<std::string, std::string> kv;
    std::istringstream iss(line);
    std::string token;
    while (iss >> token) {
        const auto pos = token.find('=');
        if (pos != std::string::npos)
            kv[token.substr(0, pos)] = token.substr(pos + 1);
    }
    return kv;
}

// Scene 1: exact mirror of rmcs_core::referee::app::ui::DeformableInfantry (pure C++ kit/).
struct DeformablePreviewScene {
    DeformablePreviewScene()
        : status_ring(24.0, 26.5, 600.0, 300)
        , ctrl_transition(0.5, kit::Easing::EASE_IN_OUT_CUBIC) {
        root.set_size(kit::kScreenWidth, kit::kScreenHeight);

        root.add_child(center_guidelines);
        center_guidelines.set_pos(kit::kScreenCenterX, kit::kScreenCenterY);
        center_guidelines.set_layer(0);
        center_guidelines.set_priority(kit::PriorityTier::DECORATIVE);
        horizontal_guidelines.configure(
            kit::MirrorLinePair::Axis::HORIZONTAL, 110.0, 360.0, kit::Color::WHITE, 2.0);
        center_guidelines.add_child(horizontal_guidelines);
        vertical_top.set_points({0.0, 260.0}, {0.0, 110.0});
        vertical_top.set_color(kit::Color::WHITE);
        vertical_top.set_stroke_width(2.0);
        center_guidelines.add_child(vertical_top);
        vertical_bottom.set_points({0.0, -110.0}, {0.0, -340.0});
        vertical_bottom.set_color(kit::Color::WHITE);
        vertical_bottom.set_stroke_width(2.0);
        center_guidelines.add_child(vertical_bottom);

        root.add_child(status_ring);
        status_ring.set_pos(kit::kScreenCenterX, kit::kScreenCenterY);
        status_ring.set_layer(1);
        status_ring.set_priority(kit::PriorityTier::DYNAMIC);

        root.add_child(chassis_overlay);
        chassis_overlay.set_pos(kit::kScreenCenterX, kit::kScreenCenterY);
        chassis_overlay.set_layer(2);
        chassis_overlay.set_priority(kit::PriorityTier::DYNAMIC);
        chassis_overlay.set_leg_angle_range(8.0, 58.0);

        root.add_child(crosshair_group);
        crosshair_group.set_pos(kCrosshairOrigin);
        crosshair_group.set_layer(2);
        crosshair_group.set_priority(kit::PriorityTier::CRITICAL);
        crosshair_circle.set_style(kit::CrosshairItem::Style::CIRCLE);
        crosshair_circle.set_radius(8.0);
        crosshair_circle.set_stroke_width(2.0);
        crosshair_circle.set_color(kit::Color::WHITE);
        crosshair_group.add_child(crosshair_circle);

        const double d = 430.0 / std::numbers::sqrt2;
        const kit::Vec2 speed_pos{
            std::round(kit::kScreenCenterX + d),
            std::round(kit::kScreenCenterY + d - 10.0),
        };
        root.add_child(speed_native);
        speed_native.set_pos(speed_pos);
        speed_native.set_layer(3);
        speed_native.set_font_size(20.0);
        speed_native.set_stroke_width(2.0);
        speed_native.set_align(kit::TextAlign::CENTER);

        root.add_child(speed_vector);
        speed_vector.set_pos(speed_pos);
        speed_vector.set_layer(3);
        speed_vector.set_font_height(20.0);
        speed_vector.set_stroke_width(2.0);
        speed_vector.set_align(kit::TextAlign::CENTER);
        ctrl_transition.reset(false);
    }

    void step(const InputParams& p, kit::Clock::time_point now, kit::BandwidthBudget& budget) {
        chassis_overlay.set_direction_style(
            p.spin_fast ? kit::Color::GREEN : kit::Color::WHITE, 0.0, 30.0);
        const double leg_rad = p.leg_deg * (std::numbers::pi_v<double> / 180.0);
        const double chassis_rad = p.chassis_deg * (std::numbers::pi_v<double> / 180.0);
        chassis_overlay.update_legs(
            chassis_rad, {leg_rad, leg_rad, leg_rad, leg_rad}, p.active_susp);

        const double reveal = ctrl_transition.update(now, p.ctrl, budget);
        crosshair_group.set_animating(ctrl_transition.is_active());
        crosshair_group.set_pos(kCrosshairOrigin + kit::Vec2{45.0, 20.0} * reveal);

        const auto speed_val = static_cast<int32_t>(std::lround(p.friction_v));
        const kit::Color speed_col = p.friction_on ? kit::Color::GREEN : kit::Color::PINK;
        speed_native.set_visible(!p.use_vector);
        speed_vector.set_visible(p.use_vector);
        speed_native.set_value(speed_val);
        speed_native.set_color(speed_col);
        speed_vector.set_int(speed_val);
        speed_vector.set_color(speed_col);

        status_ring.update_bullet_allowance(static_cast<uint16_t>(std::max(0, p.bullets)));
        status_ring.update_friction_wheel_speed(p.friction_on ? p.friction_v : 0.0, p.friction_on);
        status_ring.update_supercap_energy(p.cap_v, p.ctrl, 8.0);
        status_ring.update_battery_power(p.bat_v);
        status_ring.update_auto_aim_enable(p.auto_aim);

        root.sync(now, budget);
    }

    static constexpr kit::Vec2 kCrosshairOrigin{
        kit::kScreenCenterX - 2.0, kit::kScreenCenterY - 30.0};

    kit::GroupNode root{};
    kit::GroupNode center_guidelines{};
    kit::MirrorLinePair horizontal_guidelines{};
    kit::LineItem vertical_top{};
    kit::LineItem vertical_bottom{};
    kit::StatusRingView status_ring;
    kit::ChassisOverlayView chassis_overlay{};
    kit::GroupNode crosshair_group{};
    kit::CrosshairItem crosshair_circle{};
    kit::NativeInt speed_native{};
    kit::VectorNumber<4> speed_vector{};
    kit::StateTransition ctrl_transition;
};

void emit_json_frame(
    const std::string& scene_name, const std::map<uint8_t, WireShape>& shapes, size_t total_slots,
    size_t packets_this_tick, size_t text_packets_total, double lambda, double eff_bps,
    double eff_hz, size_t active_text_nodes) {
    std::cout << "{\"scene\":\"" << json_escape(scene_name) << "\""
              << ",\"slots_used\":" << total_slots << ",\"max_slots\":201"
              << ",\"wire_count\":" << shapes.size() << ",\"packets_delta\":" << packets_this_tick
              << ",\"text_packets_total\":" << text_packets_total
              << ",\"text_nodes\":" << active_text_nodes << ",\"lambda\":" << lambda
              << ",\"eff_bps\":" << eff_bps << ",\"eff_hz\":" << eff_hz << ",\"shapes\":[";
    bool first = true;
    for (const auto& [id, s] : shapes) {
        if (!first)
            std::cout << ",";
        first = false;
        std::cout << "{\"id\":" << int(id) << ",\"op\":" << int(s.op)
                  << ",\"type\":" << int(s.shape_type) << ",\"layer\":" << int(s.layer)
                  << ",\"color\":" << int(s.color) << ",\"a\":" << s.details_a
                  << ",\"b\":" << s.details_b << ",\"w\":" << s.width << ",\"x\":" << s.x
                  << ",\"y\":" << s.y << ",\"c\":" << s.details_c << ",\"d\":" << s.details_d
                  << ",\"e\":" << s.details_e << ",\"i32\":" << s.raw_int32 << ",\"text\":\""
                  << json_escape(s.text) << "\"}";
    }
    std::cout << "]}\n";
    std::cout.flush();
}

} // namespace

int main() {
    std::string active_scene;
    std::map<uint8_t, WireShape> remote_shapes;
    size_t text_packets_total = 0;
    kit::BandwidthBudget budget;

    auto drain_to_wire = [&]() {
        size_t packets = 0;
        std::byte buf[64]{};
        while (!CfsScheduler<Shape>::empty()) {
            auto it = CfsScheduler<Shape>::get_update_iterator();
            if (!it)
                break;
            const size_t n = it.update().write(buf);
            if (n >= sizeof(RawDesc)) {
                auto ws = decode_wire_shape(buf, n);
                if (ws.shape_type == 7)
                    ++text_packets_total;
                if (ws.op == 3)
                    remote_shapes.erase(ws.id);
                else if (ws.id != 0)
                    remote_shapes[ws.id] = ws;
                ++packets;
            }
        }
        return packets;
    };

    // Keep robot scenes alive across switches so intrusive RemoteShape/CfsScheduler nodes never dangle.
    std::unique_ptr<DeformablePreviewScene> scene_deformable;

    std::string line;
    while (std::getline(std::cin, line)) {
        if (line.empty())
            continue;
        if (line == "QUIT")
            break;

        const auto kv = parse_kv_line(line);
        InputParams p{};
        p.scene = get_str(kv, "scene", "deformable_infantry");
        p.t_ms = static_cast<int64_t>(get_num(kv, "t_ms", 0));
        p.ctrl = get_bool(kv, "ctrl", false);
        p.auto_aim = get_bool(kv, "auto_aim", false);
        p.spin_fast = get_bool(kv, "spin_fast", false);
        p.active_susp = get_bool(kv, "active_susp", false);
        p.use_vector = get_bool(kv, "use_vector", false);
        p.friction_on = get_bool(kv, "friction_on", true);
        p.chassis_deg = get_num(kv, "chassis_deg", 0.0);
        p.leg_deg = get_num(kv, "leg_deg", 38.0);
        p.cap_v = get_num(kv, "cap_v", 21.5);
        p.bat_v = get_num(kv, "bat_v", 24.6);
        p.friction_v = get_num(kv, "friction_v", 560.0);
        p.bullets = static_cast<int>(get_num(kv, "bullets", 220));
        p.base_hp = std::clamp(static_cast<int>(get_num(kv, "base_hp", 10000)), 0, 10000);
        p.max_hz = std::clamp(get_num(kv, "max_hz", 25.0), 1.0, 30.0);

        if (p.scene != active_scene) {
            const auto hide_now = kit::Clock::time_point{std::chrono::milliseconds{p.t_ms}};
            if (scene_deformable) {
                scene_deformable->root.set_visible(false);
                scene_deformable->root.sync(hide_now, budget);
            }
            drain_to_wire();
            remote_shapes.clear();
            text_packets_total = 0;

            active_scene = "deformable_infantry";
            if (!scene_deformable)
                scene_deformable = std::make_unique<DeformablePreviewScene>();
            scene_deformable->root.set_visible(true);
        }

        const double lost_hp = std::clamp(10000.0 - static_cast<double>(p.base_hp), 0.0, 10000.0);
        const double lambda = std::clamp(1.0 - lost_hp / 20000.0, 0.5, 1.0);
        const double eff_bps = std::round(3720.0 * lambda);
        const double eff_hz = std::min(p.max_hz, eff_bps / 120.0);

        budget.set_bandwidth_scale(lambda);
        budget.set_max_packet_hz(p.max_hz);
        const auto now = kit::Clock::time_point{std::chrono::milliseconds{p.t_ms}};

        size_t total_slots = 0;
        if (active_scene == "deformable_infantry" && scene_deformable) {
            scene_deformable->step(p, now, budget);
            total_slots = scene_deformable->root.total_shape_slots();
        }

        const size_t packets = drain_to_wire();
        size_t active_text_nodes = 0;
        for (const auto& [id, ws] : remote_shapes) {
            if (ws.shape_type == 7 && ws.width > 0)
                ++active_text_nodes;
        }
        emit_json_frame(
            active_scene, remote_shapes, total_slots, packets, text_packets_total, lambda, eff_bps,
            eff_hz, active_text_nodes);
    }
    return 0;
}
