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

#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Geometry>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_description/wheel_leg.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/chassis_mode.hpp>
#include <rmcs_msgs/game_stage.hpp>
#include <rmcs_msgs/gimbal_mode.hpp>
#include <rmcs_msgs/keyboard.hpp>
#include <rmcs_msgs/mouse.hpp>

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

void feed_blackboard(const std::map<std::string, std::string>& kv, double lambda) {
    auto& bb = rmcs_executor::PreviewBlackboard::instance();

    const int64_t t_ms = static_cast<int64_t>(get_num(kv, "t_ms", 0));
    const bool ctrl = get_bool(kv, "ctrl", false);
    const bool auto_aim = get_bool(kv, "auto_aim", false);
    const bool spin_fast = get_bool(kv, "spin_fast", false);
    const bool active_susp = get_bool(kv, "active_susp", false);
    const bool friction_on = get_bool(kv, "friction_on", true);
    const double chassis_deg = get_num(kv, "chassis_deg", 0.0);
    const double chassis_yaw_rpm = get_num(kv, "chassis_yaw_rpm", 120.0);
    const double chassis_pitch_deg = get_num(kv, "chassis_pitch_deg", 6.0);
    const double chassis_roll_deg = get_num(kv, "chassis_roll_deg", -8.0);
    const double gimbal_pitch_deg = get_num(kv, "gimbal_pitch_deg", 3.0);
    const double gimbal_roll_deg = get_num(kv, "gimbal_roll_deg", 2.0);
    const double leg_deg = get_num(kv, "leg_deg", 38.0);
    const double cap_v = get_num(kv, "cap_v", 21.5);
    const double bat_v = get_num(kv, "bat_v", 24.6);
    const double buf_cap_v = get_num(kv, "buf_cap_v", 23.2);
    const double tof_m = get_num(kv, "tof_m", 4.3);
    const double power_w = get_num(kv, "power_w", 52.0);
    const double friction_v = get_num(kv, "friction_v", 560.0);
    const int bullets = std::max(0, static_cast<int>(get_num(kv, "bullets", 220)));

    constexpr double kDegToRad = std::numbers::pi_v<double> / 180.0;
    const double chassis_rad = chassis_deg * kDegToRad;
    const double leg_rad = leg_deg * kDegToRad;
    const Eigen::Quaterniond q_chassis =
        Eigen::AngleAxisd(-chassis_pitch_deg * kDegToRad, Eigen::Vector3d::UnitY())
        * Eigen::AngleAxisd(chassis_roll_deg * kDegToRad, Eigen::Vector3d::UnitX());
    const Eigen::Quaterniond q_gimbal =
        Eigen::AngleAxisd(-gimbal_pitch_deg * kDegToRad, Eigen::Vector3d::UnitY())
        * Eigen::AngleAxisd(gimbal_roll_deg * kDegToRad, Eigen::Vector3d::UnitX());

    bb.set<std::chrono::steady_clock::time_point>(
        "/predefined/timestamp",
        std::chrono::steady_clock::time_point{std::chrono::milliseconds{t_ms}});
    bb.set<double>("/referee/command/bandwidth_scale", lambda);
    bb.set<rmcs_msgs::GameStage>("/referee/game/stage", rmcs_msgs::GameStage::STARTED);

    bb.set<rmcs_msgs::ChassisMode>(
        "/chassis/control_mode",
        spin_fast ? rmcs_msgs::ChassisMode::SPIN_FAST : rmcs_msgs::ChassisMode::AUTO);
    bb.set<bool>("/chassis/active_suspension/active", active_susp);
    bb.set<double>("/chassis/angle", chassis_rad);
    bb.set<double>("/chassis/control_angle", std::numeric_limits<double>::quiet_NaN());
    bb.set<double>("/gimbal/yaw/angle", -chassis_rad);
    bb.set<double>("/gimbal/pitch/angle", 0.0);
    bb.set<rmcs_msgs::GimbalMode>("/gimbal/mode", rmcs_msgs::GimbalMode::IMU);

    bb.set<double>("/chassis/supercap/voltage", cap_v);
    bb.set<bool>("/chassis/supercap/enabled", ctrl);
    bb.set<double>("/chassis/voltage", bat_v);
    bb.set<double>("/chassis/buffercap/voltage", buf_cap_v);
    bb.set<double>("/chassis/tof/front_distance/distance", tof_m);
    bb.set<double>("/chassis/power", power_w);
    bb.set<double>("/chassis/control_power_limit", 80.0);
    bb.set<double>("/chassis/supercap/charge_power_limit", ctrl ? 120.0 : 80.0);

    // Deformable infantry 4-leg physical angles
    bb.set<double>("/chassis/left_front_joint/physical_angle", leg_rad);
    bb.set<double>("/chassis/left_back_joint/physical_angle", leg_rad);
    bb.set<double>("/chassis/right_back_joint/physical_angle", leg_rad);
    bb.set<double>("/chassis/right_front_joint/physical_angle", leg_rad);

    // Wheel-leg closed-chain joint vector (smooth squat -> standing -> extended height)
    const double norm = std::clamp((leg_deg - 8.0) / 50.0, 0.0, 1.0);
    const double hip_l = -(0.35 + norm * 0.90);
    const double delta_l = 0.15 + norm * 0.90;
    const double hip_r = -hip_l;
    const double delta_r = -delta_l;
    bb.set<rmcs_description::wheel_leg::JointVector>(
        "/wheel_leg/state/position", {hip_l, hip_l + delta_l, hip_r, hip_r + delta_r, 0.0, 0.0});
    bb.set<Eigen::Quaterniond>("/wheel_leg/imu/quaternion", q_chassis);
    bb.set<Eigen::Vector3d>(
        "/wheel_leg/imu/angular_velocity",
        {0.0, 0.0, chassis_yaw_rpm * (2.0 * std::numbers::pi_v<double> / 60.0)});
    bb.set<Eigen::Vector3d>(
        "/wheel_leg/state/gravity", q_chassis.conjugate() * -Eigen::Vector3d::UnitZ());
    auto tf_ptr = bb.get_or_create<rmcs_description::Tf>("/tf");
    tf_ptr->set_transform<rmcs_description::PitchLink, rmcs_description::OdomImu>(
        q_gimbal.conjugate());

    // Bullets (both uint16_t and int64_t variants used across robots)
    bb.set<uint16_t>("/referee/shooter/bullet_allowance", static_cast<uint16_t>(bullets));
    bb.set<int64_t>(
        "/gimbal/control_bullet_allowance/limited_by_heat", static_cast<int64_t>(bullets));

    // Friction wheels (infantry / deformable / hero)
    const double ctrl_vel = friction_on ? friction_v : 0.0;
    const double meas_vel = friction_on ? friction_v : 0.0;
    bb.set<double>("/gimbal/left_friction/working_velocity", friction_v);
    bb.set<double>("/gimbal/left_friction/control_velocity", ctrl_vel);
    bb.set<double>("/gimbal/left_friction/velocity", meas_vel);
    bb.set<double>("/gimbal/right_friction/velocity", meas_vel);
    bb.set<double>("/gimbal/first_back_friction/control_velocity", ctrl_vel);
    bb.set<double>("/gimbal/first_back_friction/velocity", meas_vel);
    bb.set<double>("/gimbal/first_front_friction/velocity", meas_vel);

    // Auto-aim preview target when enabled
    bb.set<Eigen::Vector3d>(
        "/auto_aim/robot_center", auto_aim
                                      ? Eigen::Vector3d{3.2, 0.12 * std::sin(t_ms * 0.002), 0.05}
                                      : Eigen::Vector3d::Zero());
    bb.set<bool>("/auto_aim/should_shoot", auto_aim && ctrl);
    bb.set<bool>("/auto_aim/single_shoot", false);

    auto mouse = rmcs_msgs::Mouse::zero();
    mouse.right = auto_aim;
    bb.set<rmcs_msgs::Mouse>("/remote/mouse", mouse);

    auto keyboard = rmcs_msgs::Keyboard::zero();
    keyboard.ctrl = ctrl;
    bb.set<rmcs_msgs::Keyboard>("/remote/keyboard", keyboard);
}

void emit_json_frame(
    const std::string& scene_name, const std::map<uint8_t, WireShape>& shapes, size_t packets_delta,
    size_t text_packets_total, double lambda, double eff_bps, double eff_hz) {
    size_t active_visible = 0;
    size_t active_text = 0;
    for (const auto& [id, s] : shapes) {
        if (s.width > 0) {
            ++active_visible;
            if (s.shape_type == 7)
                ++active_text;
        }
    }

    std::cout << "{\"scene\":\"" << json_escape(scene_name) << "\""
              << ",\"slots_used\":" << active_visible << ",\"max_slots\":201"
              << ",\"wire_count\":" << shapes.size() << ",\"packets_delta\":" << packets_delta
              << ",\"text_packets_total\":" << text_packets_total
              << ",\"text_nodes\":" << active_text << ",\"lambda\":" << lambda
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
    auto& factory = rmcs_executor::preview_component_factory();
    if (!factory) {
        std::cerr << "No PLUGINLIB_EXPORT_CLASS component registered in this .cpp file.\n";
        return 2;
    }

    auto component = factory();
    // Seed initial default values before before_updating() so optional inputs are populated.
    feed_blackboard({}, 1.0);
    component->before_pairing();
    component->before_updating();

    std::map<uint8_t, WireShape> remote_shapes;
    size_t text_packets_total = 0;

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

    const std::string class_name = rmcs_executor::preview_component_class_name();
    std::string line;
    while (std::getline(std::cin, line)) {
        if (line == "QUIT")
            break;

        const auto kv = parse_kv_line(line);
        const int base_hp = std::clamp(static_cast<int>(get_num(kv, "base_hp", 10000)), 0, 10000);
        const double max_hz = std::clamp(get_num(kv, "max_hz", 25.0), 1.0, 30.0);
        const double lost_hp = std::clamp(10000.0 - static_cast<double>(base_hp), 0.0, 10000.0);
        const double lambda = std::clamp(1.0 - lost_hp / 20000.0, 0.5, 1.0);
        const double eff_bps = std::round(3720.0 * lambda);
        const double eff_hz = std::min(max_hz, eff_bps / 120.0);

        feed_blackboard(kv, lambda);
        component->update();

        const size_t packets = drain_to_wire();
        emit_json_frame(
            class_name, remote_shapes, packets, text_packets_total, lambda, eff_bps, eff_hz);
    }
    return 0;
}
