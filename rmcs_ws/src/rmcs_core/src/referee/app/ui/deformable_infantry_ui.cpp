#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <numbers>

#include <fmt/format.h>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/chassis_mode.hpp>
#include <rmcs_msgs/game_stage.hpp>
#include <rmcs_msgs/keyboard.hpp>
#include <rmcs_msgs/mouse.hpp>

#include "referee/app/ui/kit/ui_kit.hpp"

namespace rmcs_core::referee::app::ui {

class DeformableInfantry
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    DeformableInfantry()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , status_ring_(24.0, 26.5, 600.0, 300)
        , ctrl_transition_(0.5, kit::Easing::EASE_IN_OUT_CUBIC) {

        double deformable_leg_min_angle_deg = 17.0;
        double deformable_leg_max_angle_deg = 75.0;
        get_parameter_or(
            "deformable_leg_min_angle_deg", deformable_leg_min_angle_deg,
            deformable_leg_min_angle_deg);
        get_parameter_or(
            "deformable_leg_max_angle_deg", deformable_leg_max_angle_deg,
            deformable_leg_max_angle_deg);
        get_parameter_or("use_vector_speed_font", use_vector_speed_font_, use_vector_speed_font_);

        build_scene(deformable_leg_min_angle_deg, deformable_leg_max_angle_deg);

        register_input("/predefined/timestamp", timestamp_);
        register_input("/referee/command/bandwidth_scale", bandwidth_scale_, false);
        register_input("/chassis/control_mode", chassis_mode_);
        register_input("/chassis/active_suspension/active", active_suspension_active_);

        register_input("/chassis/angle", chassis_angle_);
        register_input("/chassis/supercap/voltage", supercap_voltage_);
        register_input("/chassis/supercap/enabled", supercap_enabled_);

        register_input("/chassis/voltage", chassis_voltage_);

        for (size_t i = 0; i < kJointCount; ++i) {
            register_input(
                fmt::format("/chassis/{}_joint/physical_angle", kJointName[i]),
                joint_physical_angle_[i], false);
        }

        register_input("/referee/shooter/bullet_allowance", robot_bullet_allowance_);

        register_input("/gimbal/left_friction/working_velocity", left_friction_working_velocity_);
        register_input("/gimbal/left_friction/control_velocity", left_friction_control_velocity_);
        register_input("/gimbal/left_friction/velocity", left_friction_velocity_);
        register_input("/gimbal/right_friction/velocity", right_friction_velocity_);

        register_input("/remote/mouse", mouse_);
        register_input("/remote/keyboard", keyboard_);

        register_input("/referee/game/stage", game_stage_);

        ctrl_transition_.reset(false);
    }

    void update() override {
        const auto now = *timestamp_;
        budget_.set_bandwidth_scale(bandwidth_scale_.ready() ? *bandwidth_scale_ : 1.0);

        update_chassis_direction_indicator();
        update_deformable_chassis_leg_arcs();
        update_ctrl_ui(now);
        update_friction_speed_readout();

        status_ring_.update_bullet_allowance(*robot_bullet_allowance_);
        const double friction_wheel_speed =
            std::min(*left_friction_velocity_, *right_friction_velocity_);
        const bool friction_wheel_enabled = *left_friction_control_velocity_ > 0;
        status_ring_.update_friction_wheel_speed(friction_wheel_speed, friction_wheel_enabled);
        status_ring_.update_supercap_energy(
            *supercap_voltage_, *supercap_enabled_, kSupercapCutoffVoltage);
        status_ring_.update_battery_power(*chassis_voltage_);
        status_ring_.update_auto_aim_enable(mouse_->right == 1);

        root_.sync(now, budget_);
    }

private:
    static constexpr double kSupercapCutoffVoltage = 8.0;
    static constexpr double kFrictionIndicatorRadius = 430.0;
    static constexpr double kFrictionIndicatorFontSize = 20.0;
    static constexpr kit::Vec2 kScreenCenter{kit::kScreenCenterX, kit::kScreenCenterY};
    static constexpr kit::Vec2 kCrosshairOrigin{
        kit::kScreenCenterX - 2.0, kit::kScreenCenterY - 30.0};
    static constexpr kit::Vec2 kCtrlRevealOffset{45.0, 20.0};

    static constexpr size_t kJointCount = 4;
    static constexpr const char* kJointName[] = {
        "left_front",
        "left_back",
        "right_back",
        "right_front",
    };

    static kit::Vec2 friction_indicator_pos() {
        const double d = kFrictionIndicatorRadius / std::numbers::sqrt2;
        return {
            std::round(kit::kScreenCenterX + d),
            std::round(kit::kScreenCenterY + d - kFrictionIndicatorFontSize * 0.5),
        };
    }

    void build_scene(double leg_min_deg, double leg_max_deg) {
        root_.set_size(kit::kScreenWidth, kit::kScreenHeight);

        // Layer 0: static center reference guidelines
        root_.add_child(center_guidelines_);
        center_guidelines_.set_pos(kScreenCenter);
        center_guidelines_.set_layer(0);
        center_guidelines_.set_priority(kit::PriorityTier::DECORATIVE);

        horizontal_guidelines_.configure(
            kit::MirrorLinePair::Axis::HORIZONTAL, 110.0, 360.0, kit::Color::WHITE, 2.0);
        center_guidelines_.add_child(horizontal_guidelines_);

        vertical_top_guideline_.set_points({0.0, 260.0}, {0.0, 110.0});
        vertical_top_guideline_.set_color(kit::Color::WHITE);
        vertical_top_guideline_.set_stroke_width(2.0);
        center_guidelines_.add_child(vertical_top_guideline_);

        vertical_bottom_guideline_.set_points({0.0, -110.0}, {0.0, -340.0});
        vertical_bottom_guideline_.set_color(kit::Color::WHITE);
        vertical_bottom_guideline_.set_stroke_width(2.0);
        center_guidelines_.add_child(vertical_bottom_guideline_);

        // Layer 1: four-quadrant status ring
        root_.add_child(status_ring_);
        status_ring_.set_pos(kScreenCenter);
        status_ring_.set_layer(1);
        status_ring_.set_priority(kit::PriorityTier::DYNAMIC);

        // Layer 2: chassis heading + deformable leg top-view + crosshair
        root_.add_child(chassis_overlay_);
        chassis_overlay_.set_pos(kScreenCenter);
        chassis_overlay_.set_layer(2);
        chassis_overlay_.set_priority(kit::PriorityTier::DYNAMIC);
        chassis_overlay_.set_leg_angle_range(leg_min_deg, leg_max_deg);
        chassis_overlay_.set_direction_style(kit::Color::PINK, 0.0, 30.0);

        root_.add_child(crosshair_group_);
        crosshair_group_.set_pos(kCrosshairOrigin);
        crosshair_group_.set_layer(2);
        crosshair_group_.set_priority(kit::PriorityTier::CRITICAL);

        crosshair_circle_.set_style(kit::CrosshairItem::Style::CIRCLE);
        crosshair_circle_.set_radius(8.0);
        crosshair_circle_.set_stroke_width(2.0);
        crosshair_circle_.set_color(kit::Color::WHITE);
        crosshair_group_.add_child(crosshair_circle_);

        // Layer 3: numeric readouts (native integer default, optional vector stroke font)
        const kit::Vec2 speed_pos = friction_indicator_pos();
        root_.add_child(speed_native_);
        speed_native_.set_pos(speed_pos);
        speed_native_.set_layer(3);
        speed_native_.set_priority(kit::PriorityTier::NORMAL);
        speed_native_.set_font_size(kFrictionIndicatorFontSize);
        speed_native_.set_stroke_width(2.0);
        speed_native_.set_color(kit::Color::PINK);
        speed_native_.set_align(kit::TextAlign::CENTER);
        speed_native_.set_visible(!use_vector_speed_font_);

        root_.add_child(speed_vector_);
        speed_vector_.set_pos(speed_pos);
        speed_vector_.set_layer(3);
        speed_vector_.set_priority(kit::PriorityTier::NORMAL);
        speed_vector_.set_font_height(kFrictionIndicatorFontSize);
        speed_vector_.set_stroke_width(2.0);
        speed_vector_.set_color(kit::Color::PINK);
        speed_vector_.set_align(kit::TextAlign::CENTER);
        speed_vector_.set_visible(use_vector_speed_font_);

        root_.add_child(time_reminder_);
        time_reminder_.set_pos(kit::kScreenCenterX + 150.0, kit::kScreenCenterY + 65.0);
        time_reminder_.set_layer(3);
        time_reminder_.set_priority(kit::PriorityTier::NORMAL);
        time_reminder_.set_font_size(50.0);
        time_reminder_.set_stroke_width(5.0);
        time_reminder_.set_color(kit::Color::PINK);
        time_reminder_.set_visible(false);
    }

    void update_ctrl_ui(std::chrono::steady_clock::time_point now) {
        const bool ctrl_active = keyboard_.ready() && keyboard_->ctrl;
        const double reveal = ctrl_transition_.update(now, ctrl_active, budget_);
        crosshair_group_.set_animating(ctrl_transition_.is_active());
        crosshair_group_.set_pos(kCrosshairOrigin + kCtrlRevealOffset * reveal);
    }

    void update_friction_speed_readout() {
        const bool enabled = *left_friction_control_velocity_ > 0;
        const auto speed_value =
            static_cast<int32_t>(std::lround(*left_friction_working_velocity_));
        const kit::Color color = enabled ? kit::Color::GREEN : kit::Color::PINK;

        if (use_vector_speed_font_) {
            speed_vector_.set_int(speed_value);
            speed_vector_.set_color(color);
        } else {
            speed_native_.set_value(speed_value);
            speed_native_.set_color(color);
        }
    }

    void update_chassis_direction_indicator() {
        chassis_overlay_.set_direction_style(
            chassis_direction_indicator_color(*chassis_mode_), 0.0, 30.0);
    }

    static kit::Color chassis_direction_indicator_color(rmcs_msgs::ChassisMode mode) {
        switch (mode) {
        case rmcs_msgs::ChassisMode::SPIN_FAST: return kit::Color::GREEN;
        case rmcs_msgs::ChassisMode::AUTO: return kit::Color::CYAN;
        case rmcs_msgs::ChassisMode::STEP_DOWN: return kit::Color::PINK;
        default: return kit::Color::WHITE;
        }
    }

    void update_deformable_chassis_leg_arcs() {
        if (!std::all_of(
                joint_physical_angle_.begin(), joint_physical_angle_.end(),
                [](const auto& j) { return j.ready(); })
            || !chassis_angle_.ready()) {
            chassis_overlay_.set_legs_visible(false);
            return;
        }

        std::array<double, kJointCount> leg_angles{};
        for (size_t i = 0; i < kJointCount; ++i)
            leg_angles[i] = *joint_physical_angle_[i];
        chassis_overlay_.update_legs(
            *chassis_angle_, leg_angles,
            active_suspension_active_.ready() && *active_suspension_active_);
    }

    InputInterface<std::chrono::steady_clock::time_point> timestamp_;
    InputInterface<double> bandwidth_scale_;
    InputInterface<rmcs_msgs::ChassisMode> chassis_mode_;
    InputInterface<bool> active_suspension_active_;
    InputInterface<double> chassis_angle_;

    InputInterface<double> supercap_voltage_;
    InputInterface<bool> supercap_enabled_;

    InputInterface<double> chassis_voltage_;

    std::array<InputInterface<double>, kJointCount> joint_physical_angle_;

    InputInterface<uint16_t> robot_bullet_allowance_;

    InputInterface<double> left_friction_working_velocity_;
    InputInterface<double> left_friction_control_velocity_;
    InputInterface<double> left_friction_velocity_;
    InputInterface<double> right_friction_velocity_;

    InputInterface<rmcs_msgs::Mouse> mouse_;
    InputInterface<rmcs_msgs::Keyboard> keyboard_;

    InputInterface<rmcs_msgs::GameStage> game_stage_;

    kit::GroupNode root_{};
    kit::GroupNode center_guidelines_{};
    kit::MirrorLinePair horizontal_guidelines_{};
    kit::LineItem vertical_top_guideline_{};
    kit::LineItem vertical_bottom_guideline_{};

    kit::StatusRingView status_ring_;
    kit::ChassisOverlayView chassis_overlay_{};

    kit::GroupNode crosshair_group_{};
    kit::CrosshairItem crosshair_circle_{};

    kit::NativeInt speed_native_{};
    kit::VectorNumber<4> speed_vector_{};
    kit::NativeInt time_reminder_{};

    kit::BandwidthBudget budget_{};
    kit::StateTransition ctrl_transition_;
    bool use_vector_speed_font_ = false;
};

} // namespace rmcs_core::referee::app::ui

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::referee::app::ui::DeformableInfantry, rmcs_executor::Component)
