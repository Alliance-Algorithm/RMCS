#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <numbers>

#include <eigen3/Eigen/Geometry>
#include <rclcpp/node.hpp>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_description/wheel_leg.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/chassis_mode.hpp>
#include <rmcs_msgs/mouse.hpp>

#include "referee/app/ui/kit/ui_kit.hpp"
#include "referee/app/ui/widget/dual_gyro_attitude.hpp"
#include "referee/app/ui/widget/wheel_leg_posture.hpp"

namespace rmcs_core::referee::app::ui {

class WheelLegInfantry
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    WheelLegInfantry()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , status_ring_(26.5, 26.5, 600.0, 300) {

        build_scene();

        register_input("/predefined/timestamp", timestamp_, false);
        register_input("/referee/command/bandwidth_scale", bandwidth_scale_, false);
        register_input("/chassis/control_mode", chassis_mode_, false);

        register_input("/chassis/angle", chassis_angle_, false);
        register_input("/chassis/control_angle", chassis_control_angle_, false);
        register_input("/gimbal/yaw/angle", gimbal_yaw_angle_, false);
        register_input("/wheel_leg/state/position", wheel_leg_position_, false);
        register_input("/wheel_leg/imu/quaternion", chassis_imu_quaternion_, false);
        register_input("/wheel_leg/imu/angular_velocity", chassis_imu_angular_velocity_, false);
        register_input("/wheel_leg/state/gravity", chassis_gravity_, false);
        register_input("/tf", tf_, false);

        register_input("/chassis/supercap/voltage", supercap_voltage_);
        register_input("/chassis/supercap/enabled", supercap_enabled_, false);

        register_input("/chassis/voltage", chassis_voltage_);
        register_input("/chassis/buffercap/voltage", buffer_capacitor_voltage_, false);
        register_input("/chassis/tof/front_distance/distance", front_tof_distance_, false);
        register_input("/chassis/control_power_limit", chassis_control_power_limit_, false);
        register_input("/chassis/supercap/charge_power_limit", supercap_charge_power_limit_, false);

        register_input("/referee/shooter/bullet_allowance", robot_bullet_allowance_);

        register_input("/gimbal/left_friction/control_velocity", left_friction_control_velocity_);
        register_input("/gimbal/left_friction/velocity", left_friction_velocity_);
        register_input("/gimbal/right_friction/velocity", right_friction_velocity_);

        register_input("/remote/mouse", mouse_);
    }

    void before_updating() override {
        if (buffer_capacitor_voltage_.ready())
            status_ring_.enable_dual_voltage_scale();
        wheel_leg_posture_.set_visible(wheel_leg_position_.ready());
    }

    void update() override {
        const auto now = timestamp_.ready() ? *timestamp_ : kit::Clock::now();
        budget_.set_bandwidth_scale(bandwidth_scale_.ready() ? *bandwidth_scale_ : 1.0);

        update_chassis_direction_indicator();
        update_dual_gyro_attitude();
        if (wheel_leg_position_.ready())
            wheel_leg_posture_.update(*wheel_leg_position_);

        if (chassis_control_power_limit_.ready() && std::isfinite(*chassis_control_power_limit_)) {
            chassis_control_power_limit_indicator_.set_visible(true);
            chassis_control_power_limit_indicator_.set_value(*chassis_control_power_limit_);
        } else {
            chassis_control_power_limit_indicator_.set_visible(false);
        }
        if (supercap_charge_power_limit_.ready() && std::isfinite(*supercap_charge_power_limit_)) {
            supercap_control_power_limit_indicator_.set_visible(true);
            supercap_control_power_limit_indicator_.set_value(*supercap_charge_power_limit_);
        } else {
            supercap_control_power_limit_indicator_.set_visible(false);
        }
        if (front_tof_distance_.ready() && std::isfinite(*front_tof_distance_)
            && *front_tof_distance_ >= 0.0) {
            front_tof_distance_number_.set_visible(true);
            front_tof_distance_number_.set_value(*front_tof_distance_);
        } else {
            front_tof_distance_number_.set_visible(false);
        }

        status_ring_.update_bullet_allowance(*robot_bullet_allowance_);
        status_ring_.update_friction_wheel_speed(
            std::min(*left_friction_velocity_, *right_friction_velocity_),
            *left_friction_control_velocity_ > 0);
        status_ring_.update_supercap(
            *supercap_voltage_, supercap_enabled_.ready() && *supercap_enabled_);
        status_ring_.update_battery_power(*chassis_voltage_);
        if (buffer_capacitor_voltage_.ready())
            status_ring_.update_buffer_capacitor_voltage(*buffer_capacitor_voltage_);

        status_ring_.update_auto_aim_enable(mouse_->right == 1);

        root_.sync(now, budget_);
    }

private:
    static constexpr kit::Vec2 kScreenCenter{kit::kScreenCenterX, kit::kScreenCenterY};
    static constexpr kit::Vec2 kCrosshairOrigin{
        kit::kScreenCenterX - 12.0, kit::kScreenCenterY - 37.0};
    static constexpr kit::Vec2 kAttitudeClusterCenter{kit::kScreenCenterX, 72.0};

    void build_scene() {
        root_.set_size(kit::kScreenWidth, kit::kScreenHeight);

        // Layer 0: static reference guidelines
        root_.add_child(center_guidelines_);
        center_guidelines_.set_pos(kScreenCenter);
        center_guidelines_.set_layer(0);
        center_guidelines_.set_priority(kit::PriorityTier::DECORATIVE);

        horizontal_guidelines_.configure(
            kit::MirrorLinePair::Axis::HORIZONTAL, 110.0, 360.0, kit::Color::WHITE, 2.0);
        center_guidelines_.add_child(horizontal_guidelines_);

        vertical_top_guideline_.set_points({0.0, 800.0 - kit::kScreenCenterY}, {0.0, 110.0});
        vertical_top_guideline_.set_color(kit::Color::WHITE);
        vertical_top_guideline_.set_stroke_width(2.0);
        center_guidelines_.add_child(vertical_top_guideline_);

        vertical_bottom_guideline_.set_points({0.0, -110.0}, {0.0, 200.0 - kit::kScreenCenterY});
        vertical_bottom_guideline_.set_color(kit::Color::WHITE);
        vertical_bottom_guideline_.set_stroke_width(2.0);
        center_guidelines_.add_child(vertical_bottom_guideline_);

        yaw_guideline_top_.set_points(
            {-32.0, 830.0 - kit::kScreenCenterY}, {32.0, 830.0 - kit::kScreenCenterY});
        yaw_guideline_top_.set_color(kit::Color::WHITE);
        yaw_guideline_top_.set_stroke_width(2.0);
        center_guidelines_.add_child(yaw_guideline_top_);

        yaw_guideline_tick_.set_points(
            {0.0, 830.0 - kit::kScreenCenterY}, {0.0, 820.0 - kit::kScreenCenterY});
        yaw_guideline_tick_.set_color(kit::Color::WHITE);
        yaw_guideline_tick_.set_stroke_width(2.0);
        center_guidelines_.add_child(yaw_guideline_tick_);

        // Layer 1: four-quadrant status ring (+ 22/26 dual voltage scale for buffer cap)
        root_.add_child(status_ring_);
        status_ring_.set_pos(kScreenCenter);
        status_ring_.set_layer(1);
        status_ring_.set_priority(kit::PriorityTier::DYNAMIC);

        // Layer 2: crosshair, wheel-leg posture, and rotating chassis forward direction arc
        root_.add_child(crosshair_);
        crosshair_.set_pos(kCrosshairOrigin);
        crosshair_.set_layer(2);
        crosshair_.set_priority(kit::PriorityTier::CRITICAL);
        crosshair_.set_style(kit::CrosshairItem::Style::PLUS);
        crosshair_.set_arms(8.0, 16.0);
        crosshair_.set_stroke_width(2.0);
        crosshair_.set_color(kit::Color::WHITE);

        root_.add_child(dual_gyro_attitude_);
        dual_gyro_attitude_.set_pos(kAttitudeClusterCenter);
        dual_gyro_attitude_.set_layer(2);
        dual_gyro_attitude_.set_priority(kit::PriorityTier::DYNAMIC);

        root_.add_child(wheel_leg_posture_);
        wheel_leg_posture_.set_pos(kAttitudeClusterCenter);
        wheel_leg_posture_.set_layer(2);
        wheel_leg_posture_.set_priority(kit::PriorityTier::DYNAMIC);
        wheel_leg_posture_.set_visible(false);

        root_.add_child(chassis_direction_indicator_);
        chassis_direction_indicator_.set_pos(kScreenCenter);
        chassis_direction_indicator_.set_layer(2);
        chassis_direction_indicator_.set_priority(kit::PriorityTier::CRITICAL);
        chassis_direction_indicator_.set_radius(84.0);
        chassis_direction_indicator_.set_stroke_width(8.0);
        chassis_direction_indicator_.set_color(kit::Color::CYAN);
        chassis_direction_indicator_.set_visible(false);

        root_.add_child(chassis_control_direction_indicator_);
        chassis_control_direction_indicator_.set_pos(kScreenCenter);
        chassis_control_direction_indicator_.set_layer(2);
        chassis_control_direction_indicator_.set_priority(kit::PriorityTier::DYNAMIC);
        chassis_control_direction_indicator_.set_color(kit::Color::CYAN);
        chassis_control_direction_indicator_.set_visible(false);

        // Layer 3: top centered front-TOF distance [m], power limit telemetry, and timer
        root_.add_child(front_tof_distance_number_);
        front_tof_distance_number_.set_pos(kit::kScreenCenterX, 856.0);
        front_tof_distance_number_.set_layer(3);
        front_tof_distance_number_.set_priority(kit::PriorityTier::DYNAMIC);
        front_tof_distance_number_.set_font_size(16.0);
        front_tof_distance_number_.set_stroke_width(2.0);
        front_tof_distance_number_.set_color(kit::Color::WHITE);
        front_tof_distance_number_.set_align(kit::TextAlign::CENTER);
        front_tof_distance_number_.set_decimals(1);
        front_tof_distance_number_.set_visible(false);

        root_.add_child(chassis_control_power_limit_indicator_);
        chassis_control_power_limit_indicator_.set_pos(kit::kScreenCenterX + 10.0, 820.0);
        chassis_control_power_limit_indicator_.set_layer(3);
        chassis_control_power_limit_indicator_.set_priority(kit::PriorityTier::NORMAL);
        chassis_control_power_limit_indicator_.set_font_size(20.0);
        chassis_control_power_limit_indicator_.set_stroke_width(2.0);
        chassis_control_power_limit_indicator_.set_color(kit::Color::WHITE);
        chassis_control_power_limit_indicator_.set_decimals(3);

        root_.add_child(supercap_control_power_limit_indicator_);
        supercap_control_power_limit_indicator_.set_pos(kit::kScreenCenterX + 10.0, 790.0);
        supercap_control_power_limit_indicator_.set_layer(3);
        supercap_control_power_limit_indicator_.set_priority(kit::PriorityTier::NORMAL);
        supercap_control_power_limit_indicator_.set_font_size(20.0);
        supercap_control_power_limit_indicator_.set_stroke_width(2.0);
        supercap_control_power_limit_indicator_.set_color(kit::Color::WHITE);
        supercap_control_power_limit_indicator_.set_decimals(3);
    }

    static kit::Color chassis_direction_indicator_color(rmcs_msgs::ChassisMode mode) noexcept {
        switch (mode) {
        case rmcs_msgs::ChassisMode::SPIN_FAST: return kit::Color::GREEN;
        case rmcs_msgs::ChassisMode::AUTO: return kit::Color::CYAN;
        case rmcs_msgs::ChassisMode::STEP_DOWN: return kit::Color::PINK;
        default: return kit::Color::WHITE;
        }
    }

    void update_chassis_direction_indicator() {
        const auto mode = chassis_mode_.ready() ? *chassis_mode_ : rmcs_msgs::ChassisMode::AUTO;
        const bool has_chassis_angle = chassis_angle_.ready() && std::isfinite(*chassis_angle_);
        const bool has_gimbal_yaw = gimbal_yaw_angle_.ready() && std::isfinite(*gimbal_yaw_angle_);
        const bool direction_visible = has_chassis_angle || has_gimbal_yaw;
        chassis_direction_indicator_.set_visible(direction_visible);
        if (direction_visible) {
            chassis_direction_indicator_.set_color(chassis_direction_indicator_color(mode));
            // Rotate with chassis forward direction (same convention as omni-infantry).
            const double heading_rad = has_chassis_angle ? -*chassis_angle_ : *gimbal_yaw_angle_;
            set_direction_arc(chassis_direction_indicator_, heading_rad, 30.0);
        }

        const bool step_down = mode == rmcs_msgs::ChassisMode::STEP_DOWN;
        const bool launch_ramp = mode == rmcs_msgs::ChassisMode::LAUNCH_RAMP;
        const bool target_visible = (step_down || launch_ramp) && chassis_control_angle_.ready()
                                 && std::isfinite(*chassis_control_angle_);
        chassis_control_direction_indicator_.set_visible(target_visible);
        if (target_visible) {
            chassis_control_direction_indicator_.set_color(kit::Color::CYAN);
            chassis_control_direction_indicator_.set_stroke_width(step_down ? 8.0 : 28.0);
            chassis_control_direction_indicator_.set_radius(step_down ? 92.0 : 102.0);
            set_direction_arc(
                chassis_control_direction_indicator_, -*chassis_control_angle_,
                step_down ? 30.0 : 4.0);
        }
    }

    void update_dual_gyro_attitude() {
        if (chassis_imu_quaternion_.ready()) {
            dual_gyro_attitude_.update_chassis_quaternion(*chassis_imu_quaternion_);
        } else if (chassis_gravity_.ready()) {
            dual_gyro_attitude_.update_chassis_up(-(*chassis_gravity_));
        } else {
            dual_gyro_attitude_.set_chassis_visible(false);
        }

        if (chassis_imu_angular_velocity_.ready())
            dual_gyro_attitude_.update_chassis_yaw_rate_rad_s(chassis_imu_angular_velocity_->z());
        else
            dual_gyro_attitude_.set_yaw_rate_visible(false);

        if (tf_.ready()) {
            const auto up_gimbal = fast_tf::cast<rmcs_description::PitchLink>(
                rmcs_description::OdomImu::DirectionVector{Eigen::Vector3d::UnitZ()}, *tf_);
            dual_gyro_attitude_.update_gimbal_up(*up_gimbal);
        } else {
            dual_gyro_attitude_.set_gimbal_visible(false);
        }
    }

    static void set_direction_arc(kit::ArcItem& arc, double angle_rad, double half_width_deg) {
        constexpr double turn = 2.0 * std::numbers::pi;
        const double heading_deg = std::round(std::fmod(angle_rad, turn) * 360.0 / turn);
        arc.set_midpoint_span(heading_deg, half_width_deg);
    }

    InputInterface<std::chrono::steady_clock::time_point> timestamp_;
    InputInterface<double> bandwidth_scale_;
    InputInterface<rmcs_msgs::ChassisMode> chassis_mode_;
    InputInterface<double> chassis_angle_, chassis_control_angle_, gimbal_yaw_angle_;
    InputInterface<rmcs_description::wheel_leg::JointVector> wheel_leg_position_;
    InputInterface<Eigen::Quaterniond> chassis_imu_quaternion_;
    InputInterface<Eigen::Vector3d> chassis_imu_angular_velocity_;
    InputInterface<Eigen::Vector3d> chassis_gravity_;
    InputInterface<rmcs_description::Tf> tf_;

    InputInterface<double> supercap_voltage_;
    InputInterface<bool> supercap_enabled_;

    InputInterface<double> chassis_voltage_;
    InputInterface<double> buffer_capacitor_voltage_;
    InputInterface<double> front_tof_distance_;
    InputInterface<double> chassis_control_power_limit_;
    InputInterface<double> supercap_charge_power_limit_;

    InputInterface<uint16_t> robot_bullet_allowance_;

    InputInterface<double> left_friction_control_velocity_;
    InputInterface<double> left_friction_velocity_;
    InputInterface<double> right_friction_velocity_;

    InputInterface<rmcs_msgs::Mouse> mouse_;

    kit::GroupNode root_{};
    kit::GroupNode center_guidelines_{};
    kit::MirrorLinePair horizontal_guidelines_{};
    kit::LineItem vertical_top_guideline_{};
    kit::LineItem vertical_bottom_guideline_{};
    kit::LineItem yaw_guideline_top_{};
    kit::LineItem yaw_guideline_tick_{};

    kit::StatusRingView status_ring_;
    kit::CrosshairItem crosshair_{};
    DualGyroAttitude dual_gyro_attitude_{};
    WheelLegPosture wheel_leg_posture_{};

    kit::ArcItem chassis_direction_indicator_{};
    kit::ArcItem chassis_control_direction_indicator_{};

    kit::NativeFloat front_tof_distance_number_{};
    kit::NativeFloat chassis_control_power_limit_indicator_{};
    kit::NativeFloat supercap_control_power_limit_indicator_{};

    kit::BandwidthBudget budget_{};
};

} // namespace rmcs_core::referee::app::ui

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::referee::app::ui::WheelLegInfantry, rmcs_executor::Component)
