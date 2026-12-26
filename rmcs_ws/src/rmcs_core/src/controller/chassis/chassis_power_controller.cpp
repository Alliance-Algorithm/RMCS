#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/chassis_mode.hpp>
#include <rmcs_msgs/keyboard.hpp>
#include <rmcs_msgs/mouse.hpp>
#include <rmcs_msgs/switch.hpp>

#include "referee/app/ui/shape/shape.hpp"

namespace rmcs_core::controller::chassis {

using namespace referee::app;

class ChassisPowerController
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    ChassisPowerController()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        shift_only_ = get_parameter_or<bool>("shift_only", false);
        if (has_parameter("unlimited_referee_power_w")) {
            unlimited_referee_power_ = get_parameter("unlimited_referee_power_w").as_double();
            if (!std::isfinite(unlimited_referee_power_) || unlimited_referee_power_ <= 0.)
                throw std::invalid_argument("Expected a positive finite referee fallback");
        }
        register_input("/chassis/control_mode", mode_);
        register_input("/chassis/supercap/online", supercap_online_, false);

        register_input("/remote/switch/right", switch_right_);
        register_input("/remote/switch/left", switch_left_);
        register_input("/remote/keyboard", keyboard_);
        register_input("/remote/rotary_knob", rotary_knob_);

        register_input("/chassis/power", chassis_power_);
        register_input("/chassis/supercap/voltage", supercap_voltage_);
        register_input("/chassis/supercap/enabled", supercap_enabled_);
        register_input("/rmcs_navigation/enable_supercap", navigation_supercap_, false);

        register_input("/referee/chassis/power_limit", chassis_power_limit_referee_);
        register_input("/referee/chassis/buffer_energy", chassis_buffer_energy_referee_);

        register_output("/chassis/supercap/charge_power_limit", supercap_charge_power_limit_, 0.0);
        register_output("/chassis/control_power_limit", chassis_control_power_limit_, 0.0);

        register_output(
            "/chassis/supercap/voltage/control_line", supercap_voltage_control_line_, 12.5);
        register_output("/chassis/supercap/voltage/base_line", supercap_voltage_base_line_, 12.0);
        register_output("/chassis/supercap/voltage/dead_line", supercap_voltage_dead_line_, 11.0);

        register_output("/chassis/climber/front/control_power_limit", control_power_limit_, 0.0);
    }

    void update() override {
        // Referee Status represents the 0xffff unrestricted field as positive infinity.
        referee_limit_ = *chassis_power_limit_referee_ == inf_ ? unlimited_referee_power_
                                                               : *chassis_power_limit_referee_;
        if (supercap_online_.ready() && (!std::isfinite(referee_limit_) || referee_limit_ <= 0.)) {
            reset_power_control();
            *supercap_charge_power_limit_ = 0.;
            return;
        }
        update_charging_power_limit();

        update_ui();

        using namespace rmcs_msgs;

        auto switch_right = *switch_right_;
        auto switch_left = *switch_left_;
        auto keyboard = *keyboard_;
        auto rotary_knob = *rotary_knob_;

        if ((switch_left == Switch::UNKNOWN || switch_right == Switch::UNKNOWN)
            || (switch_left == Switch::DOWN && switch_right == Switch::DOWN)) {
            reset_power_control();
            if (supercap_online_.ready())
                *supercap_charge_power_limit_ = 0.;
            return;
        }

        if (supercap_online_.ready() && !*supercap_online_) {
            // No fresh power measurement: allow neither buffer excess nor boost.
            reset_power_control();
            *chassis_control_power_limit_ = std::min(referee_limit_, *supercap_charge_power_limit_);
            return;
        }
        update_virtual_buffer_energy();

        boost_mode_ = keyboard.shift || (!shift_only_ && rotary_knob < -0.9);
        update_control_power_limit();
    }

private:
    void update_charging_power_limit() {
        // Maximum excess power when buffer energy is sufficient.
        constexpr double excess_power_limit = 35;

        //                     charging_power_limit =
        constexpr double buffer_energy_control_line = 120; // = referee + excess
        constexpr double buffer_energy_base_line = 30;     // = referee
        constexpr double buffer_energy_dead_line = 0;      // = 0

        *supercap_charge_power_limit_ =
            referee_limit_
                * std::clamp(
                    (*chassis_buffer_energy_referee_ - buffer_energy_dead_line)
                        / (buffer_energy_base_line - buffer_energy_dead_line),
                    0.0, 1.0)
            + excess_power_limit
                  * std::clamp(
                      (*chassis_buffer_energy_referee_ - buffer_energy_base_line)
                          / (buffer_energy_control_line - buffer_energy_base_line),
                      0.0, 1.0);
    }

    void reset_power_control() {
        virtual_buffer_energy_ = virtual_buffer_energy_limit_;
        chassis_power_limit_expected_ = 0.;
        boost_mode_ = false;
        *chassis_control_power_limit_ = 0.0;
        *control_power_limit_ = 0.0;
    }

    void update_virtual_buffer_energy() {
        constexpr double dt = 1e-3;
        virtual_buffer_energy_ += dt * (chassis_power_limit_expected_ - *chassis_power_);
        virtual_buffer_energy_ = std::clamp(
            virtual_buffer_energy_, 0.0,
            std::min(*chassis_buffer_energy_referee_, virtual_buffer_energy_limit_));
    }

    void update_control_power_limit() {
        double power_limit;

        const auto navigation_supercap_boost =
            !shift_only_ && navigation_supercap_.ready() && *navigation_supercap_;

        if ((boost_mode_ || navigation_supercap_boost) && *supercap_enabled_)
            power_limit = rmcs_msgs::is_powered(*mode_) && !supercap_online_.ready()
                            ? inf_
                            : referee_limit_ + 80.0;
        else
            power_limit = referee_limit_;
        const double requested_limit = power_limit;

        //                 chassis_control_power_limit =
        constexpr double supercap_voltage_control_line = 12.5; // = supercap
        constexpr double supercap_voltage_base_line = 12.0;    // = referee
        power_limit = referee_limit_
                    + (power_limit - referee_limit_)
                          * std::clamp(
                              (*supercap_voltage_ - supercap_voltage_base_line)
                                  / (supercap_voltage_control_line - supercap_voltage_base_line),
                              0.0, 1.0);

        // A monitored capacitor only contributes its voltage-qualified boost to the buffer.
        chassis_power_limit_expected_ = supercap_online_.ready() ? power_limit : requested_limit;

        // Maximum excess power when virtual buffer energy is full.
        constexpr double excess_power_limit = 15;

        power_limit += excess_power_limit;
        power_limit *= virtual_buffer_energy_ / virtual_buffer_energy_limit_;

        *chassis_control_power_limit_ = power_limit;
        *control_power_limit_ = power_limit;
    }

    void update_ui() {
        chassis_power_ui_.set_value(static_cast<int32_t>(std::round(*chassis_power_)));
        chassis_control_power_limit_ui_.set_value(
            static_cast<int32_t>(std::round(*chassis_control_power_limit_)));
    }

    static constexpr double inf_ = std::numeric_limits<double>::infinity();

    InputInterface<rmcs_msgs::ChassisMode> mode_;

    InputInterface<rmcs_msgs::Switch> switch_right_;
    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<rmcs_msgs::Keyboard> keyboard_;
    InputInterface<double> rotary_knob_;

    InputInterface<double> chassis_power_;
    static constexpr double virtual_buffer_energy_limit_ = 30.0;
    double virtual_buffer_energy_ = virtual_buffer_energy_limit_;

    InputInterface<double> supercap_voltage_;
    InputInterface<bool> supercap_enabled_;
    InputInterface<bool> supercap_online_;
    bool shift_only_;
    InputInterface<bool> navigation_supercap_;

    double referee_limit_ = 0.;
    double unlimited_referee_power_ = inf_;
    InputInterface<double> chassis_power_limit_referee_;
    InputInterface<double> chassis_buffer_energy_referee_;

    bool boost_mode_ = false;
    OutputInterface<double> supercap_charge_power_limit_;
    double chassis_power_limit_expected_ = 0.;
    OutputInterface<double> chassis_control_power_limit_;

    OutputInterface<double> supercap_voltage_control_line_;
    OutputInterface<double> supercap_voltage_base_line_;
    OutputInterface<double> supercap_voltage_dead_line_;
    OutputInterface<double> control_power_limit_;

    ui::Integer chassis_power_ui_{ui::Shape::Color::WHITE, 15, 2, ui::x_center, 100, 0};
    ui::Integer chassis_control_power_limit_ui_{
        ui::Shape::Color::WHITE, 15, 2, ui::x_center, 150, 0};
};

} // namespace rmcs_core::controller::chassis

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::chassis::ChassisPowerController, rmcs_executor::Component)
