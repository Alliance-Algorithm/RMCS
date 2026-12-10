#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <string>

#include <rclcpp/node.hpp>

namespace rmcs_core::controller::smc {

class SmcCalculator {
public:
    SmcCalculator() { reset(); }

    SmcCalculator(
        double inertia, double damping, double slide_gain, double reach_gain,
        double switch_gain, double boundary_layer)
        : inertia(inertia)
        , damping(damping)
        , slide_gain(slide_gain)
        , reach_gain(reach_gain)
        , switch_gain(switch_gain)
        , boundary_layer(boundary_layer) {
        reset();
    }

    virtual ~SmcCalculator() = default;

    void reset() {
        sliding_surface_ = nan;
        control_torque_ = nan;
    }

    double sliding_surface() const { return sliding_surface_; }
    double control_torque() const { return control_torque_; }

    // 本质数值计算器，高级一点的控制逻辑在调用它的组件里面实现，解耦干净、减少接口
    double update(
        double angle_error, double velocity, double target_velocity = 0.0,
        double target_accel = 0.0) {
        if (!all_finite(
                angle_error, velocity, target_velocity, target_accel, inertia, damping,
                slide_gain, reach_gain, switch_gain, boundary_layer)
            || boundary_layer <= 0.0) {
            sliding_surface_ = nan;
            control_torque_ = nan;
            return nan;
        }

        const double velocity_error = target_velocity - velocity;
        sliding_surface_ = slide_gain * angle_error + velocity_error;

        const double torque =
            inertia * (slide_gain * velocity_error + target_accel)
            + damping * velocity
            + inertia
                  * (switch_gain * std::tanh(sliding_surface_ / boundary_layer)
                     + reach_gain * sliding_surface_);

        control_torque_ = std::clamp(torque, output_min, output_max);
        return control_torque_;
    }

    double inertia = 0.0;
    double damping = 0.0;
    double slide_gain = 0.0;
    double reach_gain = 0.0;
    double switch_gain = 0.0;
    double boundary_layer = 1.0;

    double output_min = -inf;
    double output_max = inf;

private:
    static constexpr double inf = std::numeric_limits<double>::infinity();
    static constexpr double nan = std::numeric_limits<double>::quiet_NaN();

    static bool all_finite(auto... values) { return (std::isfinite(values) && ...); }

    double sliding_surface_ = nan;
    double control_torque_ = nan;
};

inline auto make_smc_calculator(
    rclcpp::Node& node, const std::string& prefix,
    std::optional<double> inertia_default = std::nullopt,
    std::optional<double> damping_default = std::nullopt,
    std::optional<double> slide_gain_default = std::nullopt,
    std::optional<double> reach_gain_default = std::nullopt,
    std::optional<double> switch_gain_default = std::nullopt,
    std::optional<double> boundary_layer_default = std::nullopt) {

    const auto parameter_or_default =
        [&node](const std::string& name, std::optional<double> default_value) {
            if (default_value.has_value() && !node.has_parameter(name))
                node.declare_parameter<double>(name, *default_value);
            return node.get_parameter(name).as_double();
        };

    auto calculator = SmcCalculator{
        parameter_or_default(prefix + "inertia", inertia_default),
        parameter_or_default(prefix + "damping", damping_default),
        parameter_or_default(prefix + "slide_gain", slide_gain_default),
        parameter_or_default(prefix + "reach_gain", reach_gain_default),
        parameter_or_default(prefix + "switch_gain", switch_gain_default),
        parameter_or_default(prefix + "boundary_layer", boundary_layer_default),
    };

    node.get_parameter(prefix + "output_min", calculator.output_min);
    node.get_parameter(prefix + "output_max", calculator.output_max);
    return calculator;
}

} // namespace rmcs_core::controller::smc
