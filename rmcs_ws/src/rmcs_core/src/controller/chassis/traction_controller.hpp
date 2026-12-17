#pragma once

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

#include "controller/chassis/slip_observer.hpp"

namespace rmcs_core::controller::chassis {

class TractionController {
public:
    struct Config {
        double rotation_slip_enter = 0.15;    // Diagonal mean wheel speed error, m/s
        double rotation_slip_exit = 0.06;
        double translation_slip_enter = 0.12; // Change in translation slip over the window, m/s
        double translation_slip_exit = 0.05;
        double confirm_time_ms = 15.0;
        double recovery_time_ms = 100.0;
        double min_traction_ratio = 0.3;
        double decrease_rate = 15.0;
        double recovery_rate = 1.5;
    };

    explicit TractionController(const Config& config)
        : config_(config) {
        if (!(0.0 <= config.rotation_slip_exit
              && config.rotation_slip_exit < config.rotation_slip_enter)
            || !(
                0.0 <= config.translation_slip_exit
                && config.translation_slip_exit < config.translation_slip_enter)
            || !(config.confirm_time_ms > 0 && config.recovery_time_ms >= 0)
            || !(config.min_traction_ratio > 0 && config.min_traction_ratio <= 1)
            || !(config.decrease_rate > 0 && config.recovery_rate > 0)
            || !std::isfinite(
                config.rotation_slip_enter + config.translation_slip_enter + config.confirm_time_ms
                + config.recovery_time_ms + config.decrease_rate + config.recovery_rate))
            throw std::invalid_argument("Invalid omni wheel traction parameters");
    }

    void reset() {
        ratio_.setOnes();
        states_ = {};
    }

    Eigen::Vector4d update(const SlipObserver::Result& slip, const Eigen::Vector4d& torque) {
        if (!slip.gyro_valid || !torque.allFinite()) {
            reset();
            return ratio_;
        }
        if (slip.dt <= 0.0)
            return ratio_;

        // Project the short-window innovation onto each driven direction. When the window
        // is not ready, the gyro alone can distinguish only the two diagonals.
        const double x = slip.translation_valid ? slip.translation.x() : 0.0;
        const double y = slip.translation_valid ? slip.translation.y() : 0.0;
        const Eigen::Vector4d projected =
            Eigen::Vector4d{x - y, x + y, -x + y, -x - y} / std::numbers::sqrt2;
        const double translation_speed = std::hypot(x, y);
        for (int i = 0; i < 4; ++i) {
            const double diagonal = slip.diagonal[i % 2];
            const double u = diagonal + projected[i];
            const bool driving_slip = torque[i] * u > 0.0;
            // A diagonal average and a translation estimate can cancel at the other wheel.
            const auto exceeds = [&](double rotation, double translation) {
                return (std::abs(diagonal) > rotation || translation_speed > translation)
                    && std::abs(u) > std::min(rotation, translation / std::numbers::sqrt2);
            };
            auto& state = states_[i];
            const bool high = driving_slip
                           && exceeds(config_.rotation_slip_enter, config_.translation_slip_enter);
            const bool low = !driving_slip
                          || !exceeds(config_.rotation_slip_exit, config_.translation_slip_exit);
            if (!state.slipping) {
                state.confirm_ms = high ? state.confirm_ms + slip.dt * 1000 : 0.0;
                if (state.confirm_ms >= config_.confirm_time_ms)
                    state.slipping = true;
            }
            if (low) {
                state.slipping = false;
                state.confirm_ms = 0.0;
                state.stable_ms += slip.dt * 1000;
            } else {
                state.stable_ms = 0.0;
            }
            if (state.slipping)
                ratio_[i] = std::max(
                    config_.min_traction_ratio, ratio_[i] - config_.decrease_rate * slip.dt);
            else if (state.stable_ms >= config_.recovery_time_ms)
                ratio_[i] = std::min(1.0, ratio_[i] + config_.recovery_rate * slip.dt);
        }
        return ratio_;
    }

private:
    struct State {
        double confirm_ms = 0.0;
        double stable_ms = 0.0;
        bool slipping = false;
    };

    const Config config_;
    std::array<State, 4> states_{};
    Eigen::Vector4d ratio_ = Eigen::Vector4d::Ones();
};

} // namespace rmcs_core::controller::chassis
