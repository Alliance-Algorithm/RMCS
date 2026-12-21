#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <rmcs_utility/tick_timer.hpp>

namespace rmcs_core::controller::chassis::adjustable {

class ClimberController {
public:
    static constexpr double nan_ = std::numeric_limits<double>::quiet_NaN();

    enum class State {
        IDLE,
        LIFT,
        APPROACHING,
        PRE_CLIMBING,
        SLAVE_COLLAPSE,
        MASTER_COLLAPSE,
        HOLD,
    };

    /// Soft limits of one leg group, output-shaft angle [rad].
    struct Group {
        double retracted_angle = 0.0;  // lower soft limit (leg fully retracted)
        double extended_angle = 0.0;   // upper soft limit (leg fully extended, body highest)
        double lead = 0.0;             // leg travel per output-shaft radian [m/rad], > 0
    };

    struct Config {
        Group front_master;            // master [0] LF, [3] RF
        Group back_master;             // master [1] LB, [2] RB
        Group slave;                   // slave [0] left, [1] right
        double step_height = 0.0;      // [m]
        unsigned int hold_ticks = 500; // HOLD duration before IDLE (update ticks)
    };

    struct Input {
        bool advance = false;          // manual "next stage" flag, rising-edge triggered
    };

    /// NaN = no command. Order matches /chassis/lift/master_{lf,lb,rb,rf} and slave_{left,right}.
    struct Output {
        std::array<double, 4> master_target_angle{nan_, nan_, nan_, nan_};
        std::array<double, 2> slave_target_angle{nan_, nan_};
    };

    explicit ClimberController(const Config& config)
        : config_(config)
        , front_retracted_(retracted_target(config.front_master, config.step_height))
        , back_retracted_(retracted_target(config.back_master, config.step_height))
        , slave_retracted_(retracted_target(config.slave, config.step_height)) {}

    void reset() { state_ = State::IDLE; } // keeps last_advance_ so edges stay consistent

    void abort() { reset(); }

    void start() {
        reset();
        enter_state(State::LIFT);
    }

    Output update(const Input& input) {
        const bool advance = input.advance && !last_advance_;
        last_advance_ = input.advance;

        // Transition first, then generate targets for the new state in this same update.
        if (advance) {
            switch (state_) {
            case State::LIFT: enter_state(State::APPROACHING); break;
            case State::APPROACHING: enter_state(State::PRE_CLIMBING); break;
            case State::PRE_CLIMBING: enter_state(State::SLAVE_COLLAPSE); break;
            case State::SLAVE_COLLAPSE: enter_state(State::MASTER_COLLAPSE); break;
            case State::MASTER_COLLAPSE: enter_state(State::HOLD); break;
            default: break;
            }
        }

        switch (state_) {
        case State::IDLE: return {};
        case State::LIFT: return make_output(false, false, false);
        case State::APPROACHING:
            // TODO: replace manual advance with a step-proximity sensor.
            return make_output(false, false, false);
        case State::PRE_CLIMBING: return make_output(true, false, false);
        case State::SLAVE_COLLAPSE: return make_output(true, true, false);
        case State::MASTER_COLLAPSE: return make_output(true, true, true);
        case State::HOLD: return update_hold();
        }
        return {};
    }

    bool active() const { return state_ != State::IDLE; }

    State state() const { return state_; }

    const char* state_str() const { return state_to_string(state_); }

private:
    static const char* state_to_string(State state) {
        switch (state) {
        case State::IDLE: return "IDLE";
        case State::LIFT: return "LIFT";
        case State::APPROACHING: return "APPROACHING";
        case State::PRE_CLIMBING: return "PRE_CLIMBING";
        case State::SLAVE_COLLAPSE: return "SLAVE_COLLAPSE";
        case State::MASTER_COLLAPSE: return "MASTER_COLLAPSE";
        case State::HOLD: return "HOLD";
        }
        return "UNKNOWN";
    }

    // Extended angle moved toward the retracted limit by step_height, clamped to the limits.
    // Works whichever way the angle increases. Invalid lead -> fully retracted.
    static double retracted_target(const Group& group, double step_height) {
        if (!(group.lead > 0.0) || !std::isfinite(step_height))
            return group.retracted_angle;

        const double dir = group.extended_angle >= group.retracted_angle ? 1.0 : -1.0;
        const double target = group.extended_angle - dir * step_height / group.lead;
        return std::clamp(
            target, std::min(group.retracted_angle, group.extended_angle),
            std::max(group.retracted_angle, group.extended_angle));
    }

    void enter_state(State state) {
        state_ = state;
        if (state == State::HOLD)
            hold_timer_.reset(config_.hold_ticks);
    }

    Output make_output(bool front_retracted, bool slave_retracted, bool back_retracted) const {
        const double front =
            front_retracted ? front_retracted_ : config_.front_master.extended_angle;
        const double back = back_retracted ? back_retracted_ : config_.back_master.extended_angle;
        const double slave = slave_retracted ? slave_retracted_ : config_.slave.extended_angle;

        Output output;
        output.master_target_angle = {front, back, back, front}; // LF, LB, RB, RF
        output.slave_target_angle = {slave, slave};
        return output;
    }

    // Hold the final angles for hold_ticks updates, then clear outputs.
    Output update_hold() {
        if (hold_timer_.tick()) {
            reset();
            return {};
        }
        return make_output(true, true, true);
    }

    Config config_;
    double front_retracted_;
    double back_retracted_;
    double slave_retracted_;

    State state_ = State::IDLE;
    bool last_advance_ = false;
    rmcs_utility::TickTimer hold_timer_;
};

} // namespace rmcs_core::controller::chassis::adjustable
