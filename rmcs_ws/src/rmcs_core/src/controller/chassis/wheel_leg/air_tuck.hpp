#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>

#include "jump.hpp"

namespace rmcs_core::controller::chassis::wheel_leg {

class AirTuck {
public:
    struct Config {
        bool enabled = false;
        double fraction = 1.;
        double pitch_gain = 1.20;
        double pitch_rate_gain_s = .032;
        double pitch_limit_rad = .14;
    };

    enum class Exit { kNone, kComplete, kLoad, kInvalid, kTimeout, kRecovery, kReadiness };
    struct Trace {
        int phase = 0;
        Exit exit = Exit::kNone;
        bool confirmed = false;
        double unload_start = 0., confirmed_at = 0., air_elapsed = 0., flight_estimate = 0.,
               remaining = 0., entry = 0., tuck_weight = 0., release_progress = 0.,
               pitch_correction = 0.;
        std::array<double, 2> spring_torque{}, brake_torque{}, limit_guard{};
    };

    Trace trace() const {
        auto t = state_.trace;
        t.confirmed = state_.confirmed;
        t.confirmed_at = state_.confirmed_at;
        t.unload_start = state_.start.value_or(0.);
        t.flight_estimate = state_.flight;
        if (state_.start && state_.last) {
            t.air_elapsed = *state_.last - *state_.start;
            t.remaining = std::max(0., state_.flight - t.air_elapsed);
        }
        // Idle, push, unload candidate, entry, hold, release, stopped.
        if (state_.done)
            t.phase = 6;
        else if (state_.confirmed)
            t.phase = state_.release > 0. ? 5 : t.entry < 1. ? 3 : 4;
        else
            t.phase = state_.start ? 2 : state_.push ? 1 : 0;
        return t;
    }

    explicit AirTuck(Config config)
        : config_(config) {
        if (!(config.fraction > 0. && config.fraction <= 1. && config.pitch_gain >= 0.
              && config.pitch_gain <= 2. && config.pitch_rate_gain_s >= 0.
              && config.pitch_rate_gain_s <= .1 && config.pitch_limit_rad >= 0.
              && config.pitch_limit_rad <= .14))
            throw std::invalid_argument("Air tuck fraction or pitch correction outside bounds");
    }

    void reset() { state_ = {}; }

    // Sample at executor rate. A confirmed flight can never re-arm within the same request.
    void observe(
        JumpCommand::Phase phase, double elapsed, const JointVector& q, double force_norm,
        double force_up, bool valid) {
        if (!config_.enabled || state_.done)
            return;
        using Phase = JumpCommand::Phase;
        // Estimate launch speed from request through crouch and push, stopping at unload.
        if ((phase == Phase::kCrouch || phase == Phase::kPush || phase == Phase::kFlight)
            && !state_.start && elapsed >= 0. && valid && std::isfinite(force_up)
            && std::isfinite(elapsed)) {
            if (state_.sample)
                state_.velocity += std::clamp(elapsed - *state_.sample, 0., .010)
                                 * (std::clamp(force_up, 0., 40.) - 9.81);
            state_.sample = elapsed;
        }
        if (phase == Phase::kIdle || phase == Phase::kCrouch) {
            if (state_.last)
                stop(Exit::kInvalid);
            return;
        }
        if (phase == Phase::kRecover || !valid || !std::isfinite(elapsed)
            || !std::isfinite(force_norm) || !std::isfinite(force_up) || force_norm <= 0.
            || (state_.last && (elapsed < *state_.last || elapsed - *state_.last > .010 + 1e-6))) {
            stop(phase == Phase::kRecover ? Exit::kRecovery : Exit::kInvalid);
            return;
        }
        const double dt = state_.last ? elapsed - *state_.last : 0.;
        state_.last = elapsed;
        if (force_norm != state_.last_force) {
            state_.last_force = force_norm;
            state_.changed_at = elapsed;
        }
        // The IMU interface holds its last sample and uses zero for missing acceleration.
        if (elapsed - state_.changed_at > .010 + 1e-6) {
            stop(Exit::kInvalid);
            return;
        }
        if (state_.confirmed) {
            const double air = elapsed - *state_.start;
            if (force_up < 8.)
                state_.loaded.reset();
            else if (!state_.loaded)
                state_.loaded = elapsed;
            // Planned handoff is independent of contact. Reject brief extension transients.
            if (air >= release_end() - kTimeTolerance)
                stop(Exit::kComplete);
            else if (
                force_up >= 18.
                || (state_.loaded && elapsed - *state_.loaded >= .020 - kTimeTolerance))
                stop(Exit::kLoad);
            return;
        }
        state_.loaded_push = phase == Phase::kPush && force_up > 12.;
        if (state_.loaded_push)
            state_.push = elapsed;
        // Freeze the launch estimate on the first plausible unload, before vibration settles.
        const bool extended = q[1] - q[0] > 1. && q[2] - q[3] > 1.;
        if (!state_.start) {
            if (!state_.push || elapsed - *state_.push > .12 || elapsed > .65 || force_up >= 5.
                || !extended)
                return;
            state_.start = elapsed;
            state_.flight = std::clamp(2. * state_.velocity / 9.81, .22, .46);
            return;
        }
        const double air = elapsed - *state_.start;
        if (air > .095) {
            stop(Exit::kTimeout);
            return;
        }
        // Count low support time, deduct reloading, and wait for the impact transient to settle.
        if (force_up < 6. && force_norm < 30.)
            state_.credit += dt;
        else if (force_up >= 8.)
            state_.credit = std::max(0., state_.credit - dt);
        if (force_norm > 16. || (std::abs(force_up) > 6. && force_norm >= 9.))
            state_.quiet_since.reset();
        else if (!state_.quiet_since)
            state_.quiet_since = elapsed;
        const double settle = std::clamp(.025 + (state_.flight - .38) * .40, .025, .050);
        if (state_.credit >= .020 - kTimeTolerance && air >= settle - kTimeTolerance
            && state_.quiet_since && elapsed - *state_.quiet_since >= .005 - kTimeTolerance
            && force_up < 6. && extended) {
            state_.confirmed = true;
            state_.confirmed_at = elapsed;
        }
    }

    // Work in model coordinates after winding selection. Common rotation preserves leg length.
    void apply(
        LegVector& legs, const JointVector& q, const JointVector& dq, double gravity_x,
        double pitch_rate, double vx) {
        if (!config_.enabled || state_.done)
            return;
        if (!state_.confirmed) {
            // Limit pitch momentum before unload without changing the leg length target.
            if (state_.loaded_push && !state_.start) {
                const double trim =
                    std::clamp(-.54 * gravity_x, -.048, .048) * smooth(1.5 - std::abs(vx));
                legs[0] += trim;
                legs[1] += trim;
                legs[2] -= trim;
                legs[3] -= trim;
            }
            return;
        }
        const double air = *state_.last - *state_.start;
        const double remaining = state_.flight - air;
        const double rate = std::min(1., std::abs(pitch_rate) / 2.);
        const double duration = .110 + .025 * rate;
        const double dt = state_.applied > 0. ? std::max(0., air - state_.applied) : 0.;
        state_.applied = air;
        // Start earlier at high pitch rates. Never re-tuck during release.
        auto& progress = state_.release;
        if (progress > 0. || remaining <= .060 + duration || air >= .250 - duration)
            progress = std::min(1., progress + dt / duration);
        progress = std::max(progress, 1. - std::max(0., release_end() - air) / .080);
        const double ramp = std::clamp(.090 - (state_.confirmed_at - *state_.start), .030, .045);
        auto& trace = state_.trace;
        trace.entry = smooth((*state_.last - state_.confirmed_at) / ramp);
        trace.release_progress = progress;
        const double weight = trace.entry * (1. - smooth(progress));
        trace.tuck_weight = weight;
        const double reserve = smooth((release_end() - air) / .055);
        const double speed_limit = 8. - 2. * rate + 4. * (1. - reserve);
        const double pitch_end = std::clamp(state_.flight - .095, .160, .250);
        const double pitch =
            std::clamp(
                config_.pitch_gain * gravity_x + config_.pitch_rate_gain_s * pitch_rate,
                -config_.pitch_limit_rad, config_.pitch_limit_rad)
            * trace.entry * std::clamp((pitch_end - air) / .060, 0., 1.);
        trace.pitch_correction = pitch;
        for (int side = 0; side < 2; ++side) {
            const int hip = 2 * side, knee = hip + 1;
            const double sign = side == 0 ? 1. : -1.;
            const double delta = sign * (legs[knee] - legs[hip]);
            const double measured = sign * (q[knee] - q[hip]);
            const double speed = sign * (dq[knee] - dq[hip]);
            // Project inward motion 8 ms ahead, then fade bias and feedforward near the stop.
            const double margin =
                measured - kMechanicalBounds[side][0] + .008 * std::min(0., speed);
            const double guard = smooth((margin - .030) / .080);
            const double brake =
                progress > 0. ? std::clamp(.65 * (speed - speed_limit), 0., 5.) * reserve : 0.;
            trace.limit_guard[side] = guard;
            state_.assist[side] = {guard, weight, brake * trace.entry};
            const double retract = .5 * config_.fraction
                                 * std::max(0., delta - kMechanicalBounds[side][0] + .10 * guard)
                                 * weight;
            legs[hip] += sign * (pitch + retract);
            legs[knee] += sign * (pitch - retract);
        }
    }

    LegVector spring_torque(
        const LegVector& q, const LegVector& target, const LegVector& pd, bool flight) {
        // Keep the original policy path when the experimental controller is disabled.
        if (!config_.enabled)
            return tuck_torque(q, target, pd, flight);
        if (!state_.confirmed || state_.done)
            return {};
        auto extra = tuck_torque(q, target, pd, true);
        for (int side = 0; side < 2; ++side) {
            const int hip = 2 * side;
            const double sign = side == 0 ? 1. : -1.;
            const auto& a = state_.assist[side];
            const double feed = sign * extra[hip] * a.weight;
            const double factor = config_.fraction * a.guard;
            auto& trace = state_.trace;
            trace.spring_torque[side] = factor * feed;
            trace.brake_torque[side] = factor * std::min(jump_policy::kTuckCap - feed, a.brake);
            extra[hip] = sign * (trace.spring_torque[side] + trace.brake_torque[side]);
            extra[hip + 1] = -extra[hip];
        }
        return extra;
    }

private:
    void stop(Exit reason) {
        state_.done = true;
        state_.trace = {};
        state_.trace.exit = reason;
        state_.trace.release_progress = state_.release;
    }

    static double smooth(double value) {
        const double x = std::clamp(value, 0., 1.);
        return x * x * (3. - 2. * x);
    }

    struct Assist {
        double guard, weight, brake;
    };

    // Leave 60 ms before estimated touchdown, with a hard 250 ms assist limit.
    double release_end() const { return std::min(.250, state_.flight - .060); }

    static constexpr double kTimeTolerance = 1e-8;
    struct State {
        Trace trace;
        std::optional<double> quiet_since;
        double confirmed_at = 0., credit = 0.;
        std::array<Assist, 2> assist{};
        std::optional<double> last, push, start, loaded, sample;
        double velocity = 0., flight = 0., release = 0., applied = 0.;
        double last_force = 0., changed_at = 0.;
        bool loaded_push = false, confirmed = false, done = false;
    };
    Config config_;
    State state_;
};

} // namespace rmcs_core::controller::chassis::wheel_leg
