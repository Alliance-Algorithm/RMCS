#pragma once

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <stdexcept>

namespace rmcs_core::controller::chassis::adjustable {

// 所有四元素数组均按硬件接口 LF、LB、RB、RF 排列。角度单位为输出轴 rad。
class ClimberController {
    static constexpr double nan_ = std::numeric_limits<double>::quiet_NaN();

    using Angles = std::array<double, 4>;
    using Clock = std::chrono::steady_clock;
    static constexpr Angles no_targets{nan_, nan_, nan_, nan_};

public:
    enum class State {
        DISABLED,
        HOMING,
        NORMAL_DRIVE,
        PREPARE_LIFT,
        RAISE_CHASSIS,
        RAISE_FRONT_WHEELS,
        RETRACT_ALL,
    };

    struct Config {
        Angles down_directions{}; // 伸出方向为 +1 或 -1，0 禁用该轴
        double max_extension_angle = 0.0;
        double homing_step = 0.3;
        double stall_speed = 0.05; // rad/s
        double stall_torque = 8.0; // N·m
        double stall_time = 0.2; // s
        double position_tolerance = 0.3;
    };

    struct Input {
        Angles angle{};
        Angles velocity{};
        Angles torque{};

        std::array<bool, 4> feedback_valid{};
        std::array<bool, 4> zero_applied{}; // 硬件在清零成功后持续置位
    };

    struct Output {
        Angles target_angle = no_targets;

        std::array<bool, 4> zero_request{};
        std::array<double, 2> slave_target_angle{nan_, nan_};

        bool homing_complete = false;
    };

    //初始化检查
    explicit ClimberController(const Config& config)
        : config_(config) {
        for (double direction : config_.down_directions) {
            if (direction != -1.0 && direction != 0.0 && direction != 1.0)
                throw std::invalid_argument("Invalid lift direction");
            if (direction != 0.0)
                enabled_ = true;
        }
        const auto positive = [](double value) { return std::isfinite(value) && value > 0.0; };
        if (enabled_ && (!positive(config_.max_extension_angle) || !positive(config_.homing_step)
                         || !positive(config_.stall_speed) || !positive(config_.stall_torque)
                         || !positive(config_.stall_time) || !positive(config_.position_tolerance)))
            throw std::invalid_argument("Invalid lift travel or homing parameters");
    }

    void reset() { set_state(State::DISABLED); }

    void set_state(State state) {
        if (state_ == state)
            return;
        // 同一档位每周期都会重复下发，只有切换升降动作才解除保护。
        hold_targets_.reset();
        state_ = state;
        last_targets_ = no_targets;
        blocked_since_ = {};
        if (state == State::DISABLED)
            waiting_for_zero_ = {false, false, false, false};
    }

    // 同一档位每拍调用都可以，已开始的自动流程继续执行。
    void start_climb() {
        if (state_ != State::PREPARE_LIFT && state_ != State::RAISE_CHASSIS)
            set_state(State::PREPARE_LIFT);
    }

    bool enabled() const { return enabled_; }
    bool homed() const { return homed_; }

    State state() const {
        if (!enabled_ || state_ == State::DISABLED)
            return State::DISABLED;
        return homed_ ? state_ : State::HOMING;
    }

    const char* state_str() const {
        switch (state()) {
        case State::DISABLED: return "DISABLED";
        case State::HOMING: return "HOMING";
        case State::NORMAL_DRIVE: return "NORMAL_DRIVE";
        case State::PREPARE_LIFT: return "PREPARE_LIFT";
        case State::RAISE_CHASSIS: return "RAISE_CHASSIS";
        case State::RAISE_FRONT_WHEELS: return "RAISE_FRONT_WHEELS";
        case State::RETRACT_ALL: return "RETRACT_ALL";
        }
        return "UNKNOWN";
    }

    Output update(const Input& input, Clock::time_point now = Clock::now()) {
        Output output;
        output.homing_complete = homed_;
        if (state() == State::DISABLED || !feedback_valid(input)) {
            last_targets_ = no_targets;
            blocked_since_ = {};
            return output;
        }

        if (!homed_) {
            update_homing(input, output, now);
            output.homing_complete = homed_;
            return output;
        }

        update_stall_protection(input, now);
        if (hold_targets_) {
            output.target_angle = *hold_targets_;
            last_targets_ = output.target_angle;
            return output;
        }

        // 仅用当前阶段上一拍发出的目标判断到位。切换阶段后先下发一次新目标。
        if (state_ == State::PREPARE_LIFT && targets_reached(input))
            set_state(State::RAISE_CHASSIS);

        output.target_angle = target_angles();
        last_targets_ = output.target_angle;
        return output;
    }

private:
    bool feedback_valid(const Input& input) const {
        for (std::size_t i = 0; i < last_targets_.size(); ++i) {
            if (config_.down_directions[i] == 0.0)
                continue;
            if (!input.feedback_valid[i] || !std::isfinite(input.angle[i])
                || !std::isfinite(input.velocity[i]) || !std::isfinite(input.torque[i]))
                return false;
        }
        return true;
    }

    bool is_stalled(std::size_t i, const Input& input, Clock::time_point now) {
        auto& since = blocked_since_[i];
        if (std::abs(input.velocity[i]) >= config_.stall_speed
            || std::abs(input.torque[i]) < config_.stall_torque) {
            since.reset();
            return false;
        }
        if (!since)
            since = now;
        return now - *since >= std::chrono::duration<double>{config_.stall_time};
    }

    void update_homing(const Input& input, Output& output, Clock::time_point now) {
        bool all_homed = true;
        for (std::size_t i = 0; i < last_targets_.size(); ++i) {
            const double direction = config_.down_directions[i];
            if (direction == 0.0 || input.zero_applied[i])
                continue;

            all_homed = false;
            if (waiting_for_zero_[i])
                continue;

            // 找零没有已知目标位置，发出收缩指令后直接检测持续堵转。
            if (std::isfinite(last_targets_[i]) && is_stalled(i, input, now)) {
                output.zero_request[i] = true;
                waiting_for_zero_[i] = true;
                blocked_since_[i].reset();
            } else {
                output.target_angle[i] = input.angle[i] - direction * config_.homing_step;
            }
        }
        last_targets_ = output.target_angle;
        homed_ = all_homed;
    }

    void update_stall_protection(const Input& input, Clock::time_point now) {
        // 首次堵转时固定其余轴的位置，后续只更新新堵转的轴。
        Angles targets = hold_targets_.value_or(input.angle);
        bool blocked = false;
        for (std::size_t i = 0; i < last_targets_.size(); ++i) {
            if (!std::isfinite(last_targets_[i])) {
                targets[i] = nan_;
                continue;
            }

            // 已到位的电机可能在承重，静止时有力矩是正常的。
            if (std::abs(input.angle[i] - last_targets_[i]) <= config_.position_tolerance) {
                blocked_since_[i].reset();
            } else if (is_stalled(i, input, now)) {
                targets[i] = nan_;
                blocked = true;
                blocked_since_[i].reset();
            }
        }
        if (blocked) {
            if (!hold_targets_)
                blocked_since_ = {};
            hold_targets_ = targets;
        }
    }

    bool targets_reached(const Input& input) const {
        for (std::size_t i = 0; i < last_targets_.size(); ++i) {
            if (config_.down_directions[i] == 0.0)
                continue;
            if (!std::isfinite(last_targets_[i])
                || std::abs(input.angle[i] - last_targets_[i]) > config_.position_tolerance)
                return false;
        }
        return true;
    }

    Angles target_angles() const {
        // 伸出比例：0 全缩，1 全伸。RAISE_CHASSIS 保持抬升姿态，等待外部切换。
        std::array<double, 4> ratios{};
        switch (state_) {
        case State::NORMAL_DRIVE: ratios = {0.2, 0.2, 0.2, 0.2}; break;
        case State::PREPARE_LIFT: ratios = {0.0, 0.0, 0.75, 0.75}; break;
        case State::RAISE_CHASSIS: ratios = {0.75, 0.25, 0.75, 0.0}; break;
        case State::RAISE_FRONT_WHEELS: ratios = {0.0, 1.0, 0.0, 0.0}; break;
        case State::RETRACT_ALL: ratios = {0.0, 0.0, 0.0, 0.0}; break;
        case State::DISABLED:
        case State::HOMING: return no_targets;
        }

        Angles targets = no_targets;
        for (std::size_t i = 0; i < targets.size(); ++i) {
            const double direction = config_.down_directions[i];
            if (direction != 0.0)
                targets[i] = direction * config_.max_extension_angle * ratios[i];
        }
        return targets;
    }

    Config config_;
    State state_ = State::DISABLED;
    bool enabled_ = false;
    bool homed_ = false;
    Angles last_targets_ = no_targets;
    std::optional<Angles> hold_targets_;
    std::array<bool, 4> waiting_for_zero_{};
    std::array<std::optional<Clock::time_point>, 4> blocked_since_{};
};

} // namespace rmcs_core::controller::chassis::adjustable
