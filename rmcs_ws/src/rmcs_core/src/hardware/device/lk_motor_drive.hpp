#pragma once

#include <chrono>
#include <cstdint>

namespace rmcs_core::hardware::device {

class LkMotorDriveScheduler {
public:
    using Clock = std::chrono::steady_clock;

    enum class Action { kNone, kClearError, kEnable, kDisable, kTorque, kErrorPoll };
    enum class Phase { kDisabled, kClearing, kEnabling, kActive };

    /// @brief Latest status 1 reply of the motor (0x9A poll / 0x9B echo).
    struct Feedback {
        bool valid = false;
        std::uint8_t motor_state = 0x10;
        std::uint8_t error_state = 0;
        Clock::time_point received_at{};
    };

    /// @brief Advance one command cycle (the board loop runs at 1 kHz).
    Action next(bool requested, const Feedback& feedback, Clock::time_point now) noexcept {
        if (!requested) {
            phase_ = Phase::kDisabled;
            phase_started_ = now;
            next_frame_ = now;
            next_poll_ = now;
            clear_confirmed_ = false;
            saw_status_ = false;
            enable_timed_out_ = false;
            last_feedback_ = {};
            return Action::kDisable;
        }
        if (feedback.valid && feedback.received_at > last_feedback_)
            last_feedback_ = feedback.received_at;

        if (phase_ == Phase::kDisabled) {
            enter_(Phase::kClearing, now);
            clear_confirmed_ = false;
            saw_status_ = false;
        }

        if (phase_ == Phase::kClearing) {
            const bool replied = feedback.valid && feedback.received_at >= phase_started_;
            saw_status_ = saw_status_ || replied;
            if (replied && feedback.error_state == 0) {
                clear_confirmed_ = true;
                start_enabling_(now);
            } else if (
                now - phase_started_ >= kClearTimeout
                && (!saw_status_ || (replied && feedback.error_state == 0x80))) {
                // An idle input timeout may persist until torque commands start.
                // Do not let it prevent startup; other reported faults still block it.
                start_enabling_(now);
            } else {
                if (now < next_frame_)
                    return Action::kNone;
                next_frame_ = now + kFrameInterval;
                return Action::kClearError;
            }
        }

        if (phase_ == Phase::kEnabling) {
            if (enable_timed_out_)
                return Action::kDisable;
            if (feedback.valid && feedback.received_at >= phase_started_
                && feedback.error_state == 0 && feedback.motor_state == kMotorStateRunning) {
                enter_(Phase::kActive, now);
                next_poll_ = now + kPollInterval;
            } else if (now - phase_started_ >= kEnableTimeout) {
                // Never enter kActive without a fresh running confirmation.
                enable_timed_out_ = true;
                return Action::kDisable;
            } else if (now >= next_frame_) {
                next_frame_ = now + kFrameInterval;
                return Action::kEnable;
            } else if (now >= next_poll_) {
                next_poll_ = now + kEnablePollInterval;
                return Action::kErrorPoll;
            } else {
                return Action::kNone;
            }
        }

        // Phase::kActive
        // Status 1 is polled every 100 ms. Stop torque if replies stop arriving.
        if (last_feedback_ == Clock::time_point{} || now - last_feedback_ > kFeedbackTimeout) {
            if (now - last_rearm_ < kRearmCooldown)
                return Action::kDisable;
            last_rearm_ = now;
            ++rearm_count_;
            enter_(Phase::kClearing, now);
            clear_confirmed_ = false;
            saw_status_ = false;
            return Action::kClearError;
        }
        // Ignore status cached during clearing/enabling. Start torque streaming first,
        // then evaluate replies received in the active phase.
        if (feedback.valid && feedback.received_at > phase_started_ && feedback.error_state != 0) {
            if (now - last_rearm_ < kRearmCooldown)
                return Action::kDisable;
            last_rearm_ = now;
            ++rearm_count_;
            enter_(Phase::kClearing, now);
            clear_confirmed_ = false;
            saw_status_ = false;
            return Action::kClearError;
        }
        if (now >= next_poll_) {
            next_poll_ = now + kPollInterval;
            return Action::kErrorPoll;
        }
        return Action::kTorque;
    }

    Phase phase() const noexcept { return phase_; }

    static const char* phase_name(Phase phase) noexcept {
        switch (phase) {
        case Phase::kDisabled: return "disabled";
        case Phase::kClearing: return "clearing";
        case Phase::kEnabling: return "enabling";
        case Phase::kActive: return "active";
        }
        return "unknown";
    }
    const char* phase_name() const noexcept { return phase_name(phase_); }

private:
    void enter_(Phase phase, Clock::time_point now) noexcept {
        phase_ = phase;
        phase_started_ = now;
        next_frame_ = now;
    }

    void start_enabling_(Clock::time_point now) noexcept {
        enter_(Phase::kEnabling, now);
        enable_timed_out_ = false;
        next_poll_ = now + kEnablePollInterval;
    }

    static constexpr std::uint8_t kMotorStateRunning = 0x00;
    static constexpr auto kFrameInterval = std::chrono::milliseconds{10};
    static constexpr auto kClearTimeout = std::chrono::milliseconds{300};
    static constexpr auto kEnableTimeout = std::chrono::milliseconds{300};
    static constexpr auto kEnablePollInterval = std::chrono::milliseconds{20};
    static constexpr auto kPollInterval = std::chrono::milliseconds{100};
    // Must exceed the 100 ms status-1 poll interval; three missed polls stop torque.
    static constexpr auto kFeedbackTimeout = std::chrono::milliseconds{300};
    static constexpr auto kRearmCooldown = std::chrono::milliseconds{500};

    Phase phase_ = Phase::kDisabled;
    Clock::time_point phase_started_{};
    Clock::time_point next_frame_{};
    Clock::time_point next_poll_{};
    Clock::time_point last_rearm_{};
    Clock::time_point last_feedback_{};
    unsigned rearm_count_ = 0;
    bool clear_confirmed_ = false;
    bool saw_status_ = false;
    bool enable_timed_out_ = false;
};

} // namespace rmcs_core::hardware::device
