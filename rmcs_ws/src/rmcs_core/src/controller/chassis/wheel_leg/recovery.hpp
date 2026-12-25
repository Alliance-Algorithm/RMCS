#pragma once

#include <cstdint>
#include <limits>
#include <numbers>
#include <string_view>

#include <eigen3/Eigen/Core>

#include "joint_coordinates.hpp"

namespace rmcs_core::controller::chassis::wheel_leg {

using JointReferenceRecoveryVector6 = Eigen::Matrix<double, 6, 1>;

enum class JointReferenceRecoveryPhase : std::uint8_t {
    kSelect = 0,
    kFold = 1,
    kPlant = 2,
    kOrbit = 3,
    kThrust = 4,
    kSide = 5,
    kCapture = 6,
    kPrepare = 7,
    kBlend = 8,
    kRl = 9,
    kFailed = 10,
    kSynchronize = 11,
    kRear = 12,
};
enum class JointReferenceRecoveryRoute : std::uint8_t {
    kUpright = 0,
    kPlant = 1,
    kOrbitPositive = 2,
    kOrbitNegative = 3,
    kSide = 4,
};
std::string_view recovery_phase_name(JointReferenceRecoveryPhase phase);

struct JointReferenceRecoveryConfig {
    // Script PREPARE/capture reference; dynamic deployment selects a low fold.
    Eigen::Vector4d nominal = Eigen::Vector4d::Zero();
    Eigen::Vector4d fold = Eigen::Vector4d::Zero();
    Eigen::Vector4d insertion_fold = Eigen::Vector4d::Zero();
    Eigen::Vector4d thrust = Eigen::Vector4d::Zero();
    Eigen::Vector4d support = Eigen::Vector4d::Zero();
    Eigen::Vector4d leg_kp = Eigen::Vector4d::Constant(60.0);
    Eigen::Vector4d leg_kd = Eigen::Vector4d::Constant(2.0);
    Eigen::Vector4d root_axis_signs{1.0, 1.0, -1.0, -1.0};
    Eigen::Vector2d wheel_axis_signs{1.0, -1.0};
    double dt = 0.005;
    // Frozen simulation uses 200 ms; zero selects direct deployment takeover.
    double blend_seconds = 0.2;
    // End any script at the caller's bounded upright capture before stabilization.
    bool dynamic_takeover = false;
    // Synchronize and reverse only for overturned starts; upright recovery stays unchanged.
    bool synchronized_overturn = false;
    double overturn_stall_seconds = 0.8;
    int max_direction_reversals = 2;
    double dynamic_capture_height_min = 0.27;
    double dynamic_capture_height_max = 0.36;
    // Deployment may accept driver commands as soon as the actor owns all axes.
    bool release_motion_on_takeover = false;
    double stable_seconds = 1.0;
    double max_script_seconds = 8.0;
    double prepare_speed_rad_s = 2.0;
    double insert_speed_rad_s = 2.0;
    double push_speed_rad_s = 2.0;
    double orbit_speed_rad_s = 2.0;
    double capture_speed_rad_s = 2.0;
    double side_speed_rad_s = 2.0;
    double side_angle_rad = std::numbers::pi / 2.0;
    double plant_angle_rad = std::numbers::pi / 9.0;
    double orbit_turns = 1.0;
    double handover_height_min = 0.27;
    double handover_height_max = 0.36;
    double handover_tilt_rad = 8.0 * std::numbers::pi / 180.0;
    double handover_gyro_max = 0.75;
    double reroute_tilt_rad = 70.0 * std::numbers::pi / 180.0;
    double reroute_support_lost_seconds = 0.15;
    int max_reroutes = 1;
    bool wheel_balance_enabled = true;
    double pitch_kp_nm_rad = 8.0;
    double pitch_kd_nm_s_rad = 1.5;
    double wheel_damping_nm_s_rad = 0.2;
    double wheel_vel_kp_nm_s_rad = 0.0;
    double wheel_vel_bias_limit_nm = 1.0;
    double prepare_tilt_limit_deg = 55.0;
    double capture_tilt_limit_deg = 85.0;
};

struct JointReferenceRecoveryFeedback {
    JointReferenceRecoveryVector6 q = JointReferenceRecoveryVector6::Zero();
    JointReferenceRecoveryVector6 dq = JointReferenceRecoveryVector6::Zero();
    Eigen::Vector3d gravity{0.0, 0.0, -1.0};
    Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
    double estimated_height = 0.0;
    // Native plausible conditional support; never true simulator contacts.
    bool support = false;
    // Wheel-probe evidence does not require the static standing height.
    bool support_confirmed = false;
    bool body_clear = false;
    // Caller validates the mechanism's upright pose/velocity envelope and sensing.
    bool rl_capture_ready = false;
    Eigen::Vector2d wheel_probe_torque = Eigen::Vector2d::Zero();
};

struct RecoveryCaptureLimits {
    double tilt = 12.0 * std::numbers::pi / 180.0;
    double leg_error = 0.50;
    double leg_velocity = 4.5;
    double wheel_velocity = 15.0;
    double gyro = 2.5;
    double upright_gyro = 2.0;
    double upright_tilt = 10.0 * std::numbers::pi / 180.0;
    double min_height = 0.25;
    double max_height = std::numeric_limits<double>::infinity();
    std::array<double, 2> hinge_min{
        kMechanicalBounds[0][0] - 0.11, kMechanicalBounds[1][0] - 0.11};
    std::array<double, 2> hinge_max{0.90, 0.90};
};

enum RecoveryCaptureBlocker {
    kCaptureSensing = 1 << 0,
    kCaptureTilt = 1 << 1,
    kCaptureGyro = 1 << 2,
    kCaptureWheelVelocity = 1 << 3,
    kCaptureLegVelocity = 1 << 4,
    kCaptureReference = 1 << 5,
    kCaptureHinge = 1 << 6,
    kCaptureSupportingAcceleration = 1 << 7,
    kCaptureHeight = 1 << 8,
    kCaptureOutwardTilt = 1 << 9,
};

JointReferenceRecoveryConfig make_recovery_config();
JointReferenceRecoveryConfig make_recovery_config(const LegVector& leg_kp, const LegVector& leg_kd);
int recovery_capture_blockers(
    const JointReferenceRecoveryFeedback& feedback, const Eigen::Vector3d& acceleration,
    const Eigen::Vector4d& reference, const RecoveryCaptureLimits& limits = {});

struct JointReferenceRecoveryCommand {
    JointReferenceRecoveryVector6 targets = JointReferenceRecoveryVector6::Zero();
    JointReferenceRecoveryVector6 continuous_q = JointReferenceRecoveryVector6::Zero();
    JointReferenceRecoveryPhase phase = JointReferenceRecoveryPhase::kRl;
    JointReferenceRecoveryRoute route = JointReferenceRecoveryRoute::kUpright;
    double blend = 1.0;
    bool motion_released = true;
    bool motion_hold = false;
    bool scripted = false;
    bool blending = false;
    bool pure_rl = true;
    bool failed = false;
    bool release_finished = true;
    bool wheel_balance_active = false;
    int failure_code = 0;
    std::uint64_t age_ticks = 0;
    std::uint64_t phase_ticks = 0;
    std::uint64_t stable_ticks = 0;
    int reroute_count = 0;
    int direction_reversals = 0;
    double rotation_direction = 0.0;
};

class JointReferenceRecoveryController {
public:
    explicit JointReferenceRecoveryController(const JointReferenceRecoveryConfig& config);
    void reset(
        const JointReferenceRecoveryVector6& q, bool active = true,
        double initial_release_seconds = 0.0);
    // Enter the rear-leg recovery second half (PLANT -> THRUST -> CAPTURE -> RL)
    // directly from a folded upright stance (e.g. after StepUpController retract).
    void reset_from_rear_fold(const JointReferenceRecoveryVector6& q);
    // Advance once at the configured period. Sensor freshness, drive readiness,
    // geometry guards and support probing stay with the caller.
    const JointReferenceRecoveryCommand& update(const JointReferenceRecoveryFeedback& feedback);
    // The 1 kHz path integrates actual elapsed time; 200 Hz retains the frozen
    // fixed-period arithmetic for comparison with the training implementation.
    const JointReferenceRecoveryCommand&
        update(const JointReferenceRecoveryFeedback& feedback, double elapsed_seconds);
    const JointReferenceRecoveryCommand& command() const { return command_; }
    JointReferenceRecoveryVector6 project_feedback(const JointReferenceRecoveryVector6& q) const;
    // Reevaluate native PD on current feedback without advancing the reference.
    // rl_torque is output-side actor PD effort; both paths are clipped before
    // the optional 200 ms linear torque blend. Zero takes over in the ready tick.
    // The scripted path uses feedback PD and the mechanism's wheel torque limits.
    JointReferenceRecoveryVector6 torques(
        const JointReferenceRecoveryFeedback& feedback,
        const JointReferenceRecoveryVector6& rl_torque) const;

private:
    using Vector4f = Eigen::Matrix<float, 4, 1>;
    using Vector6f = Eigen::Matrix<float, 6, 1>;
    struct StepContext {
        JointReferenceRecoveryPhase phase;
        JointReferenceRecoveryRoute selected_route;
        Eigen::Vector3f gravity;
        Eigen::Vector3f gyro;
        Vector6f dq;
        float height;
        float tilt;
        float pitch;
        float dt;
        float elapsed;
        double elapsed_seconds;
        bool near_upright;
    };
    enum class Winding { kCoupledNearest, kContinuous };
    struct JointGoal {
        Vector4f position;
        float speed;
        Winding winding;
    };
    struct ReferenceStep {
        Vector4f position;
        float remaining;
        float measured_error;
    };
    struct Durations {
        double age = 0.0;
        double phase = 0.0;
        double ready = 0.0;
        double stable = 0.0;
        double plant = 0.0;
        double unsupported = 0.0;
    };
    static Vector4f paired_delta_(const Vector4f& goal, const Vector4f& reference);
    static Vector4f shape_at_heading_(const Vector4f& shape, const Vector4f& reference);
    Vector4f fold_anchor_for_(const Vector4f& reference) const;
    bool folded_() const;
    JointGoal update_goal_(const StepContext& step, bool supported);
    ReferenceStep advance_reference_(const StepContext& step, const JointGoal& goal);
    void update_transitions_(
        const StepContext& step, const ReferenceStep& reference,
        const JointReferenceRecoveryFeedback& feedback, double dt);
    void update_wheels_(const StepContext& step, bool supported);
    bool reached_(std::uint64_t ticks, double elapsed, double seconds) const;
    bool phase_reached_(const StepContext& step, double seconds) const;
    float phase_elapsed_() const;
    void enter_(JointReferenceRecoveryPhase phase);
    void start_upright_(bool grounded);
    void start_thrust_(const Vector4f& reference);
    void start_synchronization_(const StepContext& step);
    void update_overturn_(const StepContext& step, double dt);
    void fail_(int code);
    void reset_fsm_(const Vector6f& q, bool active);
    void publish_();
    std::uint64_t ticks_(double seconds) const;
    JointReferenceRecoveryConfig config_;
    JointReferenceRecoveryCommand command_;
    Vector6f targets_ = Vector6f::Zero();
    Vector6f continuous_q_ = Vector6f::Zero();
    // External native encoder provider uses integer turns, independently of
    // the FSM's trigonometric accumulation. Zero-turn PD must be an identity.
    Vector6f canonical_q_ = Vector6f::Zero();
    Vector6f last_raw_q_ = Vector6f::Zero();
    Vector4f orbit_start_ = Vector4f::Zero();
    Vector4f thrust_anchor_ = Vector4f::Zero();
    Vector4f fold_anchor_ = Vector4f::Zero();
    Vector4f insert_anchor_ = Vector4f::Zero();
    Vector4f side_start_ = Vector4f::Zero();
    Vector4f side_direction_ = Vector4f::Zero();
    Vector4f side_fold_ = Vector4f::Zero();
    Vector4f synchronized_goal_ = Vector4f::Zero();
    Vector4f spring_assist_ = Vector4f::Zero();
    float rotation_direction_ = 1.0f;
    float progress_tilt_ = 0.0f;
    double progress_seconds_ = 0.0;
    int direction_reversals_ = 0;
    bool overturning_ = false;
    double script_budget_seconds_ = 8.0;
    int side_lower_leg_ = 0;
    JointReferenceRecoveryPhase phase_ = JointReferenceRecoveryPhase::kRl;
    JointReferenceRecoveryRoute route_ = JointReferenceRecoveryRoute::kUpright;
    std::uint64_t age_ticks_ = 0, phase_ticks_ = 0, ready_ticks_ = 0;
    std::uint64_t stable_ticks_ = 0, plant_ticks_ = 0, unsupported_ticks_ = 0;
    std::uint64_t elapsed_ticks_ = 0;
    Durations durations_;
    double elapsed_seconds_ = 0.0;
    int reroute_count_ = 0, failure_code_ = 0;
    bool enabled_ = false, membership_ = false, motion_released_ = true;
    bool pitch_initialized_ = false, release_finished_ = true;
    bool wheel_balance_active_ = false;
    bool push_off_required_ = false;
    bool grounded_start_ = false;
    bool both_legs_rear_ = false;
    bool both_legs_front_ = false;
    float continuous_pitch_ = 0.0f, last_pitch_ = 0.0f;
    float orbit_angle_ = 0.0f, plant_pitch_ = 0.0f;
    double initial_release_seconds_ = 0.0;
};

} // namespace rmcs_core::controller::chassis::wheel_leg
