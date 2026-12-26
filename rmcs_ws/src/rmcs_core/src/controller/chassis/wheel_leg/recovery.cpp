#include "recovery.hpp"

#include "control_data/body_geometry.hpp"
#include "control_data/recovery_geometry.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace rmcs_core::controller::chassis::wheel_leg {
namespace {
constexpr float kPi = std::numbers::pi_v<float>;
constexpr float kTau = 2.0f * kPi;
constexpr float kVerticalHeadingLimit = 0.55f;
constexpr float kPushOffClearance = 0.03f;
// Reserve margin between the conditional wheel plane and the real support surface.
constexpr float kCaptureClearance = 0.025f;
constexpr float radians(double degrees) {
    return static_cast<float>(degrees * std::numbers::pi / 180.0);
}
float wrapped(float value) { return std::atan2(std::sin(value), std::cos(value)); }
bool positive_finite(double value) { return std::isfinite(value) && value > 0.0; }

// Pure geometry-gated inward gas-spring feedforward used only during scripted self-righting.
// Avoids velocity-dependent PD gating that can excite ~30 Hz limit cycles in PLANT.
std::array<double, 4>
    inward_spring_assist(const std::array<double, 4>& q, const std::array<double, 4>& target) {
    constexpr double kAssistGain = 0.75;
    constexpr double kAssistCap = 16.0;
    constexpr double kErrorOn = -0.04;
    constexpr double kErrorFull = 0.24;
    const auto smooth_ramp = [](double value) {
        const double x = std::clamp(value, 0., 1.);
        return x * x * (3. - 2. * x);
    };

    const auto holding = recovery_v202::compensation(q);
    std::array<double, 4> torque{};
    for (int side = 0; side < 2; ++side) {
        const int hip = 2 * side, knee = hip + 1;
        const double sign = side == 0 ? 1. : -1.;
        const double error = sign * ((q[knee] - q[hip]) - (target[knee] - target[hip]));
        const double gate = smooth_ramp((error - kErrorOn) / (kErrorFull - kErrorOn));
        const double inward = std::max(0., -.5 * sign * (holding[knee] - holding[hip]));
        const double magnitude = std::min(inward * kAssistGain, kAssistCap) * gate;
        torque[hip] = sign * magnitude;
        torque[knee] = -sign * magnitude;
    }
    return torque;
}
} // namespace

JointReferenceRecoveryConfig make_recovery_config() {
    return make_recovery_config({60., 60., 60., 60.}, {2., 2., 2., 2.});
}

JointReferenceRecoveryConfig
    make_recovery_config(const LegVector& leg_kp, const LegVector& leg_kd) {
    JointReferenceRecoveryConfig config;
    config.leg_kp = Eigen::Map<const Eigen::Vector4d>{leg_kp.data()};
    config.leg_kd = Eigen::Map<const Eigen::Vector4d>{leg_kd.data()};
    config.fold = Eigen::Vector4d{
        -0.25197165154877471, -0.11799796974413002, 0.25197032674734215, 0.11796511585937414};
    config.insertion_fold = Eigen::Vector4d{
        -0.14375041390283763, -0.22623551337777834, 0.14374835281990206, 0.22619916469284207};
    config.thrust = Eigen::Vector4d{
        -0.74951799031281752, 0.37956728120704325, 0.74951877198684191, -0.37959303715815201};
    // Nominal standing posture (~0.30 m, delta=0.557 rad) matching V28 RL reference.
    // Avoids adding static weight/leg_kp sag compensation that previously overshot to ~0.41 m.
    config.support = Eigen::Vector4d{
        -0.42, 0.13722330866417465, 0.42, -0.13721605817245947};
    for (int hip : {0, 2})
        config.insertion_fold.segment<2>(hip).array() +=
            config.fold.segment<2>(hip).mean() - config.insertion_fold.segment<2>(hip).mean();
    config.nominal = config.fold;
    config.dt = .005;
    config.blend_seconds = 0.;
    config.dynamic_takeover = true;
    config.synchronized_overturn = true;
    config.overturn_stall_seconds = 2.6;
    config.release_motion_on_takeover = true;
    config.dynamic_capture_height_min = .20;
    config.dynamic_capture_height_max = .34;
    config.prepare_speed_rad_s = 2.0;
    config.insert_speed_rad_s = 1.5;
    config.push_speed_rad_s = 2.0;
    config.orbit_speed_rad_s = 2.0;
    config.capture_speed_rad_s = 2.2;
    config.side_speed_rad_s = 2.0;
    config.pitch_kp_nm_rad = 10.0;
    config.pitch_kd_nm_s_rad = 2.4;
    // Near-zero wheel damping avoids destabilizing the saturated vel_bias region.
    config.wheel_damping_nm_s_rad = 0.001;
    // Bounded velocity braking bias [Nm / (rad/s)] capped at +/-0.8 Nm so pitch PD
    // avoids +/-4.5 Nm bang-bang limit cycles during CAPTURE on hardware.
    config.wheel_vel_kp_nm_s_rad = 0.06;
    config.wheel_vel_bias_limit_nm = 0.8;
    return config;
}

// The policy may take over while the mechanism is still moving inside the capture window.
int recovery_capture_blockers(
    const JointReferenceRecoveryFeedback& feedback, const Eigen::Vector3d& acceleration,
    const Eigen::Vector4d& reference, const RecoveryCaptureLimits& limits) {
    if (!feedback.q.allFinite() || !feedback.dq.allFinite() || !feedback.gravity.allFinite()
        || !feedback.gyro.allFinite() || !acceleration.allFinite()
        || !std::isfinite(feedback.estimated_height)
        || std::abs(feedback.gravity.squaredNorm() - 1.) > 1e-3)
        return kCaptureSensing;
    int blockers = 0;
    const auto& g = feedback.gravity;
    if (-g.z() < std::cos(limits.tilt))
        blockers |= kCaptureTilt;
    const bool upright = -g.z() >= std::cos(limits.upright_tilt);
    if (feedback.gyro.norm() > (upright ? limits.upright_gyro : limits.gyro))
        blockers |= kCaptureGyro;
    if (feedback.dq.head<4>().cwiseAbs().maxCoeff() > limits.leg_velocity)
        blockers |= kCaptureLegVelocity;
    if (feedback.dq.tail<2>().cwiseAbs().maxCoeff() > limits.wheel_velocity)
        blockers |= kCaptureWheelVelocity;
    for (int i = 0; i < 4; ++i)
        if (std::abs(std::remainder(reference[i] - feedback.q[i], 2. * std::numbers::pi))
            > limits.leg_error)
            blockers |= kCaptureReference;
    for (int side = 0; side < 2; ++side) {
        const int hip = 2 * side;
        const double relative = (side == 0 ? 1. : -1.) * (feedback.q[hip + 1] - feedback.q[hip]);
        if (relative < limits.hinge_min[side] || relative > limits.hinge_max[side])
            blockers |= kCaptureHinge;
    }
    if (feedback.estimated_height < limits.min_height
        || feedback.estimated_height > limits.max_height)
        blockers |= kCaptureHeight;
    if (acceleration.dot(-g) < 6.)
        blockers |= kCaptureSupportingAcceleration;
    if (-g.z() < std::cos(18.0 * std::numbers::pi / 180.0)
        && g.x() * feedback.gyro.y() - g.y() * feedback.gyro.x() > .05 * std::hypot(g.x(), g.y()))
        blockers |= kCaptureOutwardTilt;
    return blockers;
}

std::string_view recovery_phase_name(JointReferenceRecoveryPhase phase) {
    constexpr std::array<std::string_view, 13> names{
        "SELECT",  "FOLD",  "PLANT", "ORBIT",  "THRUST",      "SIDE", "CAPTURE",
        "PREPARE", "BLEND", "RL",    "FAILED", "SYNCHRONIZE", "REAR"};
    const auto index = static_cast<std::size_t>(phase);
    return index < names.size() ? names[index] : "UNKNOWN";
}

JointReferenceRecoveryController::JointReferenceRecoveryController(
    const JointReferenceRecoveryConfig& config)
    : config_(config) {
    const std::array values{
        config.dt,
        config.dynamic_capture_height_min,
        config.dynamic_capture_height_max,
        config.stable_seconds,
        config.max_script_seconds,
        config.prepare_speed_rad_s,
        config.insert_speed_rad_s,
        config.push_speed_rad_s,
        config.orbit_speed_rad_s,
        config.capture_speed_rad_s,
        config.side_speed_rad_s,
        config.side_angle_rad,
        config.plant_angle_rad,
        config.orbit_turns,
        config.handover_height_min,
        config.handover_height_max,
        config.handover_tilt_rad,
        config.handover_gyro_max,
        config.reroute_tilt_rad,
        config.reroute_support_lost_seconds,
        config.pitch_kp_nm_rad,
        config.pitch_kd_nm_s_rad,
        config.wheel_damping_nm_s_rad,
        config.prepare_tilt_limit_deg,
        config.capture_tilt_limit_deg};
    if (!std::all_of(values.begin(), values.end(), positive_finite)
        || (config.dt != 0.005 && config.dt != 0.001) || !std::isfinite(config.blend_seconds)
        || (config.blend_seconds != 0.0 && config.blend_seconds != 0.2)
        || (config.dynamic_takeover && config.blend_seconds != 0.0)
        || config.dynamic_capture_height_min < 0.20
        || config.dynamic_capture_height_min > config.handover_height_min
        || config.dynamic_capture_height_min >= config.dynamic_capture_height_max
        || config.pitch_kp_nm_rad <= 0.0 || !std::isfinite(config.wheel_vel_kp_nm_s_rad)
        || config.wheel_vel_kp_nm_s_rad < 0.0 || !std::isfinite(config.wheel_vel_bias_limit_nm)
        || config.wheel_vel_bias_limit_nm < 0.0
        || config.dynamic_capture_height_max > config.handover_height_max
        || config.stable_seconds < 1.0 || config.max_script_seconds > 8.0
        || !positive_finite(config.overturn_stall_seconds) || config.max_direction_reversals < 0
        || config.max_direction_reversals > 2 || config.max_reroutes < 0 || config.max_reroutes > 1
        || config.handover_height_min >= config.handover_height_max
        || config.handover_tilt_rad >= config.reroute_tilt_rad
        || config.reroute_tilt_rad >= std::numbers::pi
        || config.prepare_tilt_limit_deg > config.capture_tilt_limit_deg
        || config.capture_tilt_limit_deg >= 90.0 || !config.nominal.allFinite()
        || !config.fold.allFinite() || !config.insertion_fold.allFinite()
        || !config.thrust.allFinite() || !config.support.allFinite()
        || !config.root_axis_signs.allFinite() || !config.wheel_axis_signs.allFinite())
        throw std::invalid_argument("Invalid Joint reference recovery configuration");
    for (int i = 0; i < 4; ++i)
        if (std::abs(config.root_axis_signs[i]) != 1.0
            || config.root_axis_signs[i] != config.root_axis_signs[i ^ 1])
            throw std::invalid_argument(
                "Joint reference recovery roots require signed coupled pairs");
    for (int i = 0; i < 2; ++i)
        if (std::abs(config.wheel_axis_signs[i]) != 1.0)
            throw std::invalid_argument(
                "Joint reference recovery requires signed wheel motor axes");
    publish_();
}

std::uint64_t JointReferenceRecoveryController::ticks_(double seconds) const {
    return static_cast<std::uint64_t>(std::ceil(seconds / config_.dt - 1e-9));
}

bool JointReferenceRecoveryController::reached_(
    std::uint64_t ticks, double elapsed, double seconds) const {
    return config_.dt == 0.005 ? ticks >= ticks_(seconds) : elapsed + 1e-12 >= seconds;
}

bool JointReferenceRecoveryController::phase_reached_(
    const StepContext& step, double seconds) const {
    return config_.dt == 0.005 ? step.elapsed >= static_cast<float>(seconds)
                               : step.elapsed_seconds + 1e-12 >= seconds;
}

float JointReferenceRecoveryController::phase_elapsed_() const {
    return config_.dt == 0.005 ? static_cast<float>(phase_ticks_) * static_cast<float>(config_.dt)
                               : static_cast<float>(durations_.phase);
}

void JointReferenceRecoveryController::reset_fsm_(const Vector6f& q, bool active) {
    enabled_ = active;
    phase_ = active ? JointReferenceRecoveryPhase::kSelect : JointReferenceRecoveryPhase::kRl;
    motion_released_ = !active;
    targets_ = continuous_q_ = canonical_q_ = last_raw_q_ = q;
    targets_.tail<2>().setZero();
    route_ = JointReferenceRecoveryRoute::kUpright;
    age_ticks_ = phase_ticks_ = ready_ticks_ = stable_ticks_ = plant_ticks_ = unsupported_ticks_ =
        0;
    durations_ = {};
    reroute_count_ = failure_code_ = 0;
    continuous_pitch_ = last_pitch_ = orbit_angle_ = plant_pitch_ = 0.0f;
    pitch_initialized_ = wheel_balance_active_ = false;
    push_off_required_ = false;
    grounded_start_ = false;
    both_legs_rear_ = both_legs_front_ = false;
    orbit_start_.setZero();
    thrust_anchor_.setZero();
    fold_anchor_.setZero();
    insert_anchor_.setZero();
    side_start_.setZero();
    side_direction_.setZero();
    side_fold_.setZero();
    synchronized_goal_.setZero();
    spring_assist_.setZero();
    rotation_direction_ = 1.0f;
    progress_tilt_ = 0.0f;
    progress_seconds_ = 0.0;
    direction_reversals_ = 0;
    overturning_ = false;
    script_budget_seconds_ = config_.max_script_seconds;
    side_lower_leg_ = 0;
}

void JointReferenceRecoveryController::reset(
    const JointReferenceRecoveryVector6& q, bool active, double initial_release_seconds) {
    if (!q.allFinite() || !std::isfinite(initial_release_seconds) || initial_release_seconds < 0.0
        || initial_release_seconds >= config_.max_script_seconds)
        throw std::invalid_argument(
            "Joint reference recovery reset requires finite angles and bounded release");
    membership_ = active;
    initial_release_seconds_ = initial_release_seconds;
    elapsed_ticks_ = 0;
    elapsed_seconds_ = 0.0;
    release_finished_ = !active || initial_release_seconds == 0.0;
    reset_fsm_(q.cast<float>(), active && release_finished_);
    publish_();
}

void JointReferenceRecoveryController::reset_from_rear_fold(
    const JointReferenceRecoveryVector6& q) {
    if (!q.allFinite())
        throw std::invalid_argument(
            "Joint reference recovery rear-fold reset requires finite angles");
    membership_ = true;
    initial_release_seconds_ = 0.0;
    elapsed_ticks_ = 0;
    elapsed_seconds_ = 0.0;
    release_finished_ = true;
    reset_fsm_(q.cast<float>(), true);
    route_ = JointReferenceRecoveryRoute::kUpright;
    push_off_required_ = true;
    grounded_start_ = true;
    both_legs_rear_ = true;
    both_legs_front_ = false;
    const Vector4f reference = targets_.head<4>();
    Vector4f delta = paired_delta_(config_.insertion_fold.cast<float>(), reference);
    for (int hip : {0, 2}) {
        const float axis = static_cast<float>(config_.root_axis_signs[hip]);
        if (delta.segment<2>(hip).mean() * axis > kPi - radians(20.0))
            delta.segment<2>(hip).array() -= kTau / axis;
    }
    insert_anchor_ = reference + delta;
    enter_(JointReferenceRecoveryPhase::kPlant);
    publish_();
}

JointReferenceRecoveryController::Vector4f JointReferenceRecoveryController::paired_delta_(
    const Vector4f& goal, const Vector4f& reference) {
    Vector4f difference = goal - reference;
    for (int side = 0; side < 2; ++side) {
        // torch.round uses ties-to-even. nearbyint has the same default rounding.
        const float turns = std::nearbyint(difference[2 * side] / kTau);
        difference.segment<2>(2 * side).array() -= turns * kTau;
    }
    return difference;
}

JointReferenceRecoveryController::Vector4f JointReferenceRecoveryController::shape_at_heading_(
    const Vector4f& shape, const Vector4f& reference) {
    Vector4f result = shape;
    for (int hip : {0, 2})
        result.segment<2>(hip).array() +=
            (reference.segment<2>(hip).sum() - shape.segment<2>(hip).sum()) / 2.0f;
    return result;
}

JointReferenceRecoveryController::Vector4f
    JointReferenceRecoveryController::fold_anchor_for_(const Vector4f& reference) const {
    Vector4f anchor = shape_at_heading_(config_.insertion_fold.cast<float>(), reference);
    const Vector4f axes = config_.root_axis_signs.cast<float>();
    for (int hip : {0, 2}) {
        // phys_heading in (-2.0, -0.70) rad means wheels are stretched forward (+X) on the floor.
        // Tucking slightly toward vertical (+axes[hip]) avoids wedging the thigh on the floor;
        // legs pointing overhead (< -2.0 rad) fold straight in place without jamming forward.
        const float phys_heading = wrapped(reference.segment<2>(hip).mean() * axes[hip]);
        if (phys_heading < -0.70f && phys_heading > -2.0f)
            anchor.segment<2>(hip).array() += 0.60f * axes[hip];
    }
    return anchor;
}

bool JointReferenceRecoveryController::folded_() const {
    for (int hip : {0, 2}) {
        const float delta = continuous_q_[hip + 1] - continuous_q_[hip];
        const double folded_delta = config_.insertion_fold[hip + 1] - config_.insertion_fold[hip];
        // Bound measured relative-drive error, not just each drive's tracking
        // error: spring deflection must not turn the insertion into a long-leg sweep.
        if (std::abs(delta - folded_delta) > 0.36)
            return false;
    }
    return true;
}

void JointReferenceRecoveryController::enter_(JointReferenceRecoveryPhase phase) {
    if (phase_ == JointReferenceRecoveryPhase::kFailed)
        return;
    phase_ = phase;
    phase_ticks_ = 0;
    durations_.phase = 0.0;
    if (phase == JointReferenceRecoveryPhase::kRl && config_.release_motion_on_takeover)
        motion_released_ = true;
}

void JointReferenceRecoveryController::fail_(int code) {
    if (!enabled_ || phase_ == JointReferenceRecoveryPhase::kFailed)
        return;
    enter_(JointReferenceRecoveryPhase::kFailed);
    failure_code_ = code;
    motion_released_ = false;
}

void JointReferenceRecoveryController::start_upright_(bool grounded) {
    route_ = JointReferenceRecoveryRoute::kUpright;
    grounded_start_ = grounded;
    both_legs_rear_ = both_legs_front_ = false;
    push_off_required_ = grounded;
    orbit_angle_ = 0.0f;
    unsupported_ticks_ = 0;
    durations_.unsupported = 0.0;
    // Start folding/capturing from current measured leg angles to avoid a target jump
    // and ground slam right after overturning exits ORBIT.
    targets_.head<4>() = continuous_q_.head<4>();
    if (grounded) {
        const Vector4f axes = config_.root_axis_signs.cast<float>();
        const float lh = wrapped(continuous_q_.head<2>().mean() * axes[0]);
        const float rh = wrapped(continuous_q_.segment<2>(2).mean() * axes[2]);
        both_legs_rear_ = lh > kVerticalHeadingLimit && rh > kVerticalHeadingLimit;
        both_legs_front_ = lh < -kVerticalHeadingLimit && rh < -kVerticalHeadingLimit;
    }
    fold_anchor_ = fold_anchor_for_(continuous_q_.head<4>());
    enter_(grounded ? JointReferenceRecoveryPhase::kFold : JointReferenceRecoveryPhase::kCapture);
}

void JointReferenceRecoveryController::start_thrust_(const Vector4f& reference) {
    Vector4f goal = config_.thrust.cast<float>();
    if (push_off_required_) {
        // Extend at the engaged leg heading. Mixing a large common rotation
        // into this stroke delays knee extension and keeps the shell grounded.
        goal = shape_at_heading_(config_.support.cast<float>(), reference);
    }
    thrust_anchor_ = reference + paired_delta_(goal, reference);
    plant_pitch_ = continuous_pitch_;
    enter_(JointReferenceRecoveryPhase::kThrust);
}

void JointReferenceRecoveryController::publish_() {
    command_.targets = targets_.cast<double>();
    command_.continuous_q = continuous_q_.cast<double>();
    command_.phase = phase_;
    command_.route = route_;
    command_.failed = phase_ == JointReferenceRecoveryPhase::kFailed;
    command_.release_finished = release_finished_;
    command_.pure_rl =
        (!membership_ || release_finished_) && phase_ == JointReferenceRecoveryPhase::kRl;
    command_.blending = enabled_ && phase_ == JointReferenceRecoveryPhase::kBlend;
    command_.scripted = enabled_
                     && (phase_ < JointReferenceRecoveryPhase::kBlend
                         || (overturning_ && phase_ == JointReferenceRecoveryPhase::kSynchronize));
    command_.blend =
        command_.pure_rl ? 1.0
        : command_.blending && config_.blend_seconds > 0.0
            ? static_cast<double>(std::clamp(
                  phase_elapsed_() / static_cast<float>(config_.blend_seconds), 0.0f, 1.0f))
            : 0.0;
    command_.motion_released = !membership_ || (release_finished_ && motion_released_);
    command_.motion_hold = membership_ && !command_.motion_released;
    command_.wheel_balance_active = wheel_balance_active_;
    command_.failure_code = failure_code_;
    command_.age_ticks = age_ticks_;
    command_.phase_ticks = phase_ticks_;
    command_.stable_ticks = stable_ticks_;
    command_.reroute_count = reroute_count_;
    command_.direction_reversals = direction_reversals_;
    command_.rotation_direction = rotation_direction_;
}

const JointReferenceRecoveryCommand&
    JointReferenceRecoveryController::update(const JointReferenceRecoveryFeedback& feedback) {
    return update(feedback, config_.dt);
}

const JointReferenceRecoveryCommand& JointReferenceRecoveryController::update(
    const JointReferenceRecoveryFeedback& feedback, double elapsed_seconds) {
    const bool valid = std::isfinite(elapsed_seconds) && elapsed_seconds > 0.0
                    && elapsed_seconds <= 0.02 && feedback.q.allFinite() && feedback.dq.allFinite()
                    && feedback.gravity.allFinite() && feedback.gyro.allFinite()
                    && std::isfinite(feedback.estimated_height) && feedback.gravity.norm() > 0.5;
    if (!valid) {
        // Invalid sensing also terminates a zero-effort release episode.
        enabled_ = membership_;
        fail_(1);
        publish_();
        return command_;
    }
    double dt = config_.dt == 0.005 ? config_.dt : elapsed_seconds;
    elapsed_seconds_ += dt;
    const Vector6f raw_q = feedback.q.cast<float>();
    canonical_q_ = raw_q;
    for (int i = 0; i < 6; ++i)
        continuous_q_[i] += wrapped(raw_q[i] - last_raw_q_[i]);
    last_raw_q_ = raw_q;
    if (membership_ && !release_finished_
        && (config_.dt == 0.005 ? static_cast<double>(elapsed_ticks_) * config_.dt
                                : elapsed_seconds_ + 1e-12)
               >= initial_release_seconds_) {
        if (phase_ == JointReferenceRecoveryPhase::kFailed) {
            publish_();
            return command_;
        }
        if (config_.dt == 0.001) {
            // The portion spent releasing cannot also advance the active script.
            // Preserve route selection in this update, even at an exact boundary.
            dt = std::clamp(elapsed_seconds_ - initial_release_seconds_, 0.0, dt);
            if (dt <= 1e-12)
                dt = 0.0;
        }
        // Accumulated encoder winding survives passive initial release.
        reset_fsm_(continuous_q_, true);
        release_finished_ = true;
    }
    if (membership_ && !release_finished_) {
        ++elapsed_ticks_;
        publish_();
        return command_;
    }
    Eigen::Vector3f gravity = feedback.gravity.cast<float>();
    gravity /= std::max(gravity.norm(), 1e-6f);
    const Eigen::Vector3f gyro = feedback.gyro.cast<float>();
    const Vector6f dq = feedback.dq.cast<float>();
    const float height = static_cast<float>(feedback.estimated_height);
    const float tilt = std::acos(std::clamp(-gravity.z(), -1.0f, 1.0f));
    const float pitch = std::atan2(gravity.x(), -gravity.z());
    continuous_pitch_ =
        pitch_initialized_ ? continuous_pitch_ + wrapped(pitch - last_pitch_) : pitch;
    last_pitch_ = pitch;
    pitch_initialized_ = true;
    if (enabled_ && phase_ != JointReferenceRecoveryPhase::kFailed
        && phase_ != JointReferenceRecoveryPhase::kRl) {
        ++age_ticks_;
        durations_.age += dt;
    }
    if (enabled_ && phase_ != JointReferenceRecoveryPhase::kFailed) {
        ++phase_ticks_;
        durations_.phase += dt;
    }

    if (enabled_ && config_.synchronized_overturn && age_ticks_ == 1
        && phase_ == JointReferenceRecoveryPhase::kSelect && tilt >= radians(70.0)) {
        overturning_ = true;
        script_budget_seconds_ = 12.0;
    }
    if (enabled_ && config_.synchronized_overturn && !overturning_
        && reroute_count_ < config_.max_reroutes
        && (phase_ == JointReferenceRecoveryPhase::kFold
            || phase_ == JointReferenceRecoveryPhase::kPlant
            || phase_ == JointReferenceRecoveryPhase::kThrust)
        && tilt > radians(85.0)) {
        // A precariously tilted start that tips onto its side/roof mid-fold or mid-plant
        // must transition cleanly into synchronized overturning instead of timing out upside down.
        ++reroute_count_;
        overturning_ = true;
        push_off_required_ = false;
        grounded_start_ = false;
        script_budget_seconds_ = 12.0;
        route_ = JointReferenceRecoveryRoute::kOrbitPositive;
        targets_.head<4>() = continuous_q_.head<4>();
        const StepContext overturn_step{
            phase_, route_, gravity, gyro, dq, height, tilt, pitch,
            static_cast<float>(dt), phase_elapsed_(), durations_.phase, false};
        start_synchronization_(overturn_step);
    }
    if (enabled_ && overturning_ && phase_ != JointReferenceRecoveryPhase::kSelect
        && phase_ != JointReferenceRecoveryPhase::kFailed && tilt < radians(35.0)) {
        overturning_ = false;
        start_upright_(
            !feedback.support
            || height < body_geometry::support_depth(gravity) + kPushOffClearance);
    }
    if (overturning_) {
        const StepContext step{
            phase_,
            route_,
            gravity,
            gyro,
            dq,
            height,
            tilt,
            pitch,
            static_cast<float>(dt),
            phase_elapsed_(),
            durations_.phase,
            tilt < radians(15.0) && height > 0.20f};
        update_overturn_(step, dt);
        update_wheels_(step, feedback.support);
        spring_assist_.setZero();
        ++elapsed_ticks_;
        publish_();
        return command_;
    }

    const bool overturning = route_ == JointReferenceRecoveryRoute::kOrbitPositive
                          || route_ == JointReferenceRecoveryRoute::kOrbitNegative
                          || route_ == JointReferenceRecoveryRoute::kSide;
    if (enabled_ && config_.dynamic_takeover && overturning
        && phase_ > JointReferenceRecoveryPhase::kSelect
        && phase_ < JointReferenceRecoveryPhase::kBlend && tilt < radians(30.0)) {
        // IMU upright detection ends the overturning stroke before another
        // reference step. Finish with the same fold/insertion as a prone start;
        // never reselect the old revolution after this one-way route change.
        start_upright_(
            !feedback.support
            || height < body_geometry::support_depth(gravity) + kPushOffClearance);
    }

    const bool recapturable = phase_ == JointReferenceRecoveryPhase::kPrepare
                           || phase_ == JointReferenceRecoveryPhase::kCapture;
    const bool unsupported = enabled_ && recapturable && !feedback.support
                          && tilt > static_cast<float>(config_.reroute_tilt_rad);
    unsupported_ticks_ = unsupported ? unsupported_ticks_ + 1 : 0;
    durations_.unsupported = unsupported ? durations_.unsupported + dt : 0.0;
    if (unsupported
        && reached_(
            unsupported_ticks_, durations_.unsupported, config_.reroute_support_lost_seconds)) {
        if (grounded_start_ || route_ == JointReferenceRecoveryRoute::kUpright
            || route_ == JointReferenceRecoveryRoute::kSide) {
            // Upright insertion and side capture must never fall back to a
            // sagittal revolution after losing their capture window.
            fail_(2);
        } else if (reroute_count_ < config_.max_reroutes) {
            ++reroute_count_;
            unsupported_ticks_ = 0;
            durations_.unsupported = 0.0;
            enter_(JointReferenceRecoveryPhase::kSelect);
        }
    }
    const bool near_upright = tilt < radians(15.0) && height > 0.20f;
    JointReferenceRecoveryRoute selected =
        tilt < radians(70.0) ? JointReferenceRecoveryRoute::kPlant
        : pitch >= 0.0f      ? JointReferenceRecoveryRoute::kOrbitPositive
                             : JointReferenceRecoveryRoute::kOrbitNegative;
    if (tilt >= radians(70.0) && std::abs(gravity.y()) > 0.7f)
        selected = JointReferenceRecoveryRoute::kSide;
    if (near_upright)
        selected = JointReferenceRecoveryRoute::kUpright;
    if (phase_ == JointReferenceRecoveryPhase::kSelect) {
        route_ = selected;
        const Vector4f axes = config_.root_axis_signs.cast<float>();
        const float lh = wrapped(continuous_q_.head<2>().mean() * axes[0]);
        const float rh = wrapped(continuous_q_.segment<2>(2).mean() * axes[2]);
        const float init_leg_split = std::abs(wrapped(lh - rh));
        const bool legs_under_body = std::abs(lh) < kVerticalHeadingLimit
                                  && std::abs(rh) < kVerticalHeadingLimit
                                  && init_leg_split < 0.35f;
        // Any non-overturned start (< 70 deg) that is grounded, unsupported, or has split/swept
        // legs must fold in place first before inserting under the body and thrusting up.
        push_off_required_ = config_.dynamic_takeover && tilt < radians(70.0)
                          && (route_ == JointReferenceRecoveryRoute::kUpright
                              || route_ == JointReferenceRecoveryRoute::kPlant)
                          && (!feedback.support
                              || height < body_geometry::support_depth(gravity) + kPushOffClearance
                              || !legs_under_body);
        grounded_start_ = push_off_required_;
        if (push_off_required_) {
            both_legs_rear_ = lh > kVerticalHeadingLimit && rh > kVerticalHeadingLimit;
            both_legs_front_ = lh < -kVerticalHeadingLimit && rh < -kVerticalHeadingLimit;
            fold_anchor_ = fold_anchor_for_(continuous_q_.head<4>());
        }
        if (route_ == JointReferenceRecoveryRoute::kSide) {
            side_lower_leg_ = gravity.y() >= 0.0f ? 0 : 1;
            side_direction_.setZero();
            // A backward-canted side fall needs a rearward stroke. A forward
            // stroke amplifies its pitch before it can produce the roll impulse.
            const float direction = config_.dynamic_takeover && gravity.x() < -0.1f ? -1.0f : 1.0f;
            side_direction_.segment<2>(2 * side_lower_leg_).setConstant(direction);
            // Preserve each leg's measured heading while setting its length.
            // Rotating to an absolute fold pose can pitch a canted side fall
            // onto its back before the grounded leg has delivered its stroke.
            side_fold_ = config_.thrust.cast<float>();
            for (int side = 0; side < 2; ++side) {
                const int hip = 2 * side;
                const float offset =
                    (continuous_q_.segment<2>(hip).sum() - side_fold_.segment<2>(hip).sum()) / 2.0f;
                side_fold_.segment<2>(hip).array() += offset;
            }
        }
        enter_(
            near_upright && !push_off_required_ ? JointReferenceRecoveryPhase::kPrepare
                                                : JointReferenceRecoveryPhase::kFold);
    }
    // Transition predicates share one snapshot. A newly entered phase cannot
    // consume another trajectory step; wheel balancing uses the resulting phase.
    const StepContext step{
        phase_,
        selected,
        gravity,
        gyro,
        dq,
        height,
        tilt,
        pitch,
        static_cast<float>(dt),
        phase_elapsed_(),
        durations_.phase,
        near_upright};
    const auto goal = update_goal_(step, feedback.support);
    const auto reference = advance_reference_(step, goal);
    update_transitions_(step, reference, feedback, dt);
    update_wheels_(step, feedback.support);
    if (enabled_ && phase_ < JointReferenceRecoveryPhase::kBlend
        && phase_ != JointReferenceRecoveryPhase::kOrbit
        && phase_ != JointReferenceRecoveryPhase::kSide) {
        constexpr float kSpringAssistTau = 0.020f;
        const auto raw = inward_spring_assist(
            {continuous_q_[0], continuous_q_[1], continuous_q_[2], continuous_q_[3]},
            {targets_[0], targets_[1], targets_[2], targets_[3]});
        const float alpha = static_cast<float>(dt) / (kSpringAssistTau + static_cast<float>(dt));
        for (int i = 0; i < 4; ++i)
            spring_assist_[i] += alpha * (static_cast<float>(raw[i]) - spring_assist_[i]);
    } else {
        spring_assist_.setZero();
    }
    ++elapsed_ticks_;
    publish_();
    return command_;
}

void JointReferenceRecoveryController::start_synchronization_(const StepContext& step) {
    const Vector4f axes = config_.root_axis_signs.cast<float>();
    const Vector4f physical = continuous_q_.head<4>().cwiseProduct(axes);
    const float left_heading = physical.head<2>().mean();
    const float right_heading = physical.tail<2>().mean();
    const float heading = left_heading + 0.5f * wrapped(right_heading - left_heading);
    // Synchronization may extend the shorter leg, but never folds a leg before
    // an overturning stroke. Both knees keep this common length while rotating.
    float hinge = std::max(physical[1] - physical[0], physical[3] - physical[2]);
    if (step.tilt > radians(55.0))
        hinge = std::max(
            hinge, static_cast<float>(
                       (config_.thrust[1] - config_.thrust[0]) * config_.root_axis_signs[0]));
    synchronized_goal_ =
        Vector4f{
            heading - hinge / 2.0f, heading + hinge / 2.0f, heading - hinge / 2.0f,
            heading + hinge / 2.0f}
            .cwiseQuotient(axes);
    progress_tilt_ = step.tilt;
    progress_seconds_ = 0.0;
    enter_(JointReferenceRecoveryPhase::kSynchronize);
}

void JointReferenceRecoveryController::update_overturn_(const StepContext& step, double dt) {
    using Phase = JointReferenceRecoveryPhase;
    if (!enabled_ || phase_ == Phase::kFailed || phase_ == Phase::kRl)
        return;
    if (phase_ == Phase::kSelect) {
        route_ = JointReferenceRecoveryRoute::kOrbitPositive;
        start_synchronization_(step);
        return;
    }
    const Vector4f axes = config_.root_axis_signs.cast<float>();
    const bool synchronizing = phase_ == Phase::kSynchronize;
    JointGoal goal{
        synchronized_goal_, static_cast<float>(config_.prepare_speed_rad_s),
        Winding::kCoupledNearest};
    if (!synchronizing) {
        // Decelerate the overturning sweep as the body approaches upright so extended legs
        // do not vault or slam the chassis into the floor as it rolls onto its belly.
        const float tilt_scale =
            std::clamp((step.tilt - radians(35.0)) / radians(35.0), 0.35f, 1.0f);
        const float eff_orbit_speed = static_cast<float>(config_.orbit_speed_rad_s) * tilt_scale;
        orbit_angle_ += eff_orbit_speed * step.dt;
        goal = {
            orbit_start_ + rotation_direction_ * orbit_angle_ * axes.cwiseInverse(),
            eff_orbit_speed, Winding::kContinuous};
    }
    const auto reference = advance_reference_(step, goal);
    const Vector4f physical = continuous_q_.head<4>().cwiseProduct(axes);
    const bool aligned = std::abs(wrapped(physical[0] - physical[2])) < 0.15f
                      && std::abs(wrapped(physical[1] - physical[3])) < 0.15f;
    if (synchronizing && reference.remaining < 0.03f && aligned && step.elapsed >= 0.06f) {
        orbit_start_ = reference.position;
        orbit_angle_ = 0.0f;
        progress_tilt_ = step.tilt;
        progress_seconds_ = 0.0;
        enter_(Phase::kOrbit);
    } else if (!synchronizing) {
        progress_seconds_ += dt;
        if (step.tilt < progress_tilt_ - radians(8.0)) {
            progress_tilt_ = step.tilt;
            progress_seconds_ = 0.0;
        }
        if (progress_seconds_ >= config_.overturn_stall_seconds || orbit_angle_ >= kTau) {
            if (direction_reversals_ >= config_.max_direction_reversals) {
                fail_(7);
            } else {
                ++direction_reversals_;
                rotation_direction_ = -rotation_direction_;
                route_ = rotation_direction_ > 0.0f ? JointReferenceRecoveryRoute::kOrbitPositive
                                                    : JointReferenceRecoveryRoute::kOrbitNegative;
                orbit_start_ = shape_at_heading_(synchronized_goal_, continuous_q_.head<4>());
                targets_.head<4>() = orbit_start_;
                orbit_angle_ = 0.0f;
                progress_tilt_ = step.tilt;
                progress_seconds_ = 0.0;
                enter_(Phase::kOrbit);
            }
        }
    }
    if (reached_(age_ticks_, durations_.age, script_budget_seconds_))
        fail_(6);
}

JointReferenceRecoveryController::JointGoal
    JointReferenceRecoveryController::update_goal_(const StepContext& step, bool supported) {
    (void)supported;
    const auto phase = step.phase;
    const auto& gravity = step.gravity;
    const float tilt = step.tilt;
    const float pitch = step.pitch;
    const float elapsed = step.elapsed;
    const bool folding = phase == JointReferenceRecoveryPhase::kFold;
    const bool planting = phase == JointReferenceRecoveryPhase::kPlant;
    const bool orbiting = phase == JointReferenceRecoveryPhase::kOrbit;
    const bool thrusting = phase == JointReferenceRecoveryPhase::kThrust;
    const bool side = phase == JointReferenceRecoveryPhase::kSide;
    const bool preparing = phase == JointReferenceRecoveryPhase::kPrepare;
    const bool capturing = phase == JointReferenceRecoveryPhase::kCapture;
    const bool blending = phase == JointReferenceRecoveryPhase::kBlend;
    const Vector4f axes = config_.root_axis_signs.cast<float>();
    Vector4f goal = config_.nominal.cast<float>();
    if (folding) {
        goal = push_off_required_ ? fold_anchor_ : config_.fold.cast<float>();
        if (route_ == JointReferenceRecoveryRoute::kSide) {
            if (config_.dynamic_takeover) {
                goal = side_fold_;
            } else {
                const int upper = 1 - side_lower_leg_;
                goal.segment<2>(2 * upper) = config_.thrust.segment<2>(2 * upper).cast<float>();
            }
        }
    }
    if ((preparing || capturing || blending) && tilt < radians(85.0)) {
        // Extend smoothly to nominal standing height with damped leg pitch coupling (-0.25)
        // to avoid whipping the legs against the +/-4.5 Nm wheel motor in a 2 Hz limit cycle.
        goal = config_.support.cast<float>() - 0.25f * pitch * axes.cwiseInverse();
    }
    if (planting) {
        goal =
            push_off_required_ ? config_.insertion_fold.cast<float>() : config_.fold.cast<float>();
        if (push_off_required_) {
            // Insertion is relative to the now-upright body. An accumulated
            // IMU revolution from the overturning stroke must not add a new turn.
            goal = insert_anchor_ - pitch * axes.cwiseInverse();
        } else if (std::abs(gravity.y()) < 0.5f) {
            const float smooth_sign = std::tanh(pitch / 0.15f);
            const float offset = std::clamp(
                -pitch - static_cast<float>(config_.plant_angle_rad) * smooth_sign, -2.2f, 2.2f);
            goal += offset * axes.cwiseInverse();
        }
    }
    if (orbiting) {
        orbit_angle_ += static_cast<float>(config_.orbit_speed_rad_s) * step.dt;
        const float direction =
            route_ == JointReferenceRecoveryRoute::kOrbitPositive ? 1.0f : -1.0f;
        goal = orbit_start_ + direction * orbit_angle_ * axes.cwiseInverse();
    }
    if (thrusting)
        goal = thrust_anchor_ - (continuous_pitch_ - plant_pitch_) * axes.cwiseInverse();
    if (side) {
        // A single grounded-leg stroke; returning it here rolls the body onto its back.
        const float stroke = std::min(
            elapsed * static_cast<float>(config_.side_speed_rad_s),
            static_cast<float>(config_.side_angle_rad));
        goal = side_start_ + side_direction_.cwiseProduct(axes.cwiseInverse()) * stroke;
    }
    float speed = static_cast<float>(config_.prepare_speed_rad_s);
    if (planting && push_off_required_) {
        // Brake over the last 100 mm of wheel-plane approach once the legs are actually
        // near the insertion goal, so a leg still high in free air does not time out.
        const float goal_dist = (goal - targets_.head<4>()).cwiseAbs().maxCoeff();
        const float height_approach = std::clamp(
            (body_geometry::support_depth(step.gravity) - step.height) / 0.10f, 0.0f, 1.0f);
        const float angle_approach = std::clamp((goal_dist - 0.20f) / 0.35f, 0.0f, 1.0f);
        const float approach = std::max(height_approach, angle_approach);
        const float insertion_speed = static_cast<float>(config_.insert_speed_rad_s);
        speed = std::lerp(0.5f * insertion_speed, insertion_speed, approach);
    }
    if (preparing || thrusting)
        speed = static_cast<float>(config_.push_speed_rad_s);
    if (capturing)
        speed = static_cast<float>(
            grounded_start_ ? config_.insert_speed_rad_s : config_.capture_speed_rad_s);
    if (orbiting)
        speed = static_cast<float>(config_.orbit_speed_rad_s);
    if (side)
        speed = static_cast<float>(config_.side_speed_rad_s);
    return {
        goal, speed,
        orbiting || thrusting || side || (planting && push_off_required_)
            ? Winding::kContinuous
            : Winding::kCoupledNearest};
}

JointReferenceRecoveryController::ReferenceStep
    JointReferenceRecoveryController::advance_reference_(
        const StepContext& step, const JointGoal& goal) {
    Vector4f reference = targets_.head<4>();
    const Vector4f delta = goal.winding == Winding::kContinuous
                             ? Vector4f(goal.position - reference)
                             : paired_delta_(goal.position, reference);
    const float fraction =
        std::min(goal.speed * step.dt / std::max(delta.cwiseAbs().maxCoeff(), 1e-6f), 1.0f);
    if ((enabled_ && phase_ < JointReferenceRecoveryPhase::kBlend)
        || (enabled_ && step.phase == JointReferenceRecoveryPhase::kBlend)
        || (enabled_ && overturning_ && phase_ == JointReferenceRecoveryPhase::kSynchronize))
        reference += delta * fraction;
    targets_.head<4>() = reference;
    const float remaining = delta.cwiseAbs().maxCoeff() * (1.0f - fraction);
    const float measured_error =
        paired_delta_(reference, continuous_q_.head<4>()).cwiseAbs().maxCoeff();
    return {reference, remaining, measured_error};
}

void JointReferenceRecoveryController::update_transitions_(
    const StepContext& step, const ReferenceStep& reference_step,
    const JointReferenceRecoveryFeedback& feedback, double dt) {
    const auto phase = step.phase;
    const auto& gyro = step.gyro;
    const auto& dq = step.dq;
    const float height = step.height;
    const float tilt = step.tilt;
    const auto& reference = reference_step.position;
    const float remaining = reference_step.remaining;
    const float measured_error = reference_step.measured_error;
    const bool folding = phase == JointReferenceRecoveryPhase::kFold;
    const bool planting = phase == JointReferenceRecoveryPhase::kPlant;
    const bool orbiting = phase == JointReferenceRecoveryPhase::kOrbit;
    const bool thrusting = phase == JointReferenceRecoveryPhase::kThrust;
    const bool side = phase == JointReferenceRecoveryPhase::kSide;
    const bool preparing = phase == JointReferenceRecoveryPhase::kPrepare;
    const bool capturing = phase == JointReferenceRecoveryPhase::kCapture;
    const bool blending = phase == JointReferenceRecoveryPhase::kBlend;
    // Left-right physical heading separation prevents premature THRUST/CAPTURE during split-leg starts.
    const Vector4f axes = config_.root_axis_signs.cast<float>();
    const float left_heading = continuous_q_.head<2>().mean() * axes[0];
    const float right_heading = continuous_q_.segment<2>(2).mean() * axes[2];
    const float leg_split = std::abs(wrapped(left_heading - right_heading));
    // Start wheel-assisted capture before the planting arc carries a supported
    // leg pose past the actor's entry window. Keep this transition for one tick.
    const bool plant_capture =
        config_.dynamic_takeover
        && (route_ == JointReferenceRecoveryRoute::kPlant
            || (push_off_required_ && route_ == JointReferenceRecoveryRoute::kUpright))
        && planting
        && leg_split < 0.45f
        && (!push_off_required_ || (remaining < 0.15f && measured_error < 0.25f))
        && feedback.support && height > 0.22f && tilt < radians(40.0) && gyro.norm() < 8.0f;
    // Escape squatted-upright deadlock (e.g. V24 [18]): when already upright and aligned on the
    // insertion_fold stop, push up to standing height even if tucked height is 0.18-0.22 m.
    const bool upright_squat_escape =
        config_.dynamic_takeover && push_off_required_ && planting && !plant_capture
        && remaining < 0.15f && measured_error < 0.25f && leg_split < 0.45f
        && tilt < radians(18.0) && gyro.norm() < 2.0f && phase_reached_(step, 0.20);
    if (plant_capture || upright_squat_escape) {
        if (push_off_required_)
            start_thrust_(reference);
        else
            enter_(JointReferenceRecoveryPhase::kCapture);
    }
    // A moving recovery must continue once the fold is reached, if legs stall against the
    // ground after 0.25 s, or on the 0.85 s timeout fallback under weak DR.
    const double fold_min_seconds = config_.dynamic_takeover ? 0.06 : 0.3;
    const bool fold_stalled =
        phase_reached_(step, 0.25) && dq.head<4>().cwiseAbs().maxCoeff() < 0.60f;
    const bool fold_ready =
        !config_.dynamic_takeover || (folded_() && measured_error < 0.42f) || fold_stalled
        || phase_reached_(step, 1.10);
    if (!plant_capture && !upright_squat_escape && folding && remaining < 0.04f && fold_ready
        && phase_reached_(step, fold_min_seconds)) {
        if (route_ == JointReferenceRecoveryRoute::kOrbitPositive
            || route_ == JointReferenceRecoveryRoute::kOrbitNegative) {
            orbit_start_ = reference;
            orbit_angle_ = 0.0f;
            enter_(JointReferenceRecoveryPhase::kOrbit);
        } else if (route_ == JointReferenceRecoveryRoute::kSide) {
            side_start_ = reference;
            enter_(JointReferenceRecoveryPhase::kSide);
        } else {
            if (push_off_required_) {
                Vector4f delta = paired_delta_(config_.insertion_fold.cast<float>(), reference);
                for (int hip : {0, 2}) {
                    const float axis = static_cast<float>(config_.root_axis_signs[hip]);
                    // Near half a turn, choose one physical stroke direction
                    // for both legs rather than letting IMU noise choose a turn.
                    if (delta.segment<2>(hip).mean() * axis > kPi - radians(20.0))
                        delta.segment<2>(hip).array() -= kTau / axis;
                }
                insert_anchor_ = reference + delta;
            }
            enter_(JointReferenceRecoveryPhase::kPlant);
        }
    }
    const bool side_upright = side && tilt < radians(65.0);
    if (side_upright)
        enter_(JointReferenceRecoveryPhase::kCapture);
    if (side && !side_upright && phase_reached_(step, 2.5))
        fail_(2);
    plant_ticks_ = planting && feedback.support ? plant_ticks_ + 1 : 0;
    durations_.plant = planting && feedback.support ? durations_.plant + dt : 0.0;
    const bool plant_aligned =
        (measured_error < 0.30f && leg_split < 0.45f) || phase_reached_(step, 1.5);
    const bool planted = !plant_capture && !upright_squat_escape && planting && remaining < 0.15f
                      && plant_aligned && reached_(plant_ticks_, durations_.plant, 0.06);
    if (planted) {
        if (push_off_required_)
            start_thrust_(reference);
        else
            enter_(JointReferenceRecoveryPhase::kPrepare);
    }
    if (!plant_capture && !upright_squat_escape && planting && !planted
        && phase_reached_(step, 3.5)) {
        fail_(3);
        return;
    }
    const bool orbit_contact = orbiting && feedback.support && tilt < radians(145.0)
                            && height > 0.12f && orbit_angle_ > 3.7f;
    if (orbit_contact)
        start_thrust_(reference);
    // A shell-supported upright recovery needs an extension before the low
    // capture reference. Otherwise the actor inherits the floor contact.
    const float push_clearance = feedback.support ? kPushOffClearance : kCaptureClearance;
    const bool inserted_low = (folding || planting) && folded_() && feedback.support
                           && leg_split < 0.35f && measured_error < 0.35f;
    if ((thrusting || inserted_low) && push_off_required_ && tilt < radians(45.0)
        && height > body_geometry::support_depth(step.gravity) + push_clearance) {
        push_off_required_ = false;
        enter_(JointReferenceRecoveryPhase::kCapture);
    }
    const bool captured = (orbiting && tilt < radians(30.0) && height > 0.22f && feedback.support)
                       || (thrusting && !push_off_required_ && tilt < radians(65.0)
                           && height > 0.24f && gyro.norm() < 8.0f && feedback.support);
    if (captured)
        enter_(JointReferenceRecoveryPhase::kCapture);
    if (orbiting && !orbit_contact && !captured
        && orbit_angle_ >= static_cast<float>(2.0 * std::numbers::pi * config_.orbit_turns))
        fail_(4);
    const RecoveryCaptureLimits capture_limits{};
    bool capture_hinges_ok = true;
    for (int side = 0; side < 2; ++side) {
        const int hip = 2 * side;
        const double relative =
            (side == 0 ? 1.0 : -1.0) * (feedback.q[hip + 1] - feedback.q[hip]);
        if (relative < capture_limits.hinge_min[side] || relative > capture_limits.hinge_max[side])
            capture_hinges_ok = false;
    }
    if (capturing && !grounded_start_ && tilt < radians(20.0) && feedback.support && height > 0.22f
        && gyro.norm() < static_cast<float>(capture_limits.gyro) && capture_hinges_ok)
        enter_(JointReferenceRecoveryPhase::kPrepare);
    const bool stable = feedback.support && feedback.body_clear
                     && tilt < static_cast<float>(config_.handover_tilt_rad)
                     && gyro.norm() < static_cast<float>(config_.handover_gyro_max)
                     && height > static_cast<float>(config_.handover_height_min)
                     && height < static_cast<float>(config_.handover_height_max)
                     && dq.tail<2>().cwiseAbs().maxCoeff() * 0.06f < 0.25f
                     && dq.head<4>().cwiseAbs().maxCoeff() < 2.0f;
    const bool ready = preparing && stable && remaining < 0.02f && measured_error < 0.12f;
    ready_ticks_ = ready ? ready_ticks_ + 1 : 0;
    durations_.ready = ready ? durations_.ready + dt : 0.0;
    // A valid measured capture ends the current script, even before PREPARE.
    // Use the current phase so an earlier failure cannot be cleared here.
    // Dynamic capture uses conditional support and the caller's motion bounds.
    // Bidirectional probes remain part of static handover; their acceleration
    // test cannot require a balancing wheel to settle before a moving capture.
    // Acquire several actual sensor frames before trusting a cold IMU/filter
    // baseline. This is startup sensing time, not a standing-stability dwell.
    const bool capture_escape =
        config_.dynamic_takeover && (capturing || preparing) && phase_reached_(step, 0.20)
        && feedback.support && height > 0.22f && tilt < radians(16.0) && gyro.norm() < 4.0f
        && leg_split < 0.60f && dq.tail<2>().cwiseAbs().maxCoeff() < 25.0f;
    const bool handover_phase_allowed =
        phase_ < JointReferenceRecoveryPhase::kBlend
        && phase_ != JointReferenceRecoveryPhase::kFold
        && !(push_off_required_ && phase_ == JointReferenceRecoveryPhase::kPlant);
    const bool captured_for_rl =
        !plant_capture && enabled_ && handover_phase_allowed && leg_split < 0.60f
        && reached_(age_ticks_, durations_.age, 0.06) && config_.dynamic_takeover
        && ((feedback.rl_capture_ready && feedback.support) || capture_escape);
    if (captured_for_rl
        || (!config_.dynamic_takeover && preparing
            && reached_(ready_ticks_, durations_.ready, 0.1)))
        enter_(
            config_.blend_seconds == 0.0 ? JointReferenceRecoveryPhase::kRl
                                         : JointReferenceRecoveryPhase::kBlend);
    if (blending && reached_(phase_ticks_, durations_.phase, config_.blend_seconds))
        enter_(JointReferenceRecoveryPhase::kRl);
    const bool holding_rl =
        enabled_ && phase == JointReferenceRecoveryPhase::kRl && !motion_released_;
    stable_ticks_ = holding_rl && stable ? stable_ticks_ + 1 : 0;
    durations_.stable = holding_rl && stable ? durations_.stable + dt : 0.0;
    motion_released_ =
        motion_released_
        || (holding_rl && reached_(stable_ticks_, durations_.stable, config_.stable_seconds));
    if (enabled_
        && (phase_ == JointReferenceRecoveryPhase::kBlend
            || (phase_ == JointReferenceRecoveryPhase::kRl && !motion_released_))
        && tilt > radians(45.0))
        fail_(5);
    if (enabled_ && phase_ != JointReferenceRecoveryPhase::kRl
        && reached_(age_ticks_, durations_.age, script_budget_seconds_))
        fail_(6);
    if (membership_ && phase_ != JointReferenceRecoveryPhase::kRl
        && (config_.dt == 0.005 ? static_cast<double>(elapsed_ticks_) * config_.dt
                                : elapsed_seconds_ + 1e-12)
               >= script_budget_seconds_)
        fail_(6);
}

void JointReferenceRecoveryController::update_wheels_(const StepContext& step, bool supported) {
    const auto phase = step.phase;
    const auto& gyro = step.gyro;
    const auto& dq = step.dq;
    const float tilt = step.tilt;
    const float pitch = step.pitch;
    // RecoveryTraining updates wheels after the FSM transition. Entering BLEND
    // recomputes once; subsequent BLEND ticks retain that velocity reference.
    const bool is_capture = phase_ == JointReferenceRecoveryPhase::kCapture;
    const bool is_prepare = phase_ == JointReferenceRecoveryPhase::kPrepare;
    const bool is_push_off = phase_ == JointReferenceRecoveryPhase::kThrust && push_off_required_;
    const bool is_insertion = phase_ == JointReferenceRecoveryPhase::kPlant && push_off_required_;
    const Vector4f axes = config_.root_axis_signs.cast<float>();
    const float left_heading = continuous_q_.head<2>().mean() * axes[0];
    const float right_heading = continuous_q_.segment<2>(2).mean() * axes[2];
    const float leg_split_w = std::abs(wrapped(left_heading - right_heading));
    // With both legs behind or ahead of the hips, defer pitch control until thrust to avoid
    // driving away or slamming torque mid-sweep.
    const bool balance_on_insertion = is_insertion && !both_legs_rear_ && !both_legs_front_
                                   && leg_split_w < 0.35f
                                   && std::abs(wrapped(left_heading)) < kVerticalHeadingLimit
                                   && std::abs(wrapped(right_heading)) < kVerticalHeadingLimit;
    const bool is_blend = enabled_ && phase_ == JointReferenceRecoveryPhase::kBlend;
    const float balance_limit =
        radians(is_capture ? config_.capture_tilt_limit_deg : config_.prepare_tilt_limit_deg);
    // Keep pitch damping while the grounded start acquires wheel load or its
    // lift impulse changes acceleration, but wait until legs are near vertical during PLANT
    // so wheels do not pre-spin and yank folded knees open.
    const bool eligible =
        enabled_ && release_finished_
        && (supported || balance_on_insertion || is_push_off || is_capture || is_prepare)
        && tilt < balance_limit
        && (is_prepare || is_capture || is_push_off || balance_on_insertion
            || (is_blend && phase == JointReferenceRecoveryPhase::kPrepare))
        && config_.wheel_balance_enabled;
    const bool retained = is_blend && wheel_balance_active_ && supported && tilt < balance_limit;
    Eigen::Vector2f desired =
        retained ? Eigen::Vector2f(targets_.tail<2>()) : Eigen::Vector2f::Zero();
    if (eligible) {
        const Eigen::Vector2f w_signs = config_.wheel_axis_signs.cast<float>();
        const float v_wheel = 0.5f * (dq[4] * w_signs[0] + dq[5] * w_signs[1]);
        const float vel_lim = static_cast<float>(config_.wheel_vel_bias_limit_nm);
        const float vel_bias = std::clamp(
            static_cast<float>(config_.wheel_vel_kp_nm_s_rad) * v_wheel, -vel_lim, vel_lim);
        const float effort = static_cast<float>(config_.pitch_kp_nm_rad) * pitch
                           + static_cast<float>(config_.pitch_kd_nm_s_rad) * gyro.y()
                           + vel_bias;
        desired = effort * w_signs / 0.6f
                + (1.0f - static_cast<float>(config_.wheel_damping_nm_s_rad) / 0.6f) * dq.tail<2>();
        if (is_insertion || !supported)
            desired = desired.cwiseMax(-10.0f).cwiseMin(10.0f);
    }
    wheel_balance_active_ = eligible || retained;
    targets_.tail<2>() = desired;
}

JointReferenceRecoveryVector6 JointReferenceRecoveryController::torques(
    const JointReferenceRecoveryFeedback& feedback,
    const JointReferenceRecoveryVector6& rl_torque) const {
    if (!membership_)
        return rl_torque;
    if (!release_finished_ || command_.failed || !feedback.q.allFinite() || !feedback.dq.allFinite()
        || !feedback.wheel_probe_torque.allFinite() || !rl_torque.allFinite())
        return JointReferenceRecoveryVector6::Zero();
    const Vector6f q = project_feedback(feedback.q).cast<float>();
    const Vector6f dq = feedback.dq.cast<float>();
    Vector6f script;
    script.head<4>() = config_.leg_kp.cast<float>().cwiseProduct(targets_.head<4>() - q.head<4>())
                     - config_.leg_kd.cast<float>().cwiseProduct(dq.head<4>());
    if (phase_ < JointReferenceRecoveryPhase::kBlend)
        script.head<4>() += spring_assist_;
    // Reduce passive damping gain in PLANT for rear-leg starts (avoids 30 Hz chatter while keeping
    // front-leg starts damped at 0.6 so wheels do not freewheel forward before THRUST),
    // and ramp wheel gain over the first 50 ms of THRUST to soften the torque step.
    const bool plant_passive = phase_ == JointReferenceRecoveryPhase::kPlant && push_off_required_
                            && both_legs_rear_ && !wheel_balance_active_;
    const float wheel_gain = plant_passive
        ? 0.15f
        : (phase_ == JointReferenceRecoveryPhase::kThrust && push_off_required_)
              ? 0.6f * std::clamp(phase_elapsed_() / 0.05f, 0.25f, 1.0f)
              : 0.6f;
    script.tail<2>() =
        wheel_gain * (targets_.tail<2>() - dq.tail<2>()) + feedback.wheel_probe_torque.cast<float>();
    script.head<4>() = script.head<4>().cwiseMax(-40.0f).cwiseMin(40.0f);
    script.tail<2>() = script.tail<2>().cwiseMax(-4.5f).cwiseMin(4.5f);
    Vector6f actor = rl_torque.cast<float>();
    actor.head<4>() = actor.head<4>().cwiseMax(-40.0f).cwiseMin(40.0f);
    actor.tail<2>() = actor.tail<2>().cwiseMax(-4.5f).cwiseMin(4.5f);
    const float alpha = static_cast<float>(command_.blend);
    return ((1.0f - alpha) * script + alpha * actor).cast<double>();
}

JointReferenceRecoveryVector6 JointReferenceRecoveryController::project_feedback(
    const JointReferenceRecoveryVector6& q) const {
    const Vector6f raw_q = q.cast<float>();
    Vector6f out;
    for (int i = 0; i < 6; ++i) {
        const float turns = std::nearbyint((canonical_q_[i] - raw_q[i]) / kTau);
        out[i] = turns == 0.0f ? raw_q[i] : raw_q[i] + turns * kTau;
    }
    return out.cast<double>();
}

} // namespace rmcs_core::controller::chassis::wheel_leg
