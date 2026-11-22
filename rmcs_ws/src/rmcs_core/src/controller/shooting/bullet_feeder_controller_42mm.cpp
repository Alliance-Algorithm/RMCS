#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>

#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/keyboard.hpp>
#include <rmcs_msgs/mouse.hpp>
#include <rmcs_msgs/shoot_mode.hpp>
#include <rmcs_msgs/switch.hpp>

#include "controller/pid/pid_calculator.hpp"
#include "filter/alpha_beta_angle_filter.hpp"

namespace rmcs_core::controller::shooting {

class BulletFeederController42mm
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    BulletFeederController42mm()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true))
        , logger_(get_logger())
        , should_shoot_logger_(logger_.get_child("should_shoot"))
        , compressed_zero_point_(
              get_parameter_or("compressed_zero_point", 2 * std::numbers::pi / 6 * 0.5536))
        , angle_per_bullet_(get_parameter_or("angle_per_bullet", 2 * std::numbers::pi / 6))
        , feed_velocity_max_(get_parameter_or("feed_velocity_max", 1.0))
        , compress_velocity_max_(get_parameter_or("compress_velocity_max", 0.8))
        , torque_limit_(get_parameter_or("torque_limit", 3.5))
        , eject_distance_(get_parameter_or("eject_distance_bullets", 1.0) * angle_per_bullet_)
        , eject_velocity_max_(get_parameter_or("eject_velocity_max", 3.0))
        , eject_timeout_ticks_(static_cast<int>(get_parameter_or("eject_timeout_ms", 2000.0)))
        , torque_stall_ticks_(static_cast<int>(get_parameter_or("torque_stall_ms", 500.0)))
        , stage_timeout_ticks_(static_cast<int>(get_parameter_or("stage_timeout_ms", 1000.0)))
        , feed_log_period_ticks_(static_cast<int>(get_parameter_or("feed_log_period_ms", 200.0)))
        , auto_aim_shoot_hold_ticks_(
              std::max(0, static_cast<int>(get_parameter_or("auto_aim_shoot_hold_ms", 0.0))))
        , ignore_heat_limit_(get_parameter_or("ignore_heat_limit", false))
        , auto_aim_shoot_enable_(get_parameter_or("auto_aim_shoot_enable", false))
        , should_shoot_log_enable_(get_parameter_or("should_shoot_log_enable", true))
        , velocity_pid_(pid::make_pid_calculator(*this, "velocity_", 8.0, 0.002, 0.0))
        , angle_pid_(pid::make_pid_calculator(*this, "angle_", 20.0, 0.0, 0.0))
        , velocity_filter_(make_velocity_filter()) {

        get_parameter_or("velocity_integral_max", velocity_pid_.integral_max, 6.0);
        get_parameter_or("velocity_integral_min", velocity_pid_.integral_min, -6.0);
        velocity_pid_.output_max = torque_limit_;
        velocity_pid_.output_min = -torque_limit_;

        register_input("/remote/switch/right", switch_right_);
        register_input("/remote/switch/left", switch_left_);
        register_input("/remote/mouse", mouse_);
        register_input("/remote/keyboard", keyboard_);

        register_input("/gimbal/friction_ready", friction_ready_);
        register_input("/gimbal/friction_jammed", friction_jammed_, false);
        register_input("/gimbal/bullet_fired", bullet_fired_);
        register_input("/gimbal/control_bullet_allowance/limited_by_heat", bullet_allowance_);

        register_input("/auto_aim/should_shoot", auto_aim_should_shoot_, false);
        register_input("/auto_aim/single_shoot", auto_aim_single_shoot_, false);

        register_input("/gimbal/bullet_feeder/angle", angle_);
        register_input("/gimbal/bullet_feeder/velocity", velocity_);
        register_input("/gimbal/bullet_feeder/torque", torque_, false);
        register_input("/gimbal/bullet_feeder/online", online_, false);

        register_output("/gimbal/bullet_feeder/control_torque", control_torque_, nan_);
        // For compatibility
        register_output("/gimbal/shooter/mode", shoot_mode_, rmcs_msgs::ShootMode::SINGLE);
    }

    void before_updating() override {
        if (!friction_jammed_.ready())
            friction_jammed_.make_and_bind_directly(false);
        if (!auto_aim_should_shoot_.ready())
            auto_aim_should_shoot_.make_and_bind_directly(false);
        if (!auto_aim_single_shoot_.ready())
            auto_aim_single_shoot_.make_and_bind_directly(false);
        if (!torque_.ready())
            torque_.bind_directly(nan_);
        if (!online_.ready())
            online_.make_and_bind_directly(true);
    }

    void update() override {
        const auto switch_right = *switch_right_;
        const auto switch_left = *switch_left_;
        const auto mouse = *mouse_;
        const auto keyboard = *keyboard_;
        const auto now = std::chrono::steady_clock::now();

        if (fire_delay_pending_) {
            const double elapsed_ms =
                std::chrono::duration<double, std::milli>(now - fire_command_time_).count();
            if (*bullet_fired_) {
                RCLCPP_INFO(logger_, "[fire] shot delay=%.2f ms", elapsed_ms);
                fire_delay_pending_ = false;
            } else if (elapsed_ms > 2000.0) {
                RCLCPP_WARN(
                    logger_, "[fire] shot delay timeout: no friction decel within %.0f ms",
                    elapsed_ms);
                fire_delay_pending_ = false;
            }
        }

        const double dt = has_last_filter_time_
                            ? std::chrono::duration<double>(now - last_filter_time_).count()
                            : kControlPeriod;
        last_filter_time_ = now;
        has_last_filter_time_ = true;
        const bool valid_dt = dt > 1e-4 && dt < 0.1;
        if (!valid_dt)
            velocity_filter_.reset();
        estimated_velocity_ =
            velocity_filter_.update(*angle_, valid_dt ? dt : kControlPeriod).second;

        const bool manual_fire = (!last_mouse_.left && mouse.left)
                              || ((last_switch_left_ == rmcs_msgs::Switch::MIDDLE
                                   || last_switch_left_ == rmcs_msgs::Switch::UP)
                                  && switch_left == rmcs_msgs::Switch::DOWN);

        // 自瞄自动拨弹门控：需同时满足开火意图、拨弹盘就绪且
        // /auto_aim/should_shoot 连续保持 hold_ticks 后才允许触发
        const bool auto_aim_intent = mouse.right || switch_right == rmcs_msgs::Switch::UP;
        const bool current_auto_shoot = *auto_aim_should_shoot_;
        update_should_shoot_monitor(current_auto_shoot, now);
        const bool stage_ready_for_auto_shoot =
            !ejecting_ && *friction_ready_
            && (shoot_stage_ == ShootStage::PRELOADED || shoot_stage_ == ShootStage::COMPRESSED);
        if (auto_aim_intent && current_auto_shoot && stage_ready_for_auto_shoot) {
            if (auto_aim_shoot_hold_count_ < auto_aim_shoot_hold_ticks_) {
                ++auto_aim_shoot_hold_count_;
            }
        } else {
            auto_aim_shoot_hold_count_ = 0;
        }
        const bool auto_aim_shoot_confirmed =
            current_auto_shoot && (auto_aim_shoot_hold_count_ >= auto_aim_shoot_hold_ticks_);
        const bool auto_aim_edge_ok = !*auto_aim_single_shoot_
                                   || (auto_aim_shoot_confirmed && !last_auto_aim_shoot_confirmed_);
        const bool auto_aim_fire = auto_aim_shoot_enable_ && auto_aim_intent
                                && auto_aim_shoot_confirmed && stage_ready_for_auto_shoot
                                && auto_aim_edge_ok;
        const bool fire_command = manual_fire || auto_aim_fire;

        using namespace rmcs_msgs;
        if ((switch_left == Switch::UNKNOWN || switch_right == Switch::UNKNOWN)
            || (switch_left == Switch::DOWN && switch_right == Switch::DOWN)) {
            if (manual_fire)
                RCLCPP_WARN(
                    logger_, "[fire] ignored: %s",
                    (switch_left == Switch::UNKNOWN || switch_right == Switch::UNKNOWN)
                        ? "remote switch UNKNOWN"
                        : "emergency stop");
            reset_all_controls();
        } else {
            if (keyboard.ctrl && !last_keyboard_.r && keyboard.r)
                low_latency_mode_ = !low_latency_mode_;

            if (ejecting_)
                update_eject(manual_fire);
            else
                update_feeding(switch_right, fire_command, manual_fire, now);

            last_switch_right_ = switch_right;
            last_switch_left_ = switch_left;
            last_mouse_ = mouse;
            last_keyboard_ = keyboard;
            last_auto_aim_shoot_confirmed_ = auto_aim_shoot_confirmed;
        }

        log_status();
    }

private:
    enum class ShootStage { PRELOADING, PRELOADED, COMPRESSING, COMPRESSED, SHOOTING };

    void reset_all_controls() {
        last_switch_right_ = rmcs_msgs::Switch::UNKNOWN;
        last_switch_left_ = rmcs_msgs::Switch::UNKNOWN;
        last_mouse_ = rmcs_msgs::Mouse::zero();
        last_keyboard_ = rmcs_msgs::Keyboard::zero();

        low_latency_mode_ = false;
        shoot_stage_ = last_shoot_stage_ = ShootStage::PRELOADED;
        stage_stay_count_ = torque_stall_count_ = 0;
        bullet_fed_count_ = std::numeric_limits<int>::min();

        control_angle_ = nan_;
        velocity_setpoint_ = 0.0;
        angle_pid_.output_max = inf_;
        angle_pid_.output_min = -inf_;

        velocity_pid_.reset();
        angle_pid_.reset();
        *control_torque_ = nan_;

        ejecting_ = false;
        cool_down_ = 0;
        auto_aim_shoot_hold_count_ = 0;
        last_auto_aim_shoot_confirmed_ = false;
        fire_delay_pending_ = false;
        fire_command_time_ = {};
    }

    void update_eject(bool fire_command) {
        if (fire_command)
            RCLCPP_WARN(logger_, "[fire] ignored: jam recovery in progress");

        --cool_down_;
        const double retreated = eject_start_angle_ - *angle_;
        const bool timeout = cool_down_ <= 0;

        if (retreated < eject_distance_ && !timeout) {
            velocity_setpoint_ =
                angle_pid_.update((eject_start_angle_ - eject_distance_) - *angle_);
            *control_torque_ = velocity_pid_.update(velocity_setpoint_ - estimated_velocity_);
            return;
        }

        *control_torque_ = 0.0;
        velocity_setpoint_ = 0.0;
        angle_pid_.reset();
        velocity_pid_.reset();
        ejecting_ = false;
        control_angle_ = nan_;
        RCLCPP_INFO(
            logger_, "Jamming Solved! retreated=%.2f rad%s", retreated,
            timeout ? " (timeout)" : "");
    }

    void update_feeding(
        rmcs_msgs::Switch switch_right, bool fire_command, bool manual_fire,
        std::chrono::steady_clock::time_point now) {
        if (!*friction_ready_ || std::isnan(control_angle_)) {
            control_angle_ = *angle_;
            shoot_stage_ = last_shoot_stage_ = ShootStage::PRELOADED;
            stage_stay_count_ = torque_stall_count_ = 0;
            angle_pid_.output_max = feed_velocity_max_;
            angle_pid_.output_min = -feed_velocity_max_;
            bullet_fed_count_ =
                static_cast<int>((*angle_ - compressed_zero_point_ - 0.1) / angle_per_bullet_);
        }

        if (fire_command) {
            if (switch_right == rmcs_msgs::Switch::DOWN) {
                RCLCPP_WARN(logger_, "[fire] ignored: right switch DOWN (gripper mode)");
            } else if (!*friction_ready_) {
                RCLCPP_WARN(
                    logger_, "[fire] ignored: friction_ready=0 (jammed=%d)",
                    static_cast<int>(*friction_jammed_));
            } else if (!ignore_heat_limit_ && *bullet_allowance_ <= 0) {
                if (manual_fire) {
                    RCLCPP_WARN(
                        logger_, "[fire] ignored: heat allowance=%ld",
                        static_cast<long>(*bullet_allowance_));
                }
            } else {
                set_stage(ShootStage::SHOOTING, "SHOOTING", 1.2, feed_velocity_max_);
                fire_command_time_ = now;
                fire_delay_pending_ = true;
                RCLCPP_INFO(
                    logger_,
                    "[fire] command accepted (%s, allow=%ld%s), waiting for friction decel",
                    manual_fire ? "manual" : "auto_aim", static_cast<long>(*bullet_allowance_),
                    ignore_heat_limit_ ? ", heat ignored" : "");
            }
        }

        if (*friction_ready_) {
            const double angle_error_abs = std::abs(control_angle_ - *angle_);
            switch (shoot_stage_) {
            case ShootStage::PRELOADING:
                if (angle_error_abs < 0.1)
                    set_stage(ShootStage::PRELOADED, "PRELOADED");
                break;
            case ShootStage::PRELOADED:
                if (low_latency_mode_)
                    set_stage(ShootStage::COMPRESSING, "COMPRESSING", 1.0, compress_velocity_max_);
                break;
            case ShootStage::COMPRESSING:
                if (angle_error_abs < 0.1)
                    set_stage(ShootStage::COMPRESSED, "COMPRESSED");
                break;
            case ShootStage::COMPRESSED: break;
            case ShootStage::SHOOTING:
                if (angle_error_abs < 0.1) {
                    ++bullet_fed_count_;
                    set_stage(ShootStage::PRELOADING, "PRELOADING", 0.5, feed_velocity_max_);
                }
                break;
            }

            if (last_shoot_stage_ == shoot_stage_) {
                ++stage_stay_count_;
            } else {
                last_shoot_stage_ = shoot_stage_;
                stage_stay_count_ = 0;
            }
        }

        velocity_setpoint_ = angle_pid_.update(control_angle_ - *angle_);
        *control_torque_ = velocity_pid_.update(velocity_setpoint_ - estimated_velocity_);

        if (*friction_ready_)
            update_jam_detection();
    }

    void set_stage(ShootStage stage, const char* name) {
        RCLCPP_INFO(logger_, "%s", name);
        shoot_stage_ = stage;
    }

    void set_stage(ShootStage stage, const char* name, double bullet_offset, double velocity_max) {
        RCLCPP_INFO(logger_, "%s", name);
        shoot_stage_ = stage;
        control_angle_ =
            compressed_zero_point_ + (bullet_fed_count_ + bullet_offset) * angle_per_bullet_;
        angle_pid_.output_max = velocity_max;
        angle_pid_.output_min = -velocity_max;
    }

    void update_jam_detection() {
        if (torque_limit_ > 0.0 && std::abs(*control_torque_) >= 0.9 * torque_limit_) {
            if (torque_stall_count_ >= torque_stall_ticks_) {
                RCLCPP_WARN(
                    logger_, "JAM[t%.3f] torque saturated, count=%d", *angle_, torque_stall_count_);
                enter_jam_protection();
                return;
            }
            ++torque_stall_count_;
        } else {
            torque_stall_count_ = 0;
        }

        if ((shoot_stage_ == ShootStage::PRELOADING || shoot_stage_ == ShootStage::COMPRESSING
             || shoot_stage_ == ShootStage::SHOOTING)
            && stage_stay_count_ > stage_timeout_ticks_) {
            RCLCPP_WARN(logger_, "JAM[t%.3f] stage timeout, stay=%d", *angle_, stage_stay_count_);
            enter_jam_protection();
        }
    }

    void enter_jam_protection() {
        ejecting_ = true;
        eject_start_angle_ = *angle_;
        cool_down_ = std::max(1, eject_timeout_ticks_);

        control_angle_ = nan_;
        velocity_setpoint_ = 0.0;
        *control_torque_ = 0.0;
        torque_stall_count_ = stage_stay_count_ = 0;
        angle_pid_.reset();
        velocity_pid_.reset();
        angle_pid_.output_max = eject_velocity_max_;
        angle_pid_.output_min = -eject_velocity_max_;
    }

    void update_should_shoot_monitor(
        bool current_auto_shoot, std::chrono::steady_clock::time_point now) {
        if (!should_shoot_log_enable_)
            return;

        if (!should_shoot_monitor_.initialized) {
            should_shoot_monitor_.initialized = true;
            should_shoot_monitor_.last_state = current_auto_shoot;
            if (current_auto_shoot) {
                should_shoot_monitor_.has_rising = true;
                should_shoot_monitor_.last_rising_time = now;
                should_shoot_monitor_.cycle_index = 1;
                RCLCPP_INFO(should_shoot_logger_, "[#1] RISING (false -> true, initial)");
            }
            return;
        }

        if (current_auto_shoot == should_shoot_monitor_.last_state)
            return;

        if (current_auto_shoot) {
            if (should_shoot_monitor_.has_falling) {
                should_shoot_monitor_.last_false_ms =
                    std::chrono::duration<double, std::milli>(
                        now - should_shoot_monitor_.last_falling_time)
                        .count();
                should_shoot_monitor_.has_last_false_duration = true;
            }
            ++should_shoot_monitor_.cycle_index;
            should_shoot_monitor_.has_rising = true;
            should_shoot_monitor_.last_rising_time = now;

            if (should_shoot_monitor_.has_last_true_duration
                && should_shoot_monitor_.has_last_false_duration) {
                RCLCPP_INFO(
                    should_shoot_logger_,
                    "[#%llu] RISING (false -> true) | last cycle: true=%.2f ms, "
                    "false=%.2f ms, total=%.2f ms",
                    static_cast<unsigned long long>(should_shoot_monitor_.cycle_index),
                    should_shoot_monitor_.last_true_ms, should_shoot_monitor_.last_false_ms,
                    should_shoot_monitor_.last_true_ms + should_shoot_monitor_.last_false_ms);
            } else {
                RCLCPP_INFO(
                    should_shoot_logger_, "[#%llu] RISING (false -> true)",
                    static_cast<unsigned long long>(should_shoot_monitor_.cycle_index));
            }
        } else {
            if (should_shoot_monitor_.has_rising) {
                should_shoot_monitor_.last_true_ms =
                    std::chrono::duration<double, std::milli>(
                        now - should_shoot_monitor_.last_rising_time)
                        .count();
                should_shoot_monitor_.has_last_true_duration = true;
            }
            should_shoot_monitor_.has_falling = true;
            should_shoot_monitor_.last_falling_time = now;

            if (should_shoot_monitor_.has_last_true_duration
                && should_shoot_monitor_.has_last_false_duration) {
                RCLCPP_INFO(
                    should_shoot_logger_,
                    "[#%llu] FALLING (true -> false) | true=%.2f ms, prev_false=%.2f ms, "
                    "total=%.2f ms",
                    static_cast<unsigned long long>(should_shoot_monitor_.cycle_index),
                    should_shoot_monitor_.last_true_ms, should_shoot_monitor_.last_false_ms,
                    should_shoot_monitor_.last_true_ms + should_shoot_monitor_.last_false_ms);
            } else if (should_shoot_monitor_.has_last_true_duration) {
                RCLCPP_INFO(
                    should_shoot_logger_, "[#%llu] FALLING (true -> false) | true=%.2f ms",
                    static_cast<unsigned long long>(should_shoot_monitor_.cycle_index),
                    should_shoot_monitor_.last_true_ms);
            } else {
                RCLCPP_INFO(
                    should_shoot_logger_, "[#%llu] FALLING (true -> false)",
                    static_cast<unsigned long long>(should_shoot_monitor_.cycle_index));
            }
        }

        should_shoot_monitor_.last_state = current_auto_shoot;
    }

    void log_status() {
        if (feed_log_period_ticks_ <= 0 || ++feed_log_tick_ < feed_log_period_ticks_)
            return;
        feed_log_tick_ = 0;

        static constexpr const char* kStageNames[] = {
            "PRELOADING", "PRELOADED", "COMPRESSING", "COMPRESSED", "SHOOTING"};
        const char* stage = std::isnan(*control_torque_) ? "DISABLED"
                          : ejecting_ ? "EJECTING"
                                      : kStageNames[static_cast<int>(shoot_stage_)];
        const double target = ejecting_ ? eject_start_angle_ - eject_distance_ : control_angle_;
        const double error = std::isnan(target) ? nan_ : target - *angle_;

        RCLCPP_INFO(
            logger_,
            "[feed] stg=%-11s on=%d tgt=%+.3f act=%+.3f err=%+.3f vel=%+.2f mvel=%+.2f "
            "vsp=%+.2f trq=%+.3f mtrq=%+.3f frdy=%d allow=%ld",
            stage, static_cast<int>(*online_), target, *angle_, error, estimated_velocity_,
            *velocity_, velocity_setpoint_, *control_torque_, *torque_,
            static_cast<int>(*friction_ready_), static_cast<long>(*bullet_allowance_));
    }

    filter::AlphaBetaAngleFilter make_velocity_filter() {
        const double filter_hz = get_parameter_or("velocity_filter_hz", 20.0);
        const double pole = std::exp(-2.0 * std::numbers::pi * filter_hz * kControlPeriod);
        const double alpha = get_parameter_or("velocity_filter_alpha", 1.0 - pole * pole);
        const double beta = get_parameter_or("velocity_filter_beta", (1.0 - pole) * (1.0 - pole));
        return {kControlPeriod, alpha, beta, false};
    }

    static constexpr double nan_ = std::numeric_limits<double>::quiet_NaN();
    static constexpr double inf_ = std::numeric_limits<double>::infinity();
    static constexpr double kControlPeriod = 1.0 / 1000.0;

    rclcpp::Logger logger_;
    rclcpp::Logger should_shoot_logger_;

    const double compressed_zero_point_;
    const double angle_per_bullet_;
    const double feed_velocity_max_;
    const double compress_velocity_max_;
    const double torque_limit_;
    const double eject_distance_;
    const double eject_velocity_max_;
    const int eject_timeout_ticks_;
    const int torque_stall_ticks_;
    const int stage_timeout_ticks_;
    const int feed_log_period_ticks_;
    const int auto_aim_shoot_hold_ticks_;
    const bool ignore_heat_limit_;
    const bool auto_aim_shoot_enable_;
    const bool should_shoot_log_enable_;

    InputInterface<bool> friction_ready_;
    InputInterface<bool> friction_jammed_;
    InputInterface<bool> bullet_fired_;
    InputInterface<int64_t> bullet_allowance_;
    InputInterface<bool> auto_aim_should_shoot_;
    InputInterface<bool> auto_aim_single_shoot_;

    InputInterface<rmcs_msgs::Switch> switch_right_;
    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<rmcs_msgs::Mouse> mouse_;
    InputInterface<rmcs_msgs::Keyboard> keyboard_;

    rmcs_msgs::Switch last_switch_right_ = rmcs_msgs::Switch::UNKNOWN;
    rmcs_msgs::Switch last_switch_left_ = rmcs_msgs::Switch::UNKNOWN;
    rmcs_msgs::Mouse last_mouse_ = rmcs_msgs::Mouse::zero();
    rmcs_msgs::Keyboard last_keyboard_ = rmcs_msgs::Keyboard::zero();
    bool low_latency_mode_ = false;

    InputInterface<double> angle_;
    InputInterface<double> velocity_;
    InputInterface<double> torque_;
    InputInterface<bool> online_;

    pid::PidCalculator velocity_pid_;
    pid::PidCalculator angle_pid_;
    OutputInterface<double> control_torque_;
    OutputInterface<rmcs_msgs::ShootMode> shoot_mode_;

    ShootStage shoot_stage_ = ShootStage::PRELOADED;
    ShootStage last_shoot_stage_ = ShootStage::PRELOADED;
    int stage_stay_count_ = 0;
    int torque_stall_count_ = 0;
    int auto_aim_shoot_hold_count_ = 0;
    bool last_auto_aim_shoot_confirmed_ = false;

    int bullet_fed_count_ = std::numeric_limits<int>::min();
    double control_angle_ = nan_;
    double velocity_setpoint_ = 0.0;

    filter::AlphaBetaAngleFilter velocity_filter_;
    double estimated_velocity_ = 0.0;
    bool has_last_filter_time_ = false;
    std::chrono::steady_clock::time_point last_filter_time_{};

    bool ejecting_ = false;
    double eject_start_angle_ = 0.0;
    int cool_down_ = 0;

    struct ShouldShootMonitor {
        bool initialized = false;
        bool last_state = false;
        bool has_rising = false;
        bool has_falling = false;
        bool has_last_true_duration = false;
        bool has_last_false_duration = false;
        uint64_t cycle_index = 0;
        std::chrono::steady_clock::time_point last_rising_time{};
        std::chrono::steady_clock::time_point last_falling_time{};
        double last_true_ms = 0.0;
        double last_false_ms = 0.0;
    } should_shoot_monitor_;

    std::chrono::steady_clock::time_point fire_command_time_{};
    bool fire_delay_pending_ = false;
    int feed_log_tick_ = 0;
};

} // namespace rmcs_core::controller::shooting

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::shooting::BulletFeederController42mm, rmcs_executor::Component)
