#include <algorithm>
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
        , velocity_pid_(pid::make_pid_calculator(*this, "velocity_", 8.0, 0.002, 0.0))
        , angle_pid_(pid::make_pid_calculator(*this, "angle_", 20.0, 0.0, 0.0))
        , velocity_filter_(kControlPeriod, 0.0, 0.0, false) {

        angle_per_bullet_ = get_parameter_or("angle_per_bullet", 2 * std::numbers::pi / 6);
        compressed_zero_point_ =
            get_parameter_or("compressed_zero_point", 2 * std::numbers::pi / 6 * 0.5536);
        feed_velocity_max_ = get_parameter_or("feed_velocity_max", 1.0);
        compress_velocity_max_ = get_parameter_or("compress_velocity_max", 0.8);
        torque_limit_ = get_parameter_or("torque_limit", 3.5);
        velocity_pid_.output_max = torque_limit_;
        velocity_pid_.output_min = -torque_limit_;
        get_parameter_or("velocity_integral_max", velocity_pid_.integral_max, 6.0);
        get_parameter_or("velocity_integral_min", velocity_pid_.integral_min, -6.0);

        eject_distance_ = get_parameter_or("eject_distance_bullets", 1.0) * angle_per_bullet_;
        eject_velocity_max_ = get_parameter_or("eject_velocity_max", 3.0);
        eject_timeout_ticks_ = static_cast<int>(get_parameter_or("eject_timeout_ms", 2000.0));
        torque_stall_ticks_limit_ = static_cast<int>(get_parameter_or("torque_stall_ms", 500.0));
        stage_timeout_ticks_limit_ = static_cast<int>(get_parameter_or("stage_timeout_ms", 1000.0));

        const double filter_hz = get_parameter_or("velocity_filter_hz", 20.0);
        const double pole = std::exp(-2.0 * std::numbers::pi * filter_hz * kControlPeriod);
        const double alpha = get_parameter_or("velocity_filter_alpha", 1.0 - pole * pole);
        const double beta = get_parameter_or("velocity_filter_beta", (1.0 - pole) * (1.0 - pole));
        velocity_filter_.set_gains(alpha, beta);

        ignore_heat_limit_ = get_parameter_or("ignore_heat_limit", false);
        auto_aim_shoot_enable_ = get_parameter_or("auto_aim_shoot_enable", false);
        auto_aim_shoot_hold_ticks_ =
            std::max(0, static_cast<int>(get_parameter_or("auto_aim_shoot_hold_ms", 0.0)));

        register_input("/remote/switch/right", switch_right_);
        register_input("/remote/switch/left", switch_left_);
        register_input("/remote/mouse", mouse_);
        register_input("/remote/keyboard", keyboard_);

        register_input("/gimbal/friction_ready", friction_ready_);
        register_input("/gimbal/bullet_fired", bullet_fired_);
        register_input("/gimbal/control_bullet_allowance/limited_by_heat", bullet_allowance_);
        register_input("/gimbal/bullet_feeder/angle", angle_);

        register_input("/gimbal/bullet_feeder/torque", torque_, false);
        register_input("/gimbal/bullet_feeder/max_torque", max_torque_, false);
        register_input("/auto_aim/should_shoot", auto_aim_should_shoot_, false);
        register_input("/auto_aim/single_shoot", auto_aim_single_shoot_, false);

        register_output("/gimbal/bullet_feeder/control_torque", control_torque_, nan_);
        // For compatibility
        register_output("/gimbal/shooter/mode", shoot_mode_, rmcs_msgs::ShootMode::SINGLE);
    }

    void before_updating() override {
        if (!torque_.ready())
            torque_.bind_directly(nan_);
        if (!max_torque_.ready())
            max_torque_.bind_directly(inf_);
        if (!auto_aim_should_shoot_.ready())
            auto_aim_should_shoot_.make_and_bind_directly(false);
        if (!auto_aim_single_shoot_.ready())
            auto_aim_single_shoot_.make_and_bind_directly(false);
    }

    void update() override {
        using namespace rmcs_msgs;
        const auto switch_right = *switch_right_;
        const auto switch_left = *switch_left_;
        const auto mouse = *mouse_;
        const auto keyboard = *keyboard_;

        if ((switch_left == Switch::UNKNOWN || switch_right == Switch::UNKNOWN)
            || (switch_left == Switch::DOWN && switch_right == Switch::DOWN)) {
            reset_all_controls();
            return;
        }

        const double velocity = velocity_filter_.update(*angle_).second;

        if (shot_delay_ticks_ >= 0) {
            ++shot_delay_ticks_;
            if (*bullet_fired_) {
                RCLCPP_WARN(get_logger(), "[fire] shot delay = %d ms", shot_delay_ticks_);
                shot_delay_ticks_ = -1;
            } else if (shot_delay_ticks_ > 2000) {
                RCLCPP_WARN(get_logger(), "[fire] shot delay timeout (>2000 ms)");
                shot_delay_ticks_ = -1;
            }
        }

        if (keyboard.ctrl && !last_keyboard_.r && keyboard.r) {
            low_latency_mode_ = !low_latency_mode_;
            RCLCPP_INFO(get_logger(), "low_latency_mode = %s", low_latency_mode_ ? "ON" : "OFF");
        }

        if (eject_ticks_ > 0) {
            auto_aim_hold_count_ = 0;
            last_auto_aim_confirmed_ = false;
            --eject_ticks_;
            const double retreated = eject_start_angle_ - *angle_;
            if (retreated < eject_distance_ && eject_ticks_ > 0) {
                const double velocity_setpoint =
                    angle_pid_.update((eject_start_angle_ - eject_distance_) - *angle_);
                *control_torque_ = velocity_pid_.update(velocity_setpoint - velocity);
            } else {
                angle_pid_.reset();
                velocity_pid_.reset();
                sync_to_current_angle();
                *control_torque_ = 0.0;
                eject_ticks_ = 0;
                RCLCPP_INFO(
                    get_logger(), "Jamming Solved! retreated=%.2f rad%s", retreated,
                    retreated < eject_distance_ ? " (timeout)" : "");
            }
        } else {
            update_feeding(switch_right, switch_left, mouse, velocity);
        }

        last_switch_right_ = switch_right;
        last_switch_left_ = switch_left;
        last_mouse_ = mouse;
        last_keyboard_ = keyboard;
    }

private:
    enum class Stage { PRELOADING, PRELOADED, COMPRESSING, COMPRESSED, SHOOTING };

    void reset_all_controls() {
        last_switch_right_ = rmcs_msgs::Switch::UNKNOWN;
        last_switch_left_ = rmcs_msgs::Switch::UNKNOWN;
        last_mouse_ = rmcs_msgs::Mouse::zero();
        last_keyboard_ = rmcs_msgs::Keyboard::zero();

        low_latency_mode_ = false;
        stage_ = Stage::PRELOADED;
        last_stage_ = Stage::PRELOADED;
        bullet_fed_count_ = std::numeric_limits<int>::min();
        control_angle_ = nan_;
        eject_ticks_ = 0;
        shot_delay_ticks_ = -1;
        stage_stay_ticks_ = 0;
        torque_stall_ticks_ = 0;
        auto_aim_hold_count_ = 0;
        last_auto_aim_confirmed_ = false;

        set_max_velocity(inf_);
        angle_pid_.reset();
        velocity_pid_.reset();
        velocity_filter_.reset();
        *control_torque_ = nan_;
    }

    void set_max_velocity(double velocity) {
        angle_pid_.output_max = velocity;
        angle_pid_.output_min = -velocity;
    }

    void sync_to_current_angle() {
        control_angle_ = *angle_;
        bullet_fed_count_ =
            static_cast<int>((*angle_ - compressed_zero_point_ - 0.1) / angle_per_bullet_);
        stage_ = Stage::PRELOADED;
        last_stage_ = Stage::PRELOADED;
        set_max_velocity(feed_velocity_max_);
        stage_stay_ticks_ = 0;
        torque_stall_ticks_ = 0;
    }

    void enter_stage(Stage stage, double bullet_offset, double vmax) {
        stage_ = stage;
        control_angle_ =
            compressed_zero_point_ + (bullet_fed_count_ + bullet_offset) * angle_per_bullet_;
        set_max_velocity(vmax);
    }

    bool update_auto_aim_fire(
        rmcs_msgs::Switch switch_right, const rmcs_msgs::Mouse& mouse) {
        if (!auto_aim_shoot_enable_ || low_latency_mode_) {
            auto_aim_hold_count_ = 0;
            last_auto_aim_confirmed_ = false;
            return false;
        }
        const bool ready = *friction_ready_ && switch_right != rmcs_msgs::Switch::DOWN
                        && (stage_ == Stage::PRELOADED || stage_ == Stage::COMPRESSED);
        const bool intent = mouse.right || switch_right == rmcs_msgs::Switch::UP;
        if (intent && *auto_aim_should_shoot_ && ready) {
            if (auto_aim_hold_count_ < auto_aim_shoot_hold_ticks_)
                ++auto_aim_hold_count_;
        } else {
            auto_aim_hold_count_ = 0;
        }
        const bool confirmed =
            *auto_aim_should_shoot_ && auto_aim_hold_count_ >= auto_aim_shoot_hold_ticks_;
        const bool edge_ok =
            !*auto_aim_single_shoot_ || (confirmed && !last_auto_aim_confirmed_);
        last_auto_aim_confirmed_ = confirmed;
        return intent && confirmed && ready && edge_ok;
    }

    void update_feeding(
        rmcs_msgs::Switch switch_right, rmcs_msgs::Switch switch_left,
        const rmcs_msgs::Mouse& mouse, double velocity) {
        using namespace rmcs_msgs;

        if (!*friction_ready_ || std::isnan(control_angle_))
            sync_to_current_angle();

        const bool manual_fire = (!last_mouse_.left && mouse.left)
                              || ((last_switch_left_ == Switch::MIDDLE
                                   || last_switch_left_ == Switch::UP)
                                  && switch_left == Switch::DOWN);
        const bool auto_aim_fire = update_auto_aim_fire(switch_right, mouse);

        if (manual_fire && switch_right == Switch::DOWN)
            RCLCPP_WARN(get_logger(), "[fire] ignored: right switch DOWN (gripper mode)");

        if ((manual_fire || auto_aim_fire) && *friction_ready_ && switch_right != Switch::DOWN
            && stage_ != Stage::SHOOTING && (ignore_heat_limit_ || *bullet_allowance_ > 0)) {
            shot_delay_ticks_ = 0;
            enter_stage(Stage::SHOOTING, 1.2, feed_velocity_max_);
        }

        if (*friction_ready_) {
            const double angle_error_abs = std::abs(control_angle_ - *angle_);
            if (stage_ == Stage::PRELOADING && angle_error_abs < 0.1)
                stage_ = Stage::PRELOADED;
            if (stage_ == Stage::PRELOADED && low_latency_mode_)
                enter_stage(Stage::COMPRESSING, 1.0, compress_velocity_max_);
            if (stage_ == Stage::COMPRESSING && angle_error_abs < 0.1)
                stage_ = Stage::COMPRESSED;
            if (stage_ == Stage::SHOOTING && angle_error_abs < 0.1) {
                ++bullet_fed_count_;
                if (low_latency_mode_)
                    enter_stage(Stage::COMPRESSING, 1.0, compress_velocity_max_);
                else
                    enter_stage(Stage::PRELOADING, 0.5, feed_velocity_max_);
            }
        }

        const double velocity_setpoint = angle_pid_.update(control_angle_ - *angle_);
        *control_torque_ = velocity_pid_.update(velocity_setpoint - velocity);

        if (*friction_ready_)
            update_jam_detection();
    }

    void update_jam_detection() {
        if (last_stage_ == stage_) {
            ++stage_stay_ticks_;
        } else {
            last_stage_ = stage_;
            stage_stay_ticks_ = 0;
        }

        const bool moving = stage_ == Stage::PRELOADING || stage_ == Stage::COMPRESSING
                         || stage_ == Stage::SHOOTING;
        if (moving && stage_stay_ticks_ > stage_timeout_ticks_limit_) {
            enter_jam_protection("stage timeout");
            return;
        }

        const double measured_torque = std::isfinite(*torque_) ? *torque_ : *control_torque_;
        const double torque_ceiling = std::min(torque_limit_, *max_torque_);
        if (torque_ceiling > 0.0 && std::abs(measured_torque) >= 0.9 * torque_ceiling) {
            if (++torque_stall_ticks_ >= torque_stall_ticks_limit_)
                enter_jam_protection("torque stall");
        } else {
            torque_stall_ticks_ = 0;
        }
    }

    void enter_jam_protection(const char* reason) {
        RCLCPP_WARN(get_logger(), "Jammed (%s)! angle=%.3f", reason, *angle_);
        eject_start_angle_ = *angle_;
        eject_ticks_ = std::max(1, eject_timeout_ticks_);
        control_angle_ = nan_;
        *control_torque_ = 0.0;
        shot_delay_ticks_ = -1;
        angle_pid_.reset();
        velocity_pid_.reset();
        set_max_velocity(eject_velocity_max_);
        stage_stay_ticks_ = 0;
        torque_stall_ticks_ = 0;
    }

    static constexpr double nan_ = std::numeric_limits<double>::quiet_NaN();
    static constexpr double inf_ = std::numeric_limits<double>::infinity();
    static constexpr double kControlPeriod = 1.0 / 1000.0;

    double compressed_zero_point_, angle_per_bullet_;
    double feed_velocity_max_, compress_velocity_max_, torque_limit_;
    double eject_distance_, eject_velocity_max_;
    int eject_timeout_ticks_, torque_stall_ticks_limit_, stage_timeout_ticks_limit_;
    int auto_aim_shoot_hold_ticks_;
    bool ignore_heat_limit_, auto_aim_shoot_enable_;

    InputInterface<rmcs_msgs::Switch> switch_right_, switch_left_;
    InputInterface<rmcs_msgs::Mouse> mouse_;
    InputInterface<rmcs_msgs::Keyboard> keyboard_;
    InputInterface<bool> friction_ready_, bullet_fired_;
    InputInterface<int64_t> bullet_allowance_;
    InputInterface<double> angle_, torque_, max_torque_;
    InputInterface<bool> auto_aim_should_shoot_, auto_aim_single_shoot_;

    OutputInterface<double> control_torque_;
    OutputInterface<rmcs_msgs::ShootMode> shoot_mode_;

    rmcs_msgs::Switch last_switch_right_ = rmcs_msgs::Switch::UNKNOWN;
    rmcs_msgs::Switch last_switch_left_ = rmcs_msgs::Switch::UNKNOWN;
    rmcs_msgs::Mouse last_mouse_ = rmcs_msgs::Mouse::zero();
    rmcs_msgs::Keyboard last_keyboard_ = rmcs_msgs::Keyboard::zero();

    pid::PidCalculator velocity_pid_, angle_pid_;
    filter::AlphaBetaAngleFilter velocity_filter_;

    Stage stage_ = Stage::PRELOADED;
    Stage last_stage_ = Stage::PRELOADED;
    bool low_latency_mode_ = false;
    int bullet_fed_count_ = std::numeric_limits<int>::min();
    double control_angle_ = nan_;
    double eject_start_angle_ = 0.0;
    int eject_ticks_ = 0;
    int shot_delay_ticks_ = -1;
    int stage_stay_ticks_ = 0;
    int torque_stall_ticks_ = 0;
    int auto_aim_hold_count_ = 0;
    bool last_auto_aim_confirmed_ = false;
};

} // namespace rmcs_core::controller::shooting

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::shooting::BulletFeederController42mm, rmcs_executor::Component)
