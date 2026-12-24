#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <format>
#include <limits>
#include <memory>
#include <string>
#include <utility>

#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>
#include <librmcs/board/rmcs_board_lite.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/board_clock.hpp>
#include <rmcs_msgs/imu_snapshot.hpp>
#include <rmcs_msgs/serial_interface.hpp>
#include <rmcs_msgs/switch.hpp>
#include <rmcs_utility/ring_buffer.hpp>
#include <rmcs_utility/thread_config.hpp>
#include <std_msgs/msg/int32.hpp>

#include "hardware/device/JimiDynamic.hpp"
#include "hardware/device/bmi088.hpp"
#include "hardware/device/bmi088_ekf.hpp"
#include "hardware/device/board_clock_lifter.hpp"
#include "hardware/device/can_packet.hpp"
#include "hardware/device/dji_motor.hpp"
#include "hardware/device/dm_motor.hpp"
#include "hardware/device/dr16.hpp"
#include "hardware/device/encorder.hpp"
#include "hardware/device/lk_motor.hpp"
#include "hardware/device/remote_control.hpp"

namespace rmcs_core::hardware {

namespace {

auto make_usb_event_thread_options(const rclcpp::Logger& logger, const char* thread_name) {
    const rmcs_utility::ThreadConfig rt_config{
        std::format("name={};policy=fifo;priority=80", thread_name)};
    const rmcs_utility::ThreadConfig fallback_config{
        std::format("name={};policy=other;nice=-10", thread_name)};
    return librmcs::board::bind_advanced_options(
        [logger, rt_config, fallback_config, thread_name]() noexcept {
            try {
                if (const auto result = rt_config.apply_to_current_thread(); result) {
                    RCLCPP_INFO(
                        logger, "USB event thread '%s' set to SCHED_FIFO priority 80", thread_name);
                    return;
                } else {
                    RCLCPP_WARN(
                        logger,
                        "USB event thread '%s' failed to set SCHED_FIFO (%s), falling back to "
                        "nice -10",
                        thread_name, result.error().c_str());
                }

                if (const auto result = fallback_config.apply_to_current_thread(); result) {
                    RCLCPP_INFO(
                        logger, "USB event thread '%s' set to SCHED_OTHER nice -10", thread_name);
                } else {
                    RCLCPP_WARN(
                        logger, "USB event thread '%s' failed to set nice -10 (%s)", thread_name,
                        result.error().c_str());
                }
            } catch (...) {}
        });
}

} // namespace

class Tank
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    Tank()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , tank_command_(create_partner_component<TankCommand>("tank_command_", *this))
        , chassis_board_(
              *this, *tank_command_, get_parameter("board_serial_chassis_board").as_string())
        , arm_board_(*this, *tank_command_, get_parameter("board_serial_arm_board").as_string())
        , shooting_board_(
              *this, *tank_command_, get_parameter("board_serial_shooting_board").as_string()) {
        remote_control_ = std::make_unique<device::RemoteControl>(*this, shooting_board_.dr16_);
        calibrate_subscription_ = create_subscription<std_msgs::msg::Int32>(
            "/calibrate", rclcpp::QoS{0}, [this](std_msgs::msg::Int32::UniquePtr&& msg) {
                calibrate_subscription_callback(std::move(msg));
            });
    }

    ~Tank() override = default;

    void update() override {
        chassis_board_.update();
        arm_board_.update();
        shooting_board_.update();
        shooting_board_.tf_
            ->set_state<rmcs_description::GimbalCenterLink, rmcs_description::YawLink>(
                arm_board_.top_yaw_.angle());
        remote_control_->update();
    }

    void command() {
        chassis_board_.command(shooting_board_.dr16_);
        arm_board_.command(shooting_board_.dr16_);
        shooting_board_.command();
    }

private:
    void calibrate_subscription_callback(std_msgs::msg::Int32::UniquePtr) {
        RCLCPP_INFO(
            get_logger(),
            "\nsteering_left_front:%d\nsteering_left_back:%d\nsteering_right_back:%d\nsteering_"
            "right_"
            "front:%d",
            chassis_board_.steering_motor_[0].calibrate_zero_point(),
            chassis_board_.steering_motor_[1].calibrate_zero_point(),
            chassis_board_.steering_motor_[2].calibrate_zero_point(),
            chassis_board_.steering_motor_[3].calibrate_zero_point());
        RCLCPP_INFO(
            get_logger(),
            "\njoint_1:%ld\njoint_2:%ld\njoint_3:%ld\njoint_4:%ld\njoint_5:%ld\njoint_6:%ld\n"
            "joint_7:%ld\ngripper:%ld",
            arm_board_.joint1_.calibrate_zero_point(), arm_board_.encoder_.calibrate_zero_point(),
            arm_board_.joint3_.calibrate_zero_point(), arm_board_.joint4_.calibrate_zero_point(),
            arm_board_.joint5_.calibrate_zero_point(), arm_board_.joint6_.calibrate_zero_point(),
            arm_board_.joint7_.calibrate_zero_point(), arm_board_.gripper_.calibrate_zero_point());
        RCLCPP_INFO(
            get_logger(), "\nbottom_yaw:%ld\ntop_yaw:%ld\npitch:%ld\nbullet_feeder:%ld",
            chassis_board_.bottom_yaw_.calibrate_zero_point(),
            arm_board_.top_yaw_.calibrate_zero_point(),
            shooting_board_.pitch_.calibrate_zero_point(),
            shooting_board_.bullet_feeder_.calibrate_zero_point());
    }

    class TankCommand : public rmcs_executor::Component {
    public:
        explicit TankCommand(Tank& tank)
            : tank_(tank) {}

        void update() override { tank_.command(); }

    private:
        Tank& tank_;
    };

    class ChassisBoard final
        : public librmcs::board::RmcsBoardLite::Callback
        , rclcpp::Node {
    public:
        friend class Tank;

        explicit ChassisBoard(
            Tank& tank, TankCommand& tank_command, const std::string& serial_filter)
            : rclcpp::Node{"chassis_board"}
            , bmi088_(1000, 0.2, 0)
            , steering_motor_(
                  {tank, tank_command, "/chassis/steering/left_front"},
                  {tank, tank_command, "/chassis/steering/left_back"},
                  {tank, tank_command, "/chassis/steering/right_back"},
                  {tank, tank_command, "/chassis/steering/right_front"})
            , wheel_motor_(
                  {tank, tank_command, "/chassis/wheel/left_front"},
                  {tank, tank_command, "/chassis/wheel/left_back"},
                  {tank, tank_command, "/chassis/wheel/right_back"},
                  {tank, tank_command, "/chassis/wheel/right_front"})
            , lift_motor_(
                  {tank, tank_command, "/chassis/lift/left_front"},
                  {tank, tank_command, "/chassis/lift/left_back"},
                  {tank, tank_command, "/chassis/lift/right_back"},
                  {tank, tank_command, "/chassis/lift/right_front"})
            , bottom_yaw_(tank, tank_command, "/gimbal/bottom_yaw") {

            auto zero_point = [&tank](const char* name) {
                return static_cast<int>(tank.get_parameter(name).as_int());
            };

            steering_motor_[0].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kGM6020, 1}
                    .set_reversed()
                    .set_encoder_zero_point(zero_point("steering_left_front_zero_point")));
            steering_motor_[1].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kGM6020, 1}
                    .set_reversed()
                    .set_encoder_zero_point(zero_point("steering_left_back_zero_point")));
            steering_motor_[2].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kGM6020, 1}
                    .set_reversed()
                    .set_encoder_zero_point(zero_point("steering_right_back_zero_point")));
            steering_motor_[3].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kGM6020, 1}
                    .set_reversed()
                    .set_encoder_zero_point(zero_point("steering_right_front_zero_point")));

            wheel_motor_[0].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 1}
                    .set_reversed()
                    .set_reduction_ratio(2232. / 169.));
            wheel_motor_[1].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 1}
                    .set_reversed()
                    .set_reduction_ratio(2232. / 169.));
            wheel_motor_[2].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 1}
                    .set_reversed()
                    .set_reduction_ratio(2232. / 169.));
            wheel_motor_[3].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 1}
                    .set_reversed()
                    .set_reduction_ratio(2232. / 169.));

            lift_motor_[0].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 2}
                    .set_reversed()
                    .enable_multi_turn_angle()
                    .set_reduction_ratio(27.));
            lift_motor_[1].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 2}
                    .set_reversed()
                    .enable_multi_turn_angle()
                    .set_reduction_ratio(27.));
            lift_motor_[2].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 2}
                    .set_reversed()
                    .enable_multi_turn_angle()
                    .set_reduction_ratio(27.));
            lift_motor_[3].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 2}
                    .set_reversed()
                    .enable_multi_turn_angle()
                    .set_reduction_ratio(27.));

            bottom_yaw_.configure(
                device::DMMotor::Config{device::DMMotor::Type::kDM8009}.set_encoder_zero_point(
                    zero_point("bottom_yaw_zero_point")));

            tank.register_output("/chassis/yaw_imu_velocity", yaw_imu_velocity_, NAN);
            tank.register_output("/chassis/yaw_imu_angle", yaw_imu_angle_, NAN);
            tank.register_output("/chassis/pitch_imu_velocity", pitch_imu_velocity_, NAN);
            tank.register_output("/chassis/pitch_imu_angle", pitch_imu_angle_, NAN);
            tank.register_output("/chassis/roll_imu_velocity", roll_imu_velocity_, NAN);
            tank.register_output("/chassis/roll_imu_angle", roll_imu_angle_, NAN);

            bmi088_.set_coordinate_mapping(
                [](double x, double y, double z) { return std::make_tuple(+y, -x, +z); });

            board_ = std::make_unique<librmcs::board::RmcsBoardLite>(
                *this, serial_filter, make_usb_event_thread_options(get_logger(), "usb_chassis"));
        }
        ~ChassisBoard() final {
            if (!board_)
                return;
            try {
                auto tx = board_->start_transmit();
                tx.can_transmit(
                    Spec::kCans.kCan2,
                    {
                        .can_id = 0x001,
                        .can_data = bottom_yaw_.generate_disable_command().as_bytes(),
                    });
            } catch (...) {}
        }

        void update() {
            update_imu();
            update_motor();
        }
        void command(const device::Dr16& dr16) {
            const bool bottom_yaw_enabled = dm_enable(dr16);
            auto tx = board_->start_transmit();

            for (std::size_t i = 0; i < Spec::kCans.size(); i++) {
                const auto& can_channel = Spec::kCans[i];
                tx.can_transmit(
                    can_channel, {
                                     .can_id = 0x1FE,
                                     .can_data =
                                         device::CanPacket8{
                                             steering_motor_[i].generate_command(),
                                             device::CanPacket8::PaddingQuarter{},
                                             device::CanPacket8::PaddingQuarter{},
                                             device::CanPacket8::PaddingQuarter{}}
                                             .as_bytes(),
                                 });
                tx.can_transmit(
                    can_channel, {
                                     .can_id = 0x200,
                                     .can_data =
                                         device::CanPacket8{
                                             wheel_motor_[i].generate_command(),
                                             lift_motor_[i].generate_command(),
                                             device::CanPacket8::PaddingQuarter{},
                                             device::CanPacket8::PaddingQuarter{}}
                                             .as_bytes(),
                                 });
            }

            if (bottom_yaw_enabled) {
                tx.can_transmit(
                    Spec::kCans.kCan2,
                    {
                        .can_id = 0x001,
                        .can_data = bottom_yaw_.generate_torque_command().as_bytes(),
                    });
            }
        }

    private:
        void update_imu() {
            bmi088_.update_status();

            const double q0 = bmi088_.q0();
            const double q1 = bmi088_.q1();
            const double q2 = bmi088_.q2();
            const double q3 = bmi088_.q3();

            *roll_imu_velocity_ = bmi088_.gx();
            *pitch_imu_velocity_ = bmi088_.gy();
            *yaw_imu_velocity_ = bmi088_.gz();

            *roll_imu_angle_ =
                std::atan2(2.0 * (q0 * q1 + q2 * q3), 1.0 - 2.0 * (q1 * q1 + q2 * q2));
            *pitch_imu_angle_ = std::asin(std::clamp(2.0 * (q0 * q2 - q3 * q1), -1.0, 1.0));
            *yaw_imu_angle_ =
                std::atan2(2.0 * (q0 * q3 + q1 * q2), 1.0 - 2.0 * (q2 * q2 + q3 * q3));
        }

        void update_motor() {
            for (auto& motor : steering_motor_)
                motor.update_status();
            for (auto& motor : wheel_motor_)
                motor.update_status();
            for (auto& motor : lift_motor_)
                motor.update_status();
            bottom_yaw_.update_status();
        }

    protected:
        void can_receive_callback(
            [[maybe_unused]] const Spec::Can& can,
            [[maybe_unused]] const View::Can& data) override {

            if (data.is_fdcan || data.is_extended_can_id || data.is_remote_transmission)
                [[unlikely]]
                return;

            for (std::size_t i = 0; i < Spec::kCans.size(); i++) {
                if (can != Spec::kCans[i])
                    continue;

                switch (data.can_id) {
                case 0x205: steering_motor_[i].store_status(data.can_data); break;
                case 0x201: wheel_motor_[i].store_status(data.can_data); break;
                case 0x202: lift_motor_[i].store_status(data.can_data); break;
                default: break;
                }
            }

            if (can == Spec::kCans.kCan2 && data.can_id == 0x011) {
                bottom_yaw_.store_status(data.can_data);
            }
        }
        void accelerometer_receive_callback(const View::ImuAccelerometer& data) override {
            bmi088_.store_accelerometer_status(data.x, data.y, data.z);
        }

        void gyroscope_receive_callback(const View::ImuGyroscope& data) override {
            bmi088_.store_gyroscope_status(data.x, data.y, data.z);
        }

    private:
        bool dm_enable(const device::Dr16& dr16) {
            const auto switch_left = dr16.switch_left();
            const auto switch_right = dr16.switch_right();

            static int enable_step = 0;
            static bool even = false;

            if ((switch_left == rmcs_msgs::Switch::UNKNOWN
                 || switch_right == rmcs_msgs::Switch::UNKNOWN)
                || (switch_left == rmcs_msgs::Switch::DOWN
                    && switch_right == rmcs_msgs::Switch::DOWN)) {
                auto tx = board_->start_transmit();
                tx.can_transmit(
                    Spec::kCans.kCan2,
                    {
                        .can_id = 0x001,
                        .can_data = bottom_yaw_.generate_disable_command().as_bytes(),
                    });

                enable_step = 0;
                even = false;
                return false;
            }

            constexpr int kClearErrorCount = 5;
            constexpr int kEnableCount = 5;
            if (enable_step >= kClearErrorCount + kEnableCount)
                return true;

            even = !even;
            if (!even)
                return false;

            auto tx = board_->start_transmit();
            if (enable_step < kClearErrorCount) {
                tx.can_transmit(
                    Spec::kCans.kCan2,
                    {
                        .can_id = 0x001,
                        .can_data = bottom_yaw_.generate_clear_error_command().as_bytes(),
                    });
            } else {
                tx.can_transmit(
                    Spec::kCans.kCan2,
                    {
                        .can_id = 0x001,
                        .can_data = bottom_yaw_.generate_enable_command().as_bytes(),
                    });
            }
            ++enable_step;
            return false;
        }

        device::Bmi088 bmi088_;

        device::DjiMotor steering_motor_[4];
        device::DjiMotor wheel_motor_[4];
        device::DjiMotor lift_motor_[4];
        device::DMMotor bottom_yaw_;

        OutputInterface<double> yaw_imu_velocity_;
        OutputInterface<double> yaw_imu_angle_;
        OutputInterface<double> pitch_imu_velocity_;
        OutputInterface<double> pitch_imu_angle_;
        OutputInterface<double> roll_imu_velocity_;
        OutputInterface<double> roll_imu_angle_;

        std::unique_ptr<librmcs::board::RmcsBoardLite> board_;
    };

    class ArmBoard final
        : public librmcs::board::RmcsBoardLite::Callback
        , rclcpp::Node {
    public:
        friend class Tank;

        explicit ArmBoard(Tank& tank, TankCommand& tank_command, const std::string& serial_filter)
            : rclcpp::Node{"arm_board"}
            , joint1_(tank, tank_command, "/arm/joint_1/motor")
            , joint2_(tank, tank_command, "/arm/joint_2/motor")
            , joint3_(tank, tank_command, "/arm/joint_3/motor")
            , joint4_(tank, tank_command, "/arm/joint_4/motor")
            , joint5_(tank, tank_command, "/arm/joint_5/motor")
            , joint6_(tank, tank_command, "/arm/joint_6/motor")
            , joint7_(tank, tank_command, "/arm/joint_7/motor")
            , gripper_(tank, tank_command, "/arm/gripper/motor")
            , encoder_(tank, "/arm/joint_2/encoder")
            , top_yaw_(tank, tank_command, "/gimbal/top_yaw") {

            using device::Encoder;
            using device::JimiDynamic;
            using device::LkMotor;

            auto zero_point = [&tank](const char* name) {
                return static_cast<int>(tank.get_parameter(name).as_int());
            };

            joint1_.configure(
                LkMotor::Config{LkMotor::Type::kMG5010Ei36}
                    .set_encoder_zero_point(zero_point("joint1_zero_point"))
                    .set_reversed());
            joint2_.configure(LkMotor::Config{LkMotor::Type::kMF7015V210T}.set_gear_ratio(45.0));
            joint3_.configure(
                JimiDynamic::Config{JimiDynamic::Type::kG6618}
                    .set_encoder_zero_point(zero_point("joint3_zero_point"))
                    .set_node_id(3));
            joint4_.configure(
                JimiDynamic::Config{JimiDynamic::Type::kG6618}
                    .set_encoder_zero_point(zero_point("joint4_zero_point"))
                    .set_node_id(4));
            joint5_.configure(
                LkMotor::Config{LkMotor::Type::kMG5010Ei10}.set_encoder_zero_point(
                    zero_point("joint5_zero_point")));
            joint6_.configure(
                LkMotor::Config{LkMotor::Type::kMG5010Ei10}.set_encoder_zero_point(
                    zero_point("joint6_zero_point")));
            joint7_.configure(
                LkMotor::Config{LkMotor::Type::kMHF6015}
                    .set_encoder_zero_point(zero_point("joint7_zero_point"))
                    .set_reversed());

            gripper_.configure(
                LkMotor::Config{LkMotor::Type::kMG4005i10V2}
                    .set_encoder_zero_point(zero_point("gripper_zero_point"))
                    .enable_multi_turn_angle()
                    .set_reversed());

            encoder_.configure(
                Encoder::Config{Encoder::Type::kKTH7823}
                    .set_encoder_zero_point(zero_point("joint2_zero_point"))
                    .set_reversed());

            top_yaw_.configure(
                LkMotor::Config{LkMotor::Type::kMG5010Ei10}.set_encoder_zero_point(
                    zero_point("top_yaw_zero_point")));

            auto mit_gain = [&tank](const char* name) {
                return tank.has_parameter(name) ? tank.get_parameter(name).as_double() : 0.0;
            };
            joint3_mit_kp_ = mit_gain("joint3_mit_kp");
            joint3_mit_kd_ = mit_gain("joint3_mit_kd");
            joint4_mit_kp_ = mit_gain("joint4_mit_kp");
            joint4_mit_kd_ = mit_gain("joint4_mit_kd");
            if (tank.has_parameter("pid_active_joint"))
                pid_active_joint_ =
                    static_cast<int>(tank.get_parameter("pid_active_joint").as_int());

            tank_command.register_input("/arm/joint_3/theta", joint3_theta_);
            tank_command.register_input("/arm/joint_4/theta", joint4_theta_);
            tank_command.register_input("/arm/joint_3/target_theta", joint3_target_theta_);
            tank_command.register_input("/arm/joint_4/target_theta", joint4_target_theta_);
            tank_command.register_input("/arm/pid_enabled", pid_enabled_, false);

            board_ = std::make_unique<librmcs::board::RmcsBoardLite>(
                *this, serial_filter, make_usb_event_thread_options(get_logger(), "usb_arm"));
        }

        ~ArmBoard() final {
            if (!board_)
                return;
            try {
                auto tx = board_->start_transmit();
                tx.can_transmit(
                    Spec::kCans.kCan0, {.can_id = joint3_.get_close_id(),
                                        .can_data = joint3_.close_command().as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan0, {.can_id = joint4_.get_close_id(),
                                        .can_data = joint4_.close_command().as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan3,
                    {.can_id = 0x142, .can_data = top_yaw_.generate_disable_command().as_bytes()});
            } catch (...) {}
        }

        void update() {
            joint1_.update_status();
            joint2_.update_status();
            joint3_.update_status();
            joint4_.update_status();
            joint5_.update_status();
            joint6_.update_status();
            joint7_.update_status();
            gripper_.update_status();
            encoder_.update_status();
            top_yaw_.update_status();

            if (!joint3_.feedback_valid() || !joint4_.feedback_valid()) {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 2000,
                    "G6618 feedback invalid: j3(rx=%d, err=0x%X) j4(rx=%d, err=0x%X)",
                    static_cast<int>(joint3_.has_feedback()),
                    static_cast<unsigned>(joint3_.state()),
                    static_cast<int>(joint4_.has_feedback()),
                    static_cast<unsigned>(joint4_.state()));
            }

            // log_can_scan();
        }

        void command(const device::Dr16& dr16) {
            // can_scan_step();
            // return;

            const bool jimi_ready = jimi_enable(dr16, joint3_, joint4_);
            auto tx = board_->start_transmit();

            static bool even = false;
            if (even) {
                tx.can_transmit(
                    Spec::kCans.kCan0,
                    {.can_id = 0x141, .can_data = joint1_.generate_torque_command().as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan0,
                    {.can_id = 0x142, .can_data = joint2_.generate_torque_command().as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {.can_id = 0x145, .can_data = joint5_.generate_torque_command().as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {.can_id = 0x146, .can_data = joint6_.generate_torque_command().as_bytes()});
            } else {
                if (jimi_ready) {
                    const bool mit_pid_enabled = !pid_enabled_.ready() || *pid_enabled_;
                    const bool j3_mit_active =
                        mit_pid_enabled && (pid_active_joint_ == 0 || pid_active_joint_ == 3);
                    const bool j4_mit_active =
                        mit_pid_enabled && (pid_active_joint_ == 0 || pid_active_joint_ == 4);
                    auto j3_cmd = joint3_.generate_mit_command(
                        *joint3_target_theta_, 0.0, j3_mit_active ? joint3_mit_kp_ : 0.0,
                        j3_mit_active ? joint3_mit_kd_ : 0.0, joint3_.control_torque(),
                        *joint3_theta_);
                    auto j4_cmd = joint4_.generate_mit_command(
                        *joint4_target_theta_, 0.0, j4_mit_active ? joint4_mit_kp_ : 0.0,
                        j4_mit_active ? joint4_mit_kd_ : 0.0, joint4_.control_torque(),
                        *joint4_theta_);
                    tx.can_transmit(
                        Spec::kCans.kCan0,
                        {.can_id = joint3_.get_mit_command_id(), .can_data = j3_cmd.as_bytes()});
                    tx.can_transmit(
                        Spec::kCans.kCan0,
                        {.can_id = joint4_.get_mit_command_id(), .can_data = j4_cmd.as_bytes()});
                }
                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {.can_id = 0x141, .can_data = joint7_.generate_torque_command().as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {.can_id = 0x148, .can_data = gripper_.generate_torque_command().as_bytes()});
            }
            even = !even;

            tx.can_transmit(
                Spec::kCans.kCan3,
                {.can_id = 0x142, .can_data = top_yaw_.generate_torque_command().as_bytes()});
        }

    protected:
        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {

            if (data.is_fdcan || data.is_extended_can_id || data.is_remote_transmission)
                [[unlikely]]
                return;

            if (can == Spec::kCans.kCan0) {
                switch (data.can_id) {
                case 0x141: joint1_.store_status(data.can_data); break;
                case 0x142: joint2_.store_status(data.can_data); break;
                case 0x183: joint3_.store_status(data.can_data); break;
                case 0x184: joint4_.store_status(data.can_data); break;
                default: break;
                }
            } else if (can == Spec::kCans.kCan1) {
                switch (data.can_id) {
                case 0x145: joint5_.store_status(data.can_data); break;
                case 0x146: joint6_.store_status(data.can_data); break;
                case 0x141: joint7_.store_status(data.can_data); break;
                case 0x148: gripper_.store_status(data.can_data); break;
                default: break;
                }
            } else if (can == Spec::kCans.kCan2) {
                if (data.can_id == 0x205)
                    encoder_.store_status(data.can_data);
            } else if (can == Spec::kCans.kCan3) {
                if (data.can_id == 0x142)
                    top_yaw_.store_status(data.can_data);
            }
        }

    private:
        template <typename... JimiMotors>
        bool jimi_enable(const device::Dr16& dr16, JimiMotors&... motors) {
            const auto switch_left = dr16.switch_left();
            const auto switch_right = dr16.switch_right();

            static int enable_step = 0;
            static bool even = false;

            if ((switch_left == rmcs_msgs::Switch::UNKNOWN
                 || switch_right == rmcs_msgs::Switch::UNKNOWN)
                || (switch_left == rmcs_msgs::Switch::DOWN
                    && switch_right == rmcs_msgs::Switch::DOWN)) {
                auto tx = board_->start_transmit();
                (..., tx.can_transmit(
                          Spec::kCans.kCan0, {.can_id = motors.get_close_id(),
                                              .can_data = motors.close_command().as_bytes()}));

                enable_step = 0;
                even = false;
                return false;
            }

            constexpr int kClearErrorCount = 5;
            constexpr int kEnableCount = 5;
            if (enable_step >= kClearErrorCount + kEnableCount)
                return true;

            even = !even;
            if (!even)
                return false;

            auto tx = board_->start_transmit();
            if (enable_step < kClearErrorCount) {
                (...,
                 tx.can_transmit(
                     Spec::kCans.kCan0, {.can_id = motors.get_clear_error_id(),
                                         .can_data = motors.clear_error_command().as_bytes()}));
            } else {
                (..., tx.can_transmit(
                          Spec::kCans.kCan0, {.can_id = motors.get_enable_id(),
                                              .can_data = motors.enable_command().as_bytes()}));
            }
            ++enable_step;
            return false;
        }

        device::LkMotor joint1_;
        device::LkMotor joint2_;
        device::JimiDynamic joint3_;
        device::JimiDynamic joint4_;
        double joint3_mit_kp_ = 0.0;
        double joint3_mit_kd_ = 0.0;
        double joint4_mit_kp_ = 0.0;
        double joint4_mit_kd_ = 0.0;
        int pid_active_joint_ = 0;
        rmcs_executor::Component::InputInterface<double> joint3_theta_;
        rmcs_executor::Component::InputInterface<double> joint4_theta_;
        rmcs_executor::Component::InputInterface<double> joint3_target_theta_;
        rmcs_executor::Component::InputInterface<double> joint4_target_theta_;
        rmcs_executor::Component::InputInterface<bool> pid_enabled_;
        device::LkMotor joint5_;
        device::LkMotor joint6_;
        device::LkMotor joint7_;
        device::LkMotor gripper_;
        device::Encoder encoder_;
        device::LkMotor top_yaw_;

        std::unique_ptr<librmcs::board::RmcsBoardLite> board_;
    };

    class ShootingBoard final
        : public librmcs::board::RmcsBoardLite::Callback
        , rclcpp::Node {
    public:
        friend class Tank;

        explicit ShootingBoard(
            Tank& tank, TankCommand& tank_command, const std::string& serial_filter)
            : rclcpp::Node{"shooting_board"}
            , friction_wheel_(
                  {tank, tank_command, "/shooting/friction_motor/upper"},
                  {tank, tank_command, "/shooting/friction_motor/left"},
                  {tank, tank_command, "/shooting/friction_motor/right"})
            , gripper_(tank, tank_command, "/shooting/gripper")
            , bullet_feeder_(tank, tank_command, "/gimbal/bullet_feeder")
            , pitch_(tank, tank_command, "/gimbal/pitch") {

            using device::DjiMotor;
            using device::LkMotor;

            auto zero_point = [&tank](const char* name) {
                return static_cast<int>(tank.get_parameter(name).as_int());
            };

            friction_wheel_[0].configure(
                DjiMotor::Config{DjiMotor::Type::kM3508, 1}
                    .set_reduction_ratio(1.0)
                    .set_reversed());
            friction_wheel_[1].configure(
                DjiMotor::Config{DjiMotor::Type::kM3508, 2}.set_reduction_ratio(1.0));
            friction_wheel_[2].configure(
                DjiMotor::Config{DjiMotor::Type::kM3508, 3}
                    .set_reduction_ratio(1.0)
                    .set_reversed());
            gripper_.configure(
                DjiMotor::Config{DjiMotor::Type::kM3508, 4}
                    .enable_multi_turn_angle()
                    .set_reduction_ratio(33.0 / 16.0));
            bullet_feeder_.configure(
                LkMotor::Config{LkMotor::Type::kMG5010Ei10}
                    .enable_multi_turn_angle()
                    .set_reversed());
            pitch_.configure(
                LkMotor::Config{LkMotor::Type::kMG5010Ei10}
                    .set_encoder_zero_point(zero_point("pitch_zero_point"))
                    .set_reversed());

            const auto rpy = tank.get_parameter("imu_rpy").as_double_array();
            const Eigen::Matrix3d pitch_from_sensor =
                (Eigen::AngleAxisd{rpy.at(2), Eigen::Vector3d::UnitZ()}
                 * Eigen::AngleAxisd{rpy.at(1), Eigen::Vector3d::UnitY()}
                 * Eigen::AngleAxisd{rpy.at(0), Eigen::Vector3d::UnitX()})
                    .toRotationMatrix();
            bmi088_ = std::make_unique<device::Bmi088Ekf>(
                device::Bmi088Ekf::Config{.body_to_sensor = pitch_from_sensor.transpose()});

            tank.register_output("/tf", tf_);
            // tf_description.hpp 中 ImuLink 默认带 +90° Z 偏置；清零后统一由 imu_rpy 描述安装朝向
            tf_->set_transform<rmcs_description::PitchLink, rmcs_description::ImuLink>(
                Eigen::AngleAxisd{0.0, Eigen::Vector3d::UnitZ()});

            constexpr double nan = std::numeric_limits<double>::quiet_NaN();
            tank.register_output("/gimbal/yaw/velocity_imu", yaw_velocity_imu_, nan);
            tank.register_output("/gimbal/pitch/velocity_imu", pitch_velocity_imu_, nan);
            tank.register_output("/gimbal/auto_aim/imu_snapshot", imu_snapshot_);
            tank.register_output("/gimbal/auto_aim/exposure_signal", exposure_signal_);

            rmcs_msgs::SerialInterface referee_serial;
            referee_serial.read = [this](std::byte* buffer, size_t size) {
                return referee_ring_buffer_.pop_front_n(
                    [&buffer](std::byte byte) noexcept { *buffer++ = byte; }, size);
            };
            referee_serial.write = [this](const std::byte* buffer, size_t size) {
                board_->start_transmit().uart_transmit(
                    Spec::kUarts.kUart0, {.uart_data = {buffer, size}});
                return size;
            };
            tank.register_output("/referee/serial", referee_serial_, std::move(referee_serial));

            board_ = std::make_unique<librmcs::board::RmcsBoardLite>(
                *this, serial_filter, make_usb_event_thread_options(get_logger(), "usb_shooting"));
            // 临时屏蔽以排查射击板下行满问题（当前 use_hardware_sync: false）
            // auto tx = board_->start_transmit();
            // tx.uart_config(Spec::kUarts.kUart0, {.baudrate = 115200});
            // tx.gpio_digital_read(
            //     Spec::kGpios.kUart1Tx, {
            //                                .period_ms = 0,
            //                                .asap = false,
            //                                .rising_edge = false,
            //                                .falling_edge = true,
            //                                .capture_timestamp = true,
            //                                .pull = librmcs::data::GpioPull::kUp,
            //                            });
        }

        ~ShootingBoard() final {
            if (!board_)
                return;
            try {
                auto tx = board_->start_transmit();
                const auto zero_dji_packet =
                    device::CanPacket8{
                        device::CanPacket8::PaddingQuarter{},
                        device::CanPacket8::PaddingQuarter{},
                        device::CanPacket8::PaddingQuarter{},
                        device::CanPacket8::PaddingQuarter{},
                    }
                        .as_bytes();
                tx.can_transmit(Spec::kCans.kCan0, {.can_id = 0x200, .can_data = zero_dji_packet});
                tx.can_transmit(Spec::kCans.kCan3, {.can_id = 0x200, .can_data = zero_dji_packet});
                tx.can_transmit(
                    Spec::kCans.kCan2,
                    {.can_id = 0x141,
                     .can_data = bullet_feeder_.generate_disable_command().as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan2,
                    {.can_id = 0x144, .can_data = pitch_.generate_disable_command().as_bytes()});

            } catch (...) {}
        }

        void update() {
            for (auto& motor : friction_wheel_)
                motor.update_status();
            gripper_.update_status();
            bullet_feeder_.update_status();
            pitch_.update_status();
            dr16_.update_status();

            using namespace rmcs_description;
            tf_->set_state<YawLink, PitchLink>(pitch_.angle());
            update_imu();
        }

        void command() {
            auto tx = board_->start_transmit();
            tx.can_transmit(
                Spec::kCans.kCan0, {.can_id = 0x200,
                                    .can_data =
                                        device::CanPacket8{
                                            device::CanPacket8::PaddingQuarter{},
                                            device::CanPacket8::PaddingQuarter{},
                                            device::CanPacket8::PaddingQuarter{},
                                            gripper_.generate_command(),
                                        }
                                            .as_bytes()});
            tx.can_transmit(
                Spec::kCans.kCan3, {.can_id = 0x200,
                                    .can_data =
                                        device::CanPacket8{
                                            friction_wheel_[0].generate_command(),
                                            friction_wheel_[1].generate_command(),
                                            friction_wheel_[2].generate_command(),
                                            device::CanPacket8::PaddingQuarter{},
                                        }
                                            .as_bytes()});
            tx.can_transmit(
                Spec::kCans.kCan2,
                {.can_id = 0x141, .can_data = bullet_feeder_.generate_torque_command().as_bytes()});
            tx.can_transmit(
                Spec::kCans.kCan2,
                {.can_id = 0x144, .can_data = pitch_.generate_torque_command().as_bytes()});
        }

    protected:
        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            if (data.is_fdcan || data.is_extended_can_id || data.is_remote_transmission)
                [[unlikely]]
                return;

            if (can == Spec::kCans.kCan0) {
                if (data.can_id == 0x204)
                    gripper_.store_status(data.can_data);
            } else if (can == Spec::kCans.kCan3) {
                switch (data.can_id) {
                case 0x201: friction_wheel_[0].store_status(data.can_data); break;
                case 0x202: friction_wheel_[1].store_status(data.can_data); break;
                case 0x203: friction_wheel_[2].store_status(data.can_data); break;
                default: break;
                }
            } else if (can == Spec::kCans.kCan2) {
                switch (data.can_id) {
                case 0x141: bullet_feeder_.store_status(data.can_data); break;
                case 0x144: pitch_.store_status(data.can_data); break;
                default: break;
                }
            }
        }

        void uart_receive_callback(const Spec::Uart& uart, const View::Uart& data) override {
            if (uart == Spec::kUarts.kUart0) {
                auto* uart_data = data.uart_data.data();
                referee_ring_buffer_.push_back_n(
                    [&uart_data]() noexcept { return *uart_data++; }, data.uart_data.size());
            } else if (uart == Spec::kUarts.kDbus) {
                dr16_.store_status(data.uart_data);
            }
        }

        void gpio_digital_read_result_callback(
            const Spec::Gpio& gpio, const View::GpioDigital& data) override {
            if (gpio != Spec::kGpios.kUart1Tx || !data.timestamp_quarter_us)
                return;

            if (const auto timestamp =
                    board_clock_lifter_.lift_timestamp(*data.timestamp_quarter_us))
                exposure_signal_.emit(*timestamp);
        }

        void accelerometer_receive_callback(const View::ImuAccelerometer& data) override {
            const auto timestamp = board_clock_lifter_.advance_timebase(data.timestamp_quarter_us);
            bmi088_->push_accelerometer_sample(data.x, data.y, data.z, timestamp);
        }

        void gyroscope_receive_callback(const View::ImuGyroscope& data) override {
            const auto timestamp = board_clock_lifter_.lift_timestamp(data.timestamp_quarter_us);
            if (!timestamp.has_value())
                return;

            if (const auto snapshot =
                    bmi088_->try_update_with_gyroscope_sample(data.x, data.y, data.z, *timestamp)) {
                imu_snapshot_.emit(*snapshot);
            }
        }

    private:
        void update_imu() {
            const auto snapshot = bmi088_->snapshot();
            if (!snapshot)
                return;

            using namespace rmcs_description; // NOLINT(google-build-using-namespace)
            tf_->set_transform<ImuLink, OdomImu>(snapshot->orientation.conjugate());

            const auto gyro_yaw =
                fast_tf::cast<YawLink>(PitchLink::DirectionVector{snapshot->gyro_body}, *tf_);
            *yaw_velocity_imu_ = gyro_yaw->z();
            *pitch_velocity_imu_ = snapshot->gyro_body.y();
        }

        device::Dr16 dr16_;
        device::DjiMotor friction_wheel_[3];
        device::DjiMotor gripper_;
        device::LkMotor bullet_feeder_;
        device::LkMotor pitch_;
        std::unique_ptr<device::Bmi088Ekf> bmi088_;
        device::BoardClockLifter board_clock_lifter_;

        rmcs_utility::RingBuffer<std::byte> referee_ring_buffer_{4096};
        rmcs_executor::Component::OutputInterface<rmcs_msgs::SerialInterface> referee_serial_;
        rmcs_executor::Component::OutputInterface<rmcs_description::Tf> tf_;
        rmcs_executor::Component::OutputInterface<double> yaw_velocity_imu_;
        rmcs_executor::Component::OutputInterface<double> pitch_velocity_imu_;
        rmcs_executor::Component::EventOutputInterface<rmcs_msgs::ImuSnapshot> imu_snapshot_;
        rmcs_executor::Component::EventOutputInterface<rmcs_msgs::BoardClock::time_point>
            exposure_signal_;

        std::unique_ptr<librmcs::board::RmcsBoardLite> board_;
    };

    std::shared_ptr<TankCommand> tank_command_;
    ChassisBoard chassis_board_;
    ArmBoard arm_board_;
    ShootingBoard shooting_board_;
    std::unique_ptr<device::RemoteControl> remote_control_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr calibrate_subscription_;
};

} // namespace rmcs_core::hardware

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::Tank, rmcs_executor::Component)
