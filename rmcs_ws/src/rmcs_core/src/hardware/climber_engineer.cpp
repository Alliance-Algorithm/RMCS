#include "hardware/device/bmi088.hpp"
#include "hardware/device/can_packet.hpp"
#include "hardware/device/dji_motor.hpp"
#include "hardware/device/dr16.hpp"
#include "hardware/device/encorder.hpp"
#include "hardware/device/lk_motor.hpp"
#include "hardware/device/power_meter.hpp"
#include "hardware/device/remote_control.hpp"
#include "rmcs_utility/normalize_angle.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <librmcs/board/c_board.hpp>
#include <librmcs/board/rmcs_board_lite.hpp>
#include <librmcs/data/datas.hpp>
#include <memory>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/serial_interface.hpp>
#include <span>
#include <std_msgs/msg/int32.hpp>
#include <string>

namespace rmcs_core::hardware {

class ClimberEngineer
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    ClimberEngineer()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , logger_(get_logger())
        , engineer_command_(create_partner_component<EngineerCommand>("engineer_command", *this))
        , armboard_(*this, *engineer_command_, get_parameter("board_serial_arm_board").as_string())
        , littleboard_(
              *this, *engineer_command_, get_parameter("board_serial_little_board").as_string()) {
        gimbal_calibrate_subscription_ = create_subscription<std_msgs::msg::Int32>(
            "/gimbal/calibrate", rclcpp::QoS{0}, [this](std_msgs::msg::Int32::UniquePtr&& msg) {
                gimbal_calibrate_subscription_callback(std::move(msg));
            });
        remote_control_ = std::make_unique<device::RemoteControl>(*this, littleboard_.dr16_);
    }

    ~ClimberEngineer() override = default;
    void update() override {
        armboard_.update();
        littleboard_.update();
        remote_control_->update();
    }
    void command() {
        armboard_.command();
        littleboard_.command();
    }

private:
    void gimbal_calibrate_subscription_callback(std_msgs::msg::Int32::UniquePtr) {
        RCLCPP_INFO(
            get_logger(), ".joint_1=%f,.joint_2=%f,.joint_3=%f,.joint_4=%f,.joint_5=%f,.joint_6=%f",
            armboard_.joint[0].angle(), littleboard_.joint2_encoder_.angle(),
            armboard_.joint[2].angle(), armboard_.joint[3].angle(),
            armboard_.joint[4].angle(), armboard_.joint[5].angle());

        RCLCPP_INFO(
            get_logger(),
            ".joint_1=%lld,.joint_2=%lld,.joint_3=%lld,.joint_4=%lld,.joint_5=%lld,.joint_6=%lld",
            static_cast<long long>(armboard_.joint[0].last_raw_angle()),
            static_cast<long long>(littleboard_.joint2_encoder_.last_raw_angle()),
            static_cast<long long>(armboard_.joint[2].last_raw_angle()),
            static_cast<long long>(armboard_.joint[3].last_raw_angle()),
            static_cast<long long>(armboard_.joint[4].last_raw_angle()),
            static_cast<long long>(armboard_.joint[5].last_raw_angle()));
        RCLCPP_INFO(
            get_logger(), "image:%lld",
            static_cast<long long>(armboard_.image_pitch.last_raw_angle()));
        RCLCPP_INFO(
            get_logger(), "big_yaw:%lld",
            static_cast<long long>(littleboard_.big_yaw.last_raw_angle()));
        RCLCPP_INFO(get_logger(), "pitch:%f", *armboard_.pitch_imu_angle);
    }

    rclcpp::Logger logger_;
    class EngineerCommand : public rmcs_executor::Component {
    public:
        explicit EngineerCommand(ClimberEngineer& engineer)
            : engineer_(engineer) {}
        void update() override { engineer_.command(); }

        ClimberEngineer& engineer_;
    };
    std::shared_ptr<EngineerCommand> engineer_command_;
    std::unique_ptr<device::RemoteControl> remote_control_;

    class ArmBoard final
        : public librmcs::board::CBoard::Callback
        , rclcpp::Node {
    public:
        friend class ClimberEngineer;
        explicit ArmBoard(
            ClimberEngineer& engineer, EngineerCommand& engineer_command,
            const std::string& serial_filter)
            : rclcpp::Node{"arm_board"}
            , joint(
                  {engineer, engineer_command, "/arm/joint_1/motor"},
                  {engineer, engineer_command, "/arm/joint_2/motor"},
                  {engineer, engineer_command, "/arm/joint_3/motor"},
                  {engineer, engineer_command, "/arm/joint_4/motor"},
                  {engineer, engineer_command, "/arm/joint_5/motor"},
                  {engineer, engineer_command, "/arm/joint_6/motor"})
            , gripper{engineer, engineer_command, "/arm/gripper/motor"}
            , image_pitch{engineer, engineer_command, "/arm/image_pitch/motor"}
            , bmi088_(1000, 0.2, 0) {
            using namespace device;
            image_pitch.configure(
                LkMotor::Config{LkMotor::Type::kMG4010Ei10}.set_reversed().set_encoder_zero_point(
                    static_cast<int>(engineer.get_parameter("image_pitch_zero_point").as_int())));
            gripper.configure(
                LkMotor::Config{LkMotor::Type::kMG4005i10V2}
                    .set_reversed()
                    .enable_multi_turn_angle()
                    .set_encoder_zero_point(
                        static_cast<uint16_t>(
                            engineer.get_parameter("gripper_zero_point").as_int())));
            joint[5].configure(
                LkMotor::Config{LkMotor::Type::kMHF6015}.set_reversed().set_encoder_zero_point(
                    static_cast<uint16_t>(engineer.get_parameter("joint6_zero_point").as_int())));
            joint[4].configure(
                LkMotor::Config{LkMotor::Type::kMG5010Ei10}.set_encoder_zero_point(
                    static_cast<uint16_t>(engineer.get_parameter("joint5_zero_point").as_int())));
            joint[3].configure(
                LkMotor::Config{LkMotor::Type::kMG4010Ei36}.set_encoder_zero_point(
                    static_cast<int16_t>(engineer.get_parameter("joint4_zero_point").as_int())));
            joint[2].configure(
                LkMotor::Config{LkMotor::Type::kMG6012i36}.set_encoder_zero_point(
                    static_cast<int16_t>(engineer.get_parameter("joint3_zero_point").as_int())));
            joint[1].configure(
                LkMotor::Config{LkMotor::Type::kMF7015V210T}.set_reversed().set_gear_ratio(42.0));
            joint[0].configure(
                device::LkMotor::Config{device::LkMotor::Type::kMG5010Ei36}
                    .set_reversed()
                    .set_encoder_zero_point(
                        static_cast<int16_t>(
                            engineer.get_parameter("joint1_zero_point").as_int())));
            bmi088_.set_coordinate_mapping(
                [](double x, double y, double z) { return std::make_tuple(-x, -y, +z); });

            engineer.register_output("yaw_imu_velocity", yaw_imu_velocity, NAN);
            engineer.register_output("yaw_imu_angle", yaw_imu_angle, NAN);
            engineer.register_output("pitch_imu_velocity", pitch_imu_velocity, NAN);
            engineer.register_output("pitch_imu_angle", pitch_imu_angle, NAN);
            engineer.register_output("roll_imu_velocity", roll_imu_velocity, NAN);
            engineer.register_output("roll_imu_angle", roll_imu_angle, NAN);
            engineer_command.register_input(
                "/arm/gripper/calibration_done", gripper_calibration_done_signal_, false);

            board_ = std::make_unique<librmcs::board::CBoard>(
                *this, static_cast<std::string>(serial_filter), librmcs::board::AdvancedOptions{});
        }
        ~ArmBoard() final {
            auto tx = board_->start_transmit();
            for (int i = 0; i < 10; i++) {
                if (i % 2 == 0) {
                    tx.can_transmit(
                        Spec::kCans.kCan2,
                        {.can_id = 0x145,
                         .can_data = joint[4].generate_disable_command().as_bytes()});
                    tx.can_transmit(
                        Spec::kCans.kCan2,
                        {.can_id = 0x144,
                         .can_data = joint[3].generate_disable_command().as_bytes()});
                    tx.can_transmit(
                        Spec::kCans.kCan1,
                        {.can_id = 0x148,
                         .can_data = image_pitch.generate_disable_command().as_bytes()});
                    tx.can_transmit(
                        Spec::kCans.kCan1,
                        {.can_id = 0x143,
                         .can_data = joint[2].generate_disable_command().as_bytes()});
                } else {
                    tx.can_transmit(
                        Spec::kCans.kCan2,
                        {.can_id = 0x141,
                         .can_data = joint[5].generate_disable_command().as_bytes()});
                    tx.can_transmit(
                        Spec::kCans.kCan2,
                        {.can_id = 0x147,
                         .can_data = gripper.generate_disable_command().as_bytes()});
                    tx.can_transmit(
                        Spec::kCans.kCan1,
                        {.can_id = 0x142,
                         .can_data = joint[1].generate_disable_command().as_bytes()});
                    tx.can_transmit(
                        Spec::kCans.kCan1,
                        {.can_id = 0x141,
                         .can_data = joint[0].generate_disable_command().as_bytes()});
                }
            }
        }

        void update() {
            using namespace device;
            update_arm_motors();
            update_imu();
        }
        void command() {
            if (*gripper_calibration_done_signal_ && !last_gripper_calibration_done_signal)
                gripper_set_zero();
            update_arm_command();
            last_gripper_calibration_done_signal = *gripper_calibration_done_signal_;
        }

    private:
        void gripper_set_zero() { gripper.calibrate_zero_point(); }
        void update_arm_command() {
            static uint64_t i = 0;

            auto tx = board_->start_transmit();

            if (i % 8 == 0) {
                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {
                        .can_id = 0x148,
                        .can_data = image_pitch.generate_torque_command().as_bytes(),
                    });

                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {
                        .can_id = 0x143,
                        .can_data = joint[2].generate_torque_command().as_bytes(),
                    });

                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {
                        .can_id = 0x141,
                        .can_data = joint[0].generate_torque_command().as_bytes(),
                    });

                tx.can_transmit(
                    Spec::kCans.kCan2, {
                                           .can_id = 0x147,
                                           .can_data = gripper.generate_torque_command().as_bytes(),
                                       });

            } else if (i % 8 == 1) {
                tx.can_transmit(
                    Spec::kCans.kCan2, {
                                           .can_id = 0x147,
                                           .can_data = gripper.generate_torque_command().as_bytes(),
                                       });

                tx.can_transmit(
                    Spec::kCans.kCan2,
                    {
                        .can_id = 0x141,
                        .can_data = joint[5].generate_torque_command().as_bytes(),
                    });

                tx.can_transmit(
                    Spec::kCans.kCan2,
                    {
                        .can_id = 0x145,
                        .can_data = joint[4].generate_torque_command().as_bytes(),
                    });

                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {
                        .can_id = 0x148,
                        .can_data = image_pitch.generate_torque_command().as_bytes(),
                    });

            } else if (i % 8 == 2) {
                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {
                        .can_id = 0x148,
                        .can_data = image_pitch.generate_torque_command().as_bytes(),
                    });

                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {
                        .can_id = 0x143,
                        .can_data = joint[2].generate_torque_command().as_bytes(),
                    });

                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {
                        .can_id = 0x142,
                        .can_data = joint[1].generate_torque_command().as_bytes(),
                    });

                tx.can_transmit(
                    Spec::kCans.kCan2,
                    {
                        .can_id = 0x141,
                        .can_data = joint[5].generate_torque_command().as_bytes(),
                    });

            } else if (i % 8 == 3) {
                tx.can_transmit(
                    Spec::kCans.kCan2, {
                                           .can_id = 0x147,
                                           .can_data = gripper.generate_torque_command().as_bytes(),
                                       });

                tx.can_transmit(
                    Spec::kCans.kCan2,
                    {
                        .can_id = 0x141,
                        .can_data = joint[5].generate_torque_command().as_bytes(),
                    });

                tx.can_transmit(
                    Spec::kCans.kCan2,
                    {
                        .can_id = 0x144,
                        .can_data = joint[3].generate_torque_command().as_bytes(),
                    });

                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {
                        .can_id = 0x143,
                        .can_data = joint[2].generate_torque_command().as_bytes(),
                    });

            } else if (i % 8 == 4) {
                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {
                        .can_id = 0x148,
                        .can_data = image_pitch.generate_torque_command().as_bytes(),
                    });

                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {
                        .can_id = 0x141,
                        .can_data = joint[0].generate_torque_command().as_bytes(),
                    });

                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {
                        .can_id = 0x142,
                        .can_data = joint[1].generate_torque_command().as_bytes(),
                    });

                tx.can_transmit(
                    Spec::kCans.kCan2,
                    {
                        .can_id = 0x145,
                        .can_data = joint[4].generate_torque_command().as_bytes(),
                    });

            } else if (i % 8 == 5) {

                tx.can_transmit(
                    Spec::kCans.kCan2, {
                                           .can_id = 0x147,
                                           .can_data = gripper.generate_torque_command().as_bytes(),
                                       });

                tx.can_transmit(
                    Spec::kCans.kCan2,
                    {
                        .can_id = 0x145,
                        .can_data = joint[4].generate_torque_command().as_bytes(),
                    });

                tx.can_transmit(
                    Spec::kCans.kCan2,
                    {
                        .can_id = 0x144,
                        .can_data = joint[3].generate_torque_command().as_bytes(),
                    });

                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {
                        .can_id = 0x141,
                        .can_data = joint[0].generate_torque_command().as_bytes(),
                    });
            } else if (i % 8 == 6) {

                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {
                        .can_id = 0x143,
                        .can_data = joint[2].generate_torque_command().as_bytes(),
                    });
                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {
                        .can_id = 0x141,
                        .can_data = joint[0].generate_torque_command().as_bytes(),
                    });

                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {
                        .can_id = 0x142,
                        .can_data = joint[1].generate_torque_command().as_bytes(),
                    });

                tx.can_transmit(
                    Spec::kCans.kCan2,
                    {
                        .can_id = 0x144,
                        .can_data = joint[3].generate_torque_command().as_bytes(),
                    });

            } else if (i % 8 == 7) {

                tx.can_transmit(
                    Spec::kCans.kCan2,
                    {
                        .can_id = 0x141,
                        .can_data = joint[5].generate_torque_command().as_bytes(),
                    });

                tx.can_transmit(
                    Spec::kCans.kCan2,
                    {
                        .can_id = 0x145,
                        .can_data = joint[4].generate_torque_command().as_bytes(),
                    });

                tx.can_transmit(
                    Spec::kCans.kCan2,
                    {
                        .can_id = 0x144,
                        .can_data = joint[3].generate_torque_command().as_bytes(),
                    });

                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {
                        .can_id = 0x142,
                        .can_data = joint[1].generate_torque_command().as_bytes(),
                    });
            }
            i++;
        }

        void update_arm_motors() {
            joint[5].update_status();
            joint[4].update_status();
            joint[3].update_status();
            joint[2].update_status();
            joint[1].update_status();
            joint[0].update_status();
            gripper.update_status();
            image_pitch.update_status();
        }

        void update_imu() {
            bmi088_.update_status();

            const double q0 = bmi088_.q0();
            const double q1 = bmi088_.q1();
            const double q2 = bmi088_.q2();
            const double q3 = bmi088_.q3();

            *roll_imu_velocity = bmi088_.gx();
            *pitch_imu_velocity = bmi088_.gy();
            *yaw_imu_velocity = bmi088_.gz();

            *roll_imu_angle =
                std::atan2(2.0 * (q0 * q1 + q2 * q3), 1.0 - 2.0 * (q1 * q1 + q2 * q2));
            *pitch_imu_angle = std::asin(std::clamp(2.0 * (q0 * q2 - q3 * q1), -1.0, 1.0));
            *yaw_imu_angle = std::atan2(2.0 * (q0 * q3 + q1 * q2), 1.0 - 2.0 * (q2 * q2 + q3 * q3));
        }

    protected:
        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            if (data.is_fdcan || data.is_extended_can_id || data.is_remote_transmission)
                [[unlikely]]
                return;

            if (can == Spec::kCans.kCan2) {
                if (data.can_id == 0x141) {
                    joint[5].store_status(data.can_data);
                } else if (data.can_id == 0x145) {
                    joint[4].store_status(data.can_data);
                } else if (data.can_id == 0x144) {
                    joint[3].store_status(data.can_data);
                } else if (data.can_id == 0x147) {
                    gripper.store_status(data.can_data);
                }
            } else if (can == Spec::kCans.kCan1) {
                if (data.can_id == 0x143) {
                    joint[2].store_status(data.can_data);
                } else if (data.can_id == 0x142) {
                    joint[1].store_status(data.can_data);
                } else if (data.can_id == 0x141) {
                    joint[0].store_status(data.can_data);
                } else if (data.can_id == 0x148) {
                    image_pitch.store_status(data.can_data);
                }
            }
        }
        void accelerometer_receive_callback(const View::ImuAccelerometer& data) override {
            bmi088_.store_accelerometer_status(data.x, data.y, data.z);
        }

        void gyroscope_receive_callback(const View::ImuGyroscope& data) override {
            bmi088_.store_gyroscope_status(data.x, data.y, data.z);
        }

    private:
        device::LkMotor joint[6];
        device::LkMotor gripper;
        device::LkMotor image_pitch;
        device::Bmi088 bmi088_;

        OutputInterface<double> yaw_imu_velocity;
        OutputInterface<double> yaw_imu_angle;
        OutputInterface<double> pitch_imu_velocity;
        OutputInterface<double> pitch_imu_angle;
        OutputInterface<double> roll_imu_velocity;
        OutputInterface<double> roll_imu_angle;
        InputInterface<bool> gripper_calibration_done_signal_;
        bool last_gripper_calibration_done_signal{false};
        std::unique_ptr<librmcs::board::CBoard> board_;

    } armboard_;

    class LittleBoard final
        : public librmcs::board::RmcsBoardLite::Callback
        , rclcpp::Node {
    public:
        friend class ClimberEngineer;
        explicit LittleBoard(
            ClimberEngineer& engineer, EngineerCommand& engineer_command,
            const std::string& serial_filter)
            : rclcpp::Node{"little_board"}
            , Steering_motors(
                  {engineer, engineer_command, "/steering/steering/lf"},
                  {engineer, engineer_command, "/steering/steering/lb"},
                  {engineer, engineer_command, "/steering/steering/rb"},
                  {engineer, engineer_command, "/steering/steering/rf"})
            , Wheel_motors(
                  {engineer, engineer_command, "/steering/wheel/lf"},
                  {engineer, engineer_command, "/steering/wheel/lb"},
                  {engineer, engineer_command, "/steering/wheel/rb"},
                  {engineer, engineer_command, "/steering/wheel/rf"})
            , Track_motors(
                  {engineer, engineer_command, "/climber/track/l"},
                  {engineer, engineer_command, "/climber/track/r"})
            , Lift_motors(
                  {engineer, engineer_command, "/climber/lift/l"},
                  {engineer, engineer_command, "/climber/lift/r"})
            , power_meter(engineer, "/steering/power_meter")
            , big_yaw(engineer, engineer_command, "/chassis/big_yaw")
            , joint2_encoder_(engineer, "/arm/joint_2/encoder")
            , dr16_() {
            Steering_motors[0].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kGM6020, 1}
                    .set_reversed()
                    .set_encoder_zero_point(
                        static_cast<int>(
                            engineer.get_parameter("steering_lf_zero_point").as_int())));
            Steering_motors[1].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kGM6020, 2}
                    .set_reversed()
                    .set_encoder_zero_point(
                        static_cast<int>(
                            engineer.get_parameter("steering_lb_zero_point").as_int())));
            Steering_motors[2].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kGM6020, 3}
                    .set_reversed()
                    .set_encoder_zero_point(
                        static_cast<int>(
                            engineer.get_parameter("steering_rb_zero_point").as_int())));
            Steering_motors[3].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kGM6020, 4}
                    .set_reversed()
                    .set_encoder_zero_point(
                        static_cast<int>(
                            engineer.get_parameter("steering_rf_zero_point").as_int())));
            Wheel_motors[0].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 1}
                    .set_reversed()
                    .set_reduction_ratio(2232. / 169.));
            Wheel_motors[1].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 2}
                    .set_reversed()
                    .set_reduction_ratio(2232. / 169.));
            Wheel_motors[2].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 3}
                    .set_reversed()
                    .set_reduction_ratio(2232. / 169.));
            Wheel_motors[3].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 4}
                    .set_reversed()
                    .set_reduction_ratio(2232. / 169.));
            Track_motors[0].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 1}.set_reduction_ratio(
                    19.));
            Track_motors[1].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 4}
                    .set_reversed()
                    .set_reduction_ratio(19.));
            Lift_motors[0].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 2}
                    .set_reversed()
                    .enable_multi_turn_angle()
                    .set_reduction_ratio(19.));
            Lift_motors[1].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 3}
                    .enable_multi_turn_angle()
                    .set_reduction_ratio(19.));
            big_yaw.configure(
                device::LkMotor::Config{device::LkMotor::Type::kMG8010Ei36}
                    .set_reversed()
                    .set_encoder_zero_point(
                        static_cast<int>(engineer.get_parameter("big_yaw_zero_point").as_int())));
            joint2_encoder_.configure(
                device::Encoder::Config{device::Encoder::Type::kKTH7823}.set_encoder_zero_point(
                    static_cast<int>(engineer.get_parameter("joint2_zero_point").as_int())));

            engineer_command.register_input("/arm/enable_flag", is_arm_enable);

            steering_wheel_watchdog_.reset(100);

            board_ = std::make_unique<librmcs::board::RmcsBoardLite>(
                *this, static_cast<std::string>(serial_filter), librmcs::board::AdvancedOptions{});
        }
        ~LittleBoard() final {
            auto tx = board_->start_transmit();
            tx.can_transmit(
                Spec::kCans.kCan0, {
                                       .can_id = 0x1FE,
                                       .can_data =
                                           device::CanPacket8{
                                               device::CanPacket8::PaddingQuarter{},
                                               device::CanPacket8::PaddingQuarter{},
                                               device::CanPacket8::PaddingQuarter{},
                                               device::CanPacket8::PaddingQuarter{},
                                           }
                                               .as_bytes(),
                                   });
            tx.can_transmit(
                Spec::kCans.kCan1, {
                                       .can_id = 0x1FE,
                                       .can_data =
                                           device::CanPacket8{
                                               device::CanPacket8::PaddingQuarter{},
                                               device::CanPacket8::PaddingQuarter{},
                                               device::CanPacket8::PaddingQuarter{},
                                               device::CanPacket8::PaddingQuarter{},
                                           }
                                               .as_bytes(),
                                   });
            tx.can_transmit(
                Spec::kCans.kCan2, {
                                       .can_id = 0x1FE,
                                       .can_data =
                                           device::CanPacket8{
                                               device::CanPacket8::PaddingQuarter{},
                                               device::CanPacket8::PaddingQuarter{},
                                               device::CanPacket8::PaddingQuarter{},
                                               device::CanPacket8::PaddingQuarter{},
                                           }
                                               .as_bytes(),
                                   });
            tx.can_transmit(
                Spec::kCans.kCan2, {
                                       .can_id = 0x200,
                                       .can_data =
                                           device::CanPacket8{
                                               device::CanPacket8::PaddingQuarter{},
                                               device::CanPacket8::PaddingQuarter{},
                                               device::CanPacket8::PaddingQuarter{},
                                               device::CanPacket8::PaddingQuarter{},
                                           }
                                               .as_bytes(),
                                   });
            tx.can_transmit(
                Spec::kCans.kCan1, {
                                       .can_id = 0x200,
                                       .can_data =
                                           device::CanPacket8{
                                               device::CanPacket8::PaddingQuarter{},
                                               device::CanPacket8::PaddingQuarter{},
                                               device::CanPacket8::PaddingQuarter{},
                                               device::CanPacket8::PaddingQuarter{},
                                           }
                                               .as_bytes(),
                                   });
            tx.can_transmit(
                Spec::kCans.kCan0, {
                                       .can_id = 0x200,
                                       .can_data =
                                           device::CanPacket8{
                                               device::CanPacket8::PaddingQuarter{},
                                               device::CanPacket8::PaddingQuarter{},
                                               device::CanPacket8::PaddingQuarter{},
                                               device::CanPacket8::PaddingQuarter{},
                                           }
                                               .as_bytes(),
                                   });
            tx.can_transmit(
                Spec::kCans.kCan3, {
                                       .can_id = 0x142,
                                       .can_data = big_yaw.generate_disable_command().as_bytes(),
                                   });
        }
        void update() {
            for (auto& motor : Steering_motors) {
                motor.update_status();
            }
            for (auto& motor : Wheel_motors) {
                motor.update_status();
            }
            for (auto& motor : Track_motors) {
                motor.update_status();
            }
            for (auto& motor : Lift_motors) {
                motor.update_status();
            }
            big_yaw.update_status();
            joint2_encoder_.update_status();
            power_meter.update();
            dr16_.update_status();
        }
        void command() {

            bool is_chassis_enable{true};
            if (steering_wheel_watchdog_.tick_always()) {
                is_chassis_enable = false;
                chassis_disable();
            }
            static bool turn{false};
            auto tx = board_->start_transmit();
            if (turn) {
                tx.can_transmit(
                    Spec::kCans.kCan3, {
                                           .can_id = 0x142,
                                           .can_data = big_yaw.generate_torque_command().as_bytes(),
                                       });
                tx.can_transmit(
                    Spec::kCans.kCan2, {
                                           .can_id = 0x200,
                                           .can_data =
                                               device::CanPacket8{
                                                   Track_motors[0].generate_command(),
                                                   device::CanPacket8::PaddingQuarter{},
                                                   device::CanPacket8::PaddingQuarter{},
                                                   Track_motors[1].generate_command(),
                                               }
                                                   .as_bytes(),
                                       });
                if (is_chassis_enable)
                    tx.can_transmit(
                        Spec::kCans.kCan1, {
                                               .can_id = 0x200,
                                               .can_data =
                                                   device::CanPacket8{
                                                       device::CanPacket8::PaddingQuarter{},
                                                       device::CanPacket8::PaddingQuarter{},
                                                       Wheel_motors[2].generate_command(),
                                                       Wheel_motors[3].generate_command(),
                                                   }
                                                       .as_bytes(),
                                           });
                if (is_chassis_enable)
                    tx.can_transmit(
                        Spec::kCans.kCan0, {
                                               .can_id = 0x200,
                                               .can_data =
                                                   device::CanPacket8{
                                                       Wheel_motors[0].generate_command(),
                                                       Wheel_motors[1].generate_command(),
                                                       device::CanPacket8::PaddingQuarter{},
                                                       device::CanPacket8::PaddingQuarter{},
                                                   }
                                                       .as_bytes(),
                                           });
            } else {
                tx.can_transmit(
                    Spec::kCans.kCan2, {
                                           .can_id = 0x200,
                                           .can_data =
                                               device::CanPacket8{
                                                   device::CanPacket8::PaddingQuarter{},
                                                   Lift_motors[0].generate_command(),
                                                   Lift_motors[1].generate_command(),
                                                   device::CanPacket8::PaddingQuarter{},
                                               }
                                                   .as_bytes(),
                                       });
                if (is_chassis_enable)
                    tx.can_transmit(
                        Spec::kCans.kCan1, {
                                               .can_id = 0x1FE,
                                               .can_data =
                                                   device::CanPacket8{
                                                       device::CanPacket8::PaddingQuarter{},
                                                       device::CanPacket8::PaddingQuarter{},
                                                       Steering_motors[2].generate_command(),
                                                       Steering_motors[3].generate_command(),
                                                   }
                                                       .as_bytes(),
                                           });
                if (is_chassis_enable)
                    tx.can_transmit(
                        Spec::kCans.kCan0, {
                                               .can_id = 0x1FE,
                                               .can_data =
                                                   device::CanPacket8{
                                                       Steering_motors[0].generate_command(),
                                                       Steering_motors[1].generate_command(),
                                                       device::CanPacket8::PaddingQuarter{},
                                                       device::CanPacket8::PaddingQuarter{},
                                                   }
                                                       .as_bytes(),
                                           });
            }
            turn = !turn;
        }

    protected:
        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            if (data.is_fdcan || data.is_extended_can_id || data.is_remote_transmission)
                [[unlikely]]
                return;
            if (can == Spec::kCans.kCan0) {
                if (data.can_id == 0x205) {
                    Steering_motors[0].store_status(data.can_data);
                } else if (data.can_id == 0x206) {
                    Steering_motors[1].store_status(data.can_data);
                    steering_wheel_watchdog_.reset(100);
                } else if (data.can_id == 0x201) {
                    Wheel_motors[0].store_status(data.can_data);
                } else if (data.can_id == 0x202) {
                    Wheel_motors[1].store_status(data.can_data);
                    steering_wheel_watchdog_.reset(100);
                }
                steering_wheel_watchdog_.tick_always();
            } else if (can == Spec::kCans.kCan1) {
                if (data.can_id == 0x207) {
                    Steering_motors[2].store_status(data.can_data);
                    steering_wheel_watchdog_.reset(100);
                } else if (data.can_id == 0x208) {
                    Steering_motors[3].store_status(data.can_data);
                } else if (data.can_id == 0x203) {
                    Wheel_motors[2].store_status(data.can_data);
                    steering_wheel_watchdog_.reset(100);
                } else if (data.can_id == 0x204) {
                    Wheel_motors[3].store_status(data.can_data);
                }
                steering_wheel_watchdog_.tick_always();
            } else if (can == Spec::kCans.kCan2) {
                if (data.can_id == 0x201) {
                    Track_motors[0].store_status(data.can_data);
                } else if (data.can_id == 0x204) {
                    Track_motors[1].store_status(data.can_data);
                } else if (data.can_id == 0x202) {
                    Lift_motors[0].store_status(data.can_data);
                } else if (data.can_id == 0x203) {
                    Lift_motors[1].store_status(data.can_data);
                } else if (data.can_id == 0x205) {
                    joint2_encoder_.store_status(data.can_data);
                }
            } else if (can == Spec::kCans.kCan3) {
                if (data.can_id == 0x100) {
                    power_meter.store_status(data.can_data);
                } else if (data.can_id == 0x142) {
                    big_yaw.store_status(data.can_data);
                }
            }
        }

        void uart_receive_callback(const Spec::Uart& uart, const View::Uart& data) override {
            if (uart == Spec::kUarts.kDbus) {
                dr16_.store_status(data.uart_data);
            }
        }

    private:
        void chassis_disable() {
            static bool turn{false};
            auto tx = board_->start_transmit();
            if (!turn) {
                tx.can_transmit(
                    Spec::kCans.kCan0, {
                                           .can_id = 0x1FE,
                                           .can_data =
                                               device::CanPacket8{
                                                   device::CanPacket8::Quarter{0},
                                                   device::CanPacket8::Quarter{0},
                                                   device::CanPacket8::PaddingQuarter{},
                                                   device::CanPacket8::PaddingQuarter{},
                                               }
                                                   .as_bytes(),
                                       });
                tx.can_transmit(
                    Spec::kCans.kCan1, {
                                           .can_id = 0x1FE,
                                           .can_data =
                                               device::CanPacket8{
                                                   device::CanPacket8::PaddingQuarter{},
                                                   device::CanPacket8::PaddingQuarter{},
                                                   device::CanPacket8::Quarter{0},
                                                   device::CanPacket8::Quarter{0},
                                               }
                                                   .as_bytes(),
                                       });
            } else {
                tx.can_transmit(
                    Spec::kCans.kCan0, {
                                           .can_id = 0x200,
                                           .can_data =
                                               device::CanPacket8{
                                                   device::CanPacket8::Quarter{0},
                                                   device::CanPacket8::Quarter{0},
                                                   device::CanPacket8::PaddingQuarter{},
                                                   device::CanPacket8::PaddingQuarter{},
                                               }
                                                   .as_bytes(),
                                       });
                tx.can_transmit(
                    Spec::kCans.kCan1, {
                                           .can_id = 0x200,
                                           .can_data =
                                               device::CanPacket8{
                                                   device::CanPacket8::PaddingQuarter{},
                                                   device::CanPacket8::PaddingQuarter{},
                                                   device::CanPacket8::Quarter{0},
                                                   device::CanPacket8::Quarter{0},
                                               }
                                                   .as_bytes(),
                                       });
            }
            turn = !turn;
        }
        device::DjiMotor Steering_motors[4];
        device::DjiMotor Wheel_motors[4];
        device::DjiMotor Track_motors[2];
        device::DjiMotor Lift_motors[2];
        device::PowerMeter power_meter;
        device::LkMotor big_yaw;

        device::Encoder joint2_encoder_;

        device::Dr16 dr16_;

        InputInterface<bool> is_arm_enable;
        rmcs_utility::TickTimer steering_wheel_watchdog_;
        std::unique_ptr<librmcs::board::RmcsBoardLite> board_;
    } littleboard_;

    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr gimbal_calibrate_subscription_;
};

} // namespace rmcs_core::hardware
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::ClimberEngineer, rmcs_executor::Component)
