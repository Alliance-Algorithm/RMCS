#include "hardware/device/JimiDynamic.hpp"
#include "hardware/device/bmi088.hpp"
#include "hardware/device/can_packet.hpp"
#include "hardware/device/dji_motor.hpp"
#include "hardware/device/dm_motor.hpp"
#include "hardware/device/dr16.hpp"
#include "hardware/device/encorder.hpp"
#include "hardware/device/lk_motor.hpp"
#include "hardware/device/remote_control.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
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
#include <rmcs_msgs/imu_snapshot.hpp>
#include <rmcs_msgs/serial_interface.hpp>
#include <rmcs_msgs/switch.hpp>
#include <rmcs_utility/tick_timer.hpp>
#include <std_msgs/msg/int32.hpp>
#include <string>
#include <utility>
#include <variant>

namespace rmcs_core::hardware {

class Tank
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    Tank()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , logger_(get_logger())
        , tank_command_(create_partner_component<TankCommand>("tank_command_", *this))
        , arm_board_(*this, *tank_command_, get_parameter("board_serial_arm_board").as_string()) {
        calibrate_subscription_ = create_subscription<std_msgs::msg::Int32>(
            "/calibrate", rclcpp::QoS{0}, [this](std_msgs::msg::Int32::UniquePtr&& msg) {
                calibrate_subscription_callback(std::move(msg));
            });

        remote_control_ = std::make_unique<device::RemoteControl>(*this, arm_board_.dr16_);
    }

    ~Tank() override = default;
    void update() override {
        arm_board_.update();
        remote_control_->update();
    }
    void command() { arm_board_.command(); }

private:
    void calibrate_subscription_callback(std_msgs::msg::Int32::UniquePtr) {
        RCLCPP_INFO(
            this->get_logger(),
            "\njoint_1:%d\njoint_2:%u\njoint_3:%d\njoint_4:%d\njoint_5:%d\njoint_6:"
            "%d\njoint_7:%d\ngripper:%d",
            std::get<device::LKMotor>(arm_board_.joint_[0]).get_raw_angle(),
            arm_board_.encoder_.get_raw_angle(),
            std::get<device::JimiDynamic>(arm_board_.joint_[2]).get_raw_angle(),
            std::get<device::JimiDynamic>(arm_board_.joint_[3]).get_raw_angle(),
            std::get<device::LKMotor>(arm_board_.joint_[4]).get_raw_angle(),
            std::get<device::LKMotor>(arm_board_.joint_[5]).get_raw_angle(),
            std::get<device::LKMotor>(arm_board_.joint_[6]).get_raw_angle(),
            arm_board_.gripper_.get_raw_angle());
    }

    rclcpp::Logger logger_;
    class TankCommand : public rmcs_executor::Component {
    public:
        explicit TankCommand(Tank& tank)
            : tank_(tank) {}
        void update() override { tank_.command(); }

        Tank& tank_;
    };
    std::shared_ptr<TankCommand> tank_command_;

    std::unique_ptr<device::RemoteControl> remote_control_;

    class ArmBoard final
        : public librmcs::board::RmcsBoardLite::Callback
        , rclcpp::Node {
    public:
        using JointMotor = std::variant<device::LKMotor, device::JimiDynamic>;

        friend class Tank;
        explicit ArmBoard(
            Tank& tank, [[maybe_unused]] TankCommand& tank_command,
            const std::string& serial_filter)
            : rclcpp::Node{"arm_board"}
            , joint_{JointMotor{std::in_place_type<device::LKMotor>, tank, tank_command, "/arm/joint_1/motor"},
                     JointMotor{std::in_place_type<device::LKMotor>, tank, tank_command, "/arm/joint_2/motor"},
                     JointMotor{std::in_place_type<device::JimiDynamic>, tank, tank_command, "/arm/joint_3/motor"},
                     JointMotor{std::in_place_type<device::JimiDynamic>, tank, tank_command, "/arm/joint_4/motor"},
                     JointMotor{std::in_place_type<device::LKMotor>, tank, tank_command, "/arm/joint_5/motor"},
                     JointMotor{std::in_place_type<device::LKMotor>, tank, tank_command, "/arm/joint_6/motor"},
                     JointMotor{std::in_place_type<device::LKMotor>, tank, tank_command, "/arm/joint_7/motor"},}
            , gripper_(tank, tank_command, "/arm/gripper/motor")
            , encoder_(tank, "/arm/joint_2/encoder") {

            std::get<device::LKMotor>(joint_[0]).configure(
                device::LKMotorConfig{device::LKMotorType::MG5010E_i36V3}
                    .set_encoder_zero_point(
                        static_cast<uint16_t>(tank.get_parameter("joint1_zero_point").as_int()))
                    .reverse());
            std::get<device::LKMotor>(joint_[1]).configure(
                device::LKMotorConfig{device::LKMotorType::MF7015V210T}.set_gear_ratio(45.0));
            std::get<device::JimiDynamic>(joint_[2]).configure(
                device::JimiDynamicConfig{device::JimiDynamicType::G6618}
                    .set_encoder_zero_point(
                        static_cast<uint16_t>(tank.get_parameter("joint3_zero_point").as_int()))
                    .set_node_id(3));
            std::get<device::JimiDynamic>(joint_[3]).configure(
                device::JimiDynamicConfig{device::JimiDynamicType::G6618}
                    .set_encoder_zero_point(
                        static_cast<uint16_t>(tank.get_parameter("joint4_zero_point").as_int()))
                    .set_node_id(4));
            std::get<device::LKMotor>(joint_[4]).configure(
                device::LKMotorConfig{device::LKMotorType::MG5010E_i10V3}.set_encoder_zero_point(
                    static_cast<uint16_t>(tank.get_parameter("joint5_zero_point").as_int())));
            std::get<device::LKMotor>(joint_[5]).configure(
                device::LKMotorConfig{device::LKMotorType::MG5010E_i10V3}.set_encoder_zero_point(
                    static_cast<uint16_t>(tank.get_parameter("joint6_zero_point").as_int())));
            std::get<device::LKMotor>(joint_[6]).configure(
                device::LKMotorConfig{device::LKMotorType::MHF6015}.set_encoder_zero_point(
                    static_cast<uint16_t>(tank.get_parameter("joint7_zero_point").as_int())));

            gripper_.configure(
                device::LKMotorConfig{device::LKMotorType::MG4005_i10V2}
                    .set_encoder_zero_point(
                        static_cast<uint16_t>(tank.get_parameter("gripper_zero_point").as_int()))
                    .enable_multi_turn_angle()
                    .reverse());

            encoder_.configure(
                device::EncoderConfig{device::EncoderType::KTH7823}.set_encoder_zero_point(
                    static_cast<int>(tank.get_parameter("joint2_zero_point").as_int())));

            board_ = std::make_unique<librmcs::board::RmcsBoardLite>(
                *this, static_cast<std::string>(serial_filter), librmcs::board::AdvancedOptions{});
        }
        ~ArmBoard() final {}

        void update() {
            update_motor();
            encoder_.update();
            dr16_.update_status();
        }
        void command() {
            auto tx = board_->start_transmit();

            static bool even = false;
            static auto& joint3_motor = std::get<device::JimiDynamic>(joint_[2]);
            static auto& joint4_motor = std::get<device::JimiDynamic>(joint_[3]);

            jimi_enable(joint3_motor, joint4_motor);

            if (even) {
                tx.can_transmit(
                    Spec::kCans.kCan0, {.can_id = 0x141,
                                        .can_data = std::get<device::LKMotor>(joint_[0])
                                                        .generate_torque_command()
                                                        .as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan0, {.can_id = 0x142,
                                        .can_data = std::get<device::LKMotor>(joint_[1])
                                                        .generate_torque_command()
                                                        .as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan1, {.can_id = 0x145,
                                        .can_data = std::get<device::LKMotor>(joint_[4])
                                                        .generate_torque_command()
                                                        .as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan1, {.can_id = 0x141,
                                        .can_data = std::get<device::LKMotor>(joint_[5])
                                                        .generate_torque_command()
                                                        .as_bytes()});

            } else {

                tx.can_transmit(
                    Spec::kCans.kCan0,
                    {.can_id = joint3_motor.get_torque_command_id(),
                     .can_data = joint3_motor.generate_torque_command().as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan0,
                    {.can_id = joint4_motor.get_torque_command_id(),
                     .can_data = joint4_motor.generate_torque_command().as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan1, {.can_id = 0x147,
                                        .can_data = std::get<device::LKMotor>(joint_[6])
                                                        .generate_torque_command()
                                                        .as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {.can_id = 0x148, .can_data = gripper_.generate_torque_command().as_bytes()});
            }
            even = !even;
        }

    private:
        void update_motor() {
            for (auto& motor_id : joint_) {
                std::visit([](auto& motor) { motor.update(); }, motor_id);
            }
            gripper_.update();
        }

        template <typename... JimiMotors>
        void jimi_enable(JimiMotors&... motors) {
            auto switch_left = dr16_.switch_left();
            auto switch_right = dr16_.switch_right();

            static int enable_step = 0;
            static bool even = false;

            if ((switch_left == rmcs_msgs::Switch::UNKNOWN
                 || switch_right == rmcs_msgs::Switch::UNKNOWN)
                || (switch_left == rmcs_msgs::Switch::DOWN
                    && switch_right == rmcs_msgs::Switch::DOWN)) {
                auto tx = board_->start_transmit();
                (..., tx.can_transmit(
                    Spec::kCans.kCan0,
                    {.can_id = motors.get_close_id(), .can_data = motors.close_command().as_bytes()}));

                enable_step = 0;
                even = false;
                return;
            }

            constexpr int kClearErrorCount = 5;
            constexpr int kEnableCount = 5;
            if (enable_step >= kClearErrorCount + kEnableCount)
                return;

            even = !even;
            if (!even)
                return;

            auto tx = board_->start_transmit();
            if (enable_step < kClearErrorCount) {
                (..., tx.can_transmit(
                    Spec::kCans.kCan0,
                    {.can_id = motors.get_clear_error_id(), .can_data = motors.clear_error_command().as_bytes()}));
            } else {
                (..., tx.can_transmit(
                    Spec::kCans.kCan0,
                    {.can_id = motors.get_enable_id(), .can_data = motors.enable_command().as_bytes()}));
            }
            ++enable_step;
        }

    protected:
        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            if (data.is_fdcan || data.is_extended_can_id || data.is_remote_transmission)
                [[unlikely]]
                return;

            if (can == Spec::kCans.kCan0) {
                switch (data.can_id) {
                case 0x141: std::get<device::LKMotor>(joint_[0]).store_status(data.can_data); break;
                case 0x142: std::get<device::LKMotor>(joint_[1]).store_status(data.can_data); break;
                case 0x183:
                    std::get<device::JimiDynamic>(joint_[2]).store_status(data.can_data);
                    break;
                case 0x184:
                    std::get<device::JimiDynamic>(joint_[3]).store_status(data.can_data);
                    break;
                default: break;
                }
            } else if (can == Spec::kCans.kCan1) {
                switch (data.can_id) {
                case 0x145: std::get<device::LKMotor>(joint_[4]).store_status(data.can_data); break;
                case 0x141: std::get<device::LKMotor>(joint_[5]).store_status(data.can_data); break;
                case 0x147: std::get<device::LKMotor>(joint_[6]).store_status(data.can_data); break;
                case 0x148: gripper_.store_status(data.can_data); break;
                default: break;
                }
            } else if (can == Spec::kCans.kCan2) {
                if (data.can_id == 0x205)
                    encoder_.store_status(data.can_data);
            }
        }

        void uart_receive_callback(const Spec::Uart& uart, const View::Uart& data) override {
            if (uart == Spec::kUarts.kDbus) {
                dr16_.store_status(data.uart_data);
            }
        }

    private:
        device::Dr16 dr16_;

        std::array<JointMotor, 7> joint_;
        device::LKMotor gripper_;
        device::Encoder encoder_;

        std::unique_ptr<librmcs::board::RmcsBoardLite> board_;

    } arm_board_;

    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr calibrate_subscription_;
};

} // namespace rmcs_core::hardware
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::Tank, rmcs_executor::Component)
