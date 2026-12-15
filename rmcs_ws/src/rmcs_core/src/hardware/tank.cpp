#include <memory>
#include <string>
#include <utility>

#include <librmcs/board/rmcs_board_lite.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>
#include <std_msgs/msg/int32.hpp>

#include "hardware/device/JimiDynamic.hpp"
#include "hardware/device/dr16.hpp"
#include "hardware/device/encorder.hpp"
#include "hardware/device/lk_motor.hpp"
#include "hardware/device/remote_control.hpp"

namespace rmcs_core::hardware {

class Tank
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    Tank()
        : Node{
            get_component_name(),
            rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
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
    class TankCommand : public rmcs_executor::Component {
    public:
        explicit TankCommand(Tank& tank)
            : tank_(tank) {}

        void update() override { tank_.command(); }

    private:
        Tank& tank_;
    };

    class ArmBoard final
        : public librmcs::board::RmcsBoardLite::Callback
        , rclcpp::Node {
    public:
        friend class Tank;

        explicit ArmBoard(Tank& tank, TankCommand& tank_command, const std::string& serial_filter)
            : rclcpp::Node{"arm_board"}
            , joint_1_(tank, tank_command, "/arm/joint_1/motor")
            , joint_2_(tank, tank_command, "/arm/joint_2/motor")
            , joint_3_(tank, tank_command, "/arm/joint_3/motor")
            , joint_4_(tank, tank_command, "/arm/joint_4/motor")
            , joint_5_(tank, tank_command, "/arm/joint_5/motor")
            , joint_6_(tank, tank_command, "/arm/joint_6/motor")
            , joint_7_(tank, tank_command, "/arm/joint_7/motor")
            , gripper_(tank, tank_command, "/arm/gripper/motor")
            , encoder_(tank, "/arm/joint_2/encoder") {
            using device::EncoderConfig;
            using device::EncoderType;
            using device::JimiDynamicConfig;
            using device::JimiDynamicType;
            using device::LKMotorConfig;
            using device::LKMotorType;

            auto zero_point = [&tank](const char* name) {
                return static_cast<int>(tank.get_parameter(name).as_int());
            };

            joint_1_.configure(
                LKMotorConfig{LKMotorType::MG5010E_i36V3}
                    .set_encoder_zero_point(zero_point("joint1_zero_point"))
                    .reverse());
            joint_2_.configure(LKMotorConfig{LKMotorType::MF7015V210T}.set_gear_ratio(45.0));
            joint_3_.configure(
                JimiDynamicConfig{JimiDynamicType::G6618}
                    .set_encoder_zero_point(zero_point("joint3_zero_point"))
                    .set_node_id(3));
            joint_4_.configure(
                JimiDynamicConfig{JimiDynamicType::G6618}
                    .set_encoder_zero_point(zero_point("joint4_zero_point"))
                    .set_node_id(4));
            joint_5_.configure(
                LKMotorConfig{LKMotorType::MG5010E_i10V3}.set_encoder_zero_point(
                    zero_point("joint5_zero_point")));
            joint_6_.configure(
                LKMotorConfig{LKMotorType::MG5010E_i10V3}.set_encoder_zero_point(
                    zero_point("joint6_zero_point")));
            joint_7_.configure(
                LKMotorConfig{LKMotorType::MHF6015}.set_encoder_zero_point(
                    zero_point("joint7_zero_point")));

            gripper_.configure(
                LKMotorConfig{LKMotorType::MG4005_i10V2}
                    .set_encoder_zero_point(zero_point("gripper_zero_point"))
                    .enable_multi_turn_angle()
                    .reverse());

            encoder_.configure(
                EncoderConfig{EncoderType::KTH7823}.set_encoder_zero_point(
                    zero_point("joint2_zero_point")));

            board_ = std::make_unique<librmcs::board::RmcsBoardLite>(
                *this, serial_filter, librmcs::board::AdvancedOptions{});
        }

        ~ArmBoard() final = default;

        void update() {
            joint_1_.update();
            joint_2_.update();
            joint_3_.update();
            joint_4_.update();
            joint_5_.update();
            joint_6_.update();
            joint_7_.update();
            gripper_.update();
            encoder_.update();
            dr16_.update_status();
        }

        void command() {
            auto tx = board_->start_transmit();

            jimi_enable(joint_3_, joint_4_);

            static bool even = false;
            if (even) {
                tx.can_transmit(
                    Spec::kCans.kCan0,
                    {.can_id = 0x141, .can_data = joint_1_.generate_torque_command().as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan0,
                    {.can_id = 0x142, .can_data = joint_2_.generate_torque_command().as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {.can_id = 0x145, .can_data = joint_5_.generate_torque_command().as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {.can_id = 0x141, .can_data = joint_6_.generate_torque_command().as_bytes()});
            } else {
                tx.can_transmit(
                    Spec::kCans.kCan0,
                    {.can_id = joint_3_.get_torque_command_id(), .can_data = joint_3_.generate_torque_command().as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan0,
                    {.can_id = joint_4_.get_torque_command_id(), .can_data = joint_4_.generate_torque_command().as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {.can_id = 0x147, .can_data = joint_7_.generate_torque_command().as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {.can_id = 0x148, .can_data = gripper_.generate_torque_command().as_bytes()});
            }
            even = !even;
        }

    protected:
        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            if (data.is_fdcan || data.is_extended_can_id || data.is_remote_transmission)
                [[unlikely]]
                return;

            if (can == Spec::kCans.kCan0) {
                switch (data.can_id) {
                case 0x141: joint_1_.store_status(data.can_data); break;
                case 0x142: joint_2_.store_status(data.can_data); break;
                case 0x183: joint_3_.store_status(data.can_data); break;
                case 0x184: joint_4_.store_status(data.can_data); break;
                default: break;
                }
            } else if (can == Spec::kCans.kCan1) {
                switch (data.can_id) {
                case 0x145: joint_5_.store_status(data.can_data); break;
                case 0x141: joint_6_.store_status(data.can_data); break;
                case 0x147: joint_7_.store_status(data.can_data); break;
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
        template <typename... JimiMotors>
        void jimi_enable(JimiMotors&... motors) {
            const auto switch_left = dr16_.switch_left();
            const auto switch_right = dr16_.switch_right();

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

        device::Dr16 dr16_;

        device::LKMotor joint_1_;
        device::LKMotor joint_2_;
        device::JimiDynamic joint_3_;
        device::JimiDynamic joint_4_;
        device::LKMotor joint_5_;
        device::LKMotor joint_6_;
        device::LKMotor joint_7_;
        device::LKMotor gripper_;
        device::Encoder encoder_;

        std::unique_ptr<librmcs::board::RmcsBoardLite> board_;
    };

    void calibrate_subscription_callback(std_msgs::msg::Int32::UniquePtr) {
        RCLCPP_INFO(
            get_logger(),
            "\njoint_1:%d\njoint_2:%u\njoint_3:%d\njoint_4:%d\njoint_5:%d\njoint_6:%d\n"
            "joint_7:%d\ngripper:%d",
            arm_board_.joint_1_.get_raw_angle(), arm_board_.encoder_.get_raw_angle(),
            arm_board_.joint_3_.get_raw_angle(), arm_board_.joint_4_.get_raw_angle(),
            arm_board_.joint_5_.get_raw_angle(), arm_board_.joint_6_.get_raw_angle(),
            arm_board_.joint_7_.get_raw_angle(), arm_board_.gripper_.get_raw_angle());
    }

    std::shared_ptr<TankCommand> tank_command_;
    std::unique_ptr<device::RemoteControl> remote_control_;
    ArmBoard arm_board_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr calibrate_subscription_;
};

} // namespace rmcs_core::hardware

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::Tank, rmcs_executor::Component)
