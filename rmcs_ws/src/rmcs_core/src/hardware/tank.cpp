// Uncomment with the CAN scanner block below when probing buses.
// #include <algorithm>
// #include <array>
// #include <cstddef>
// #include <cstdint>
// #include <cstdio>
// #include <map>
#include <memory>
// #include <mutex>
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
            , joint1_(tank, tank_command, "/arm/joint_1/motor")
            , joint2_(tank, tank_command, "/arm/joint_2/motor")
            , joint3_(tank, tank_command, "/arm/joint_3/motor")
            , joint4_(tank, tank_command, "/arm/joint_4/motor")
            , joint5_(tank, tank_command, "/arm/joint_5/motor")
            , joint6_(tank, tank_command, "/arm/joint_6/motor")
            , joint7_(tank, tank_command, "/arm/joint_7/motor")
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

            joint1_.configure(
                LKMotorConfig{LKMotorType::MG5010E_i36V3}
                    .set_encoder_zero_point(zero_point("joint1_zero_point"))
                    .reverse());
            joint2_.configure(LKMotorConfig{LKMotorType::MF7015V210T}.set_gear_ratio(45.0));
            joint3_.configure(
                JimiDynamicConfig{JimiDynamicType::G6618}
                    .set_encoder_zero_point(zero_point("joint3_zero_point"))
                    .set_node_id(3));
            joint4_.configure(
                JimiDynamicConfig{JimiDynamicType::G6618}
                    .set_encoder_zero_point(zero_point("joint4_zero_point"))
                    .set_node_id(4));
            joint5_.configure(
                LKMotorConfig{LKMotorType::MG5010E_i10V3}.set_encoder_zero_point(
                    zero_point("joint5_zero_point")));
            joint6_.configure(
                LKMotorConfig{LKMotorType::MG5010E_i10V3}.set_encoder_zero_point(
                    zero_point("joint6_zero_point")));
            joint7_.configure(
                LKMotorConfig{LKMotorType::MHF6015}
                    .set_encoder_zero_point(zero_point("joint7_zero_point"))
                    .reverse());

            gripper_.configure(
                LKMotorConfig{LKMotorType::MG4005_i10V2}
                    .set_encoder_zero_point(zero_point("gripper_zero_point"))
                    .enable_multi_turn_angle()
                    .reverse());

            encoder_.configure(
                EncoderConfig{EncoderType::KTH7823}
                    .set_encoder_zero_point(zero_point("joint2_zero_point"))
                    .reverse());

            auto mit_gain = [&tank](const char* name) {
                return tank.has_parameter(name) ? tank.get_parameter(name).as_double() : 0.0;
            };
            joint3_mit_kp_ = mit_gain("joint3_mit_kp");
            joint3_mit_kd_ = mit_gain("joint3_mit_kd");
            joint4_mit_kp_ = mit_gain("joint4_mit_kp");
            joint4_mit_kd_ = mit_gain("joint4_mit_kd");
            if (tank.has_parameter("pid_active_joint"))
                pid_active_joint_ = static_cast<int>(tank.get_parameter("pid_active_joint").as_int());

            tank_command.register_input("/arm/joint_3/theta", joint3_theta_);
            tank_command.register_input("/arm/joint_4/theta", joint4_theta_);
            tank_command.register_input("/arm/joint_3/target_theta", joint3_target_theta_);
            tank_command.register_input("/arm/joint_4/target_theta", joint4_target_theta_);
            tank_command.register_input("/arm/pid_enabled", pid_enabled_, false);

            board_ = std::make_unique<librmcs::board::RmcsBoardLite>(
                *this, serial_filter, librmcs::board::AdvancedOptions{});
        }

        ~ArmBoard() final = default;

        void update() {
            joint1_.update();
            joint2_.update();
            joint3_.update();
            joint4_.update();
            joint5_.update();
            joint6_.update();
            joint7_.update();
            gripper_.update();
            encoder_.update();
            dr16_.update_status();

            if (!joint3_.has_feedback() || static_cast<int>(joint3_.get_state()) == 0x0F
                || !joint4_.has_feedback() || static_cast<int>(joint4_.get_state()) == 0x0F) {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 2000,
                    "G6618 feedback invalid: j3(rx=%d, err=0x%X) j4(rx=%d, err=0x%X)",
                    static_cast<int>(joint3_.has_feedback()),
                    static_cast<unsigned>(joint3_.get_state()),
                    static_cast<int>(joint4_.has_feedback()),
                    static_cast<unsigned>(joint4_.get_state()));
            }

            // log_can_scan();
        }

        void command() {
            // can_scan_step();
            // return;

            auto tx = board_->start_transmit();

            jimi_enable(joint3_, joint4_);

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
                const bool mit_pid_enabled = !pid_enabled_.ready() || *pid_enabled_;
                const bool j3_mit_active =
                    mit_pid_enabled && (pid_active_joint_ == 0 || pid_active_joint_ == 3);
                const bool j4_mit_active =
                    mit_pid_enabled && (pid_active_joint_ == 0 || pid_active_joint_ == 4);
                auto j3_cmd = joint3_.generate_mit_command(
                    *joint3_target_theta_, 0.0, j3_mit_active ? joint3_mit_kp_ : 0.0,
                    j3_mit_active ? joint3_mit_kd_ : 0.0, joint3_.get_control_torque(),
                    *joint3_theta_);
                auto j4_cmd = joint4_.generate_mit_command(
                    *joint4_target_theta_, 0.0, j4_mit_active ? joint4_mit_kp_ : 0.0,
                    j4_mit_active ? joint4_mit_kd_ : 0.0, joint4_.get_control_torque(),
                    *joint4_theta_);
                tx.can_transmit(
                    Spec::kCans.kCan0,
                    {.can_id = joint3_.get_mit_command_id(), .can_data = j3_cmd.as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan0,
                    {.can_id = joint4_.get_mit_command_id(), .can_data = j4_cmd.as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {.can_id = 0x141, .can_data = joint7_.generate_torque_command().as_bytes()});
                tx.can_transmit(
                    Spec::kCans.kCan1,
                    {.can_id = 0x148, .can_data = gripper_.generate_torque_command().as_bytes()});
            }
            even = !even;
        }

    protected:
        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            // std::size_t bus_idx = Spec::kCans.size();
            // for (std::size_t i = 0; i < Spec::kCans.size(); ++i) {
            //     if (can == Spec::kCans[i]) {
            //         bus_idx = i;
            //         break;
            //     }
            // }
            // ScanEntry entry;
            // entry.dlc = static_cast<uint8_t>(std::min<std::size_t>(data.can_data.size(), 8));
            // entry.is_extended = data.is_extended_can_id;
            // entry.is_fdcan = data.is_fdcan;
            // for (uint8_t i = 0; i < entry.dlc; ++i)
            //     entry.data[i] = static_cast<uint8_t>(data.can_data[i]);
            //
            // std::lock_guard<std::mutex> lock(scan_mutex_);
            // auto& stored = scan_entries_[{bus_idx, data.can_id}];
            // stored.data = entry.data;
            // stored.dlc = entry.dlc;
            // stored.is_extended = entry.is_extended;
            // stored.is_fdcan = entry.is_fdcan;
            // ++stored.count;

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

        device::LKMotor joint1_;
        device::LKMotor joint2_;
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
        device::LKMotor joint5_;
        device::LKMotor joint6_;
        device::LKMotor joint7_;
        device::LKMotor gripper_;
        device::Encoder encoder_;

        // Uncomment to probe all CAN buses with zero-torque / disable frames.
        // struct ScanEntry {
        //     std::array<uint8_t, 8> data{};
        //     uint8_t dlc = 0;
        //     bool is_extended = false;
        //     bool is_fdcan = false;
        //     uint32_t count = 0;
        // };
        //
        // void can_scan_step() {
        //     static int tick = 0;
        //     if (++tick < 5)
        //         return;
        //     tick = 0;
        //
        //     static std::size_t probe = 0;
        //     const std::size_t bus = probe / 48;
        //     const std::size_t sub = probe % 48;
        //     probe = (probe + 1) % (48 * Spec::kCans.size());
        //
        //     auto tx = board_->start_transmit();
        //     if (sub < 16) {
        //         tx.can_transmit(
        //             Spec::kCans[bus],
        //             {.can_id = static_cast<uint32_t>(0x141 + sub),
        //                 .can_data = device::LKMotor::lk_zero_torque_command().as_bytes()});
        //     } else if (sub < 32) {
        //         tx.can_transmit(
        //             Spec::kCans[bus],
        //             {.can_id = static_cast<uint32_t>(0x160 + (sub - 16)),
        //                 .can_data = device::JimiDynamic::close_command().as_bytes()});
        //     } else {
        //         static constexpr std::array<std::byte, 8> kJimiZeroTorqueMit{
        //             std::byte{0x7F}, std::byte{0xFF}, std::byte{0x7F}, std::byte{0xF0},
        //             std::byte{0x00}, std::byte{0x00}, std::byte{0x07}, std::byte{0xFF}};
        //         tx.can_transmit(
        //             Spec::kCans[bus],
        //             {.can_id = static_cast<uint32_t>(0x110 + (sub - 32)),
        //                 .can_data = kJimiZeroTorqueMit});
        //     }
        // }
        //
        // void log_can_scan() {
        //     static int tick = 0;
        //     if (++tick < 2000)
        //         return;
        //     tick = 0;
        //
        //     std::map<std::pair<std::size_t, uint32_t>, ScanEntry> snapshot;
        //     {
        //         std::lock_guard<std::mutex> lock(scan_mutex_);
        //         snapshot = scan_entries_;
        //     }
        //
        //     if (snapshot.empty()) {
        //         RCLCPP_INFO(get_logger(), "=== CAN Scan Summary ===\n(no CAN frames received yet)");
        //         return;
        //     }
        //
        //     std::string out = "=== CAN Scan Summary ===\n";
        //     for (const auto& [key, entry] : snapshot) {
        //         char line[128];
        //         const char* frame_type = entry.is_fdcan ? "fd" : (entry.is_extended ? "ext" : "std");
        //         int pos = std::snprintf(
        //             line, sizeof(line), "  CAN%zu | ID=0x%03X (%s) | cnt=%u | data=", key.first,
        //             key.second, frame_type, entry.count);
        //         for (uint8_t i = 0; i < entry.dlc && pos > 0 && static_cast<std::size_t>(pos) < sizeof(line); ++i) {
        //             pos += std::snprintf(
        //                 line + pos, sizeof(line) - static_cast<std::size_t>(pos),
        //                 i == 0 ? "%02X" : " %02X", entry.data[i]);
        //         }
        //         out += line;
        //         out += '\n';
        //     }
        //     RCLCPP_INFO(get_logger(), "%s", out.c_str());
        // }
        //
        // std::mutex scan_mutex_;
        // std::map<std::pair<std::size_t, uint32_t>, ScanEntry> scan_entries_;

        std::unique_ptr<librmcs::board::RmcsBoardLite> board_;
    };

    void calibrate_subscription_callback(std_msgs::msg::Int32::UniquePtr) {
        RCLCPP_INFO(
            get_logger(),
            "\njoint_1:%d\njoint_2:%u\njoint_3:%d\njoint_4:%d\njoint_5:%d\njoint_6:%d\n"
            "joint_7:%d\ngripper:%d",
            arm_board_.joint1_.get_raw_angle(), arm_board_.encoder_.get_raw_angle(),
            arm_board_.joint3_.get_raw_angle(), arm_board_.joint4_.get_raw_angle(),
            arm_board_.joint5_.get_raw_angle(), arm_board_.joint6_.get_raw_angle(),
            arm_board_.joint7_.get_raw_angle(), arm_board_.gripper_.get_raw_angle());
    }

    std::shared_ptr<TankCommand> tank_command_;
    std::unique_ptr<device::RemoteControl> remote_control_;
    ArmBoard arm_board_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr calibrate_subscription_;
};

} // namespace rmcs_core::hardware

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::Tank, rmcs_executor::Component)
