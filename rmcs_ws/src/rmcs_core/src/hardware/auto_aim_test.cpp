#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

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
#include <rmcs_msgs/keyboard.hpp>
#include <rmcs_msgs/mouse.hpp>
#include <rmcs_msgs/serial_interface.hpp>
#include <rmcs_msgs/switch.hpp>
#include <rmcs_utility/ring_buffer.hpp>
#include <std_msgs/msg/int32.hpp>

#include "hardware/device/bmi088_ekf.hpp"
#include "hardware/device/board_clock_lifter.hpp"
#include "hardware/device/can_packet.hpp"
#include "hardware/device/dji_motor.hpp"
#include "hardware/device/dr16.hpp"
#include "hardware/device/lk_motor.hpp"

namespace rmcs_core::hardware {

class AutoAimTest
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    AutoAimTest()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , logger_(get_logger())
        , auto_aim_command_(create_partner_component<AutoAimCommand>("auto_aim_command", *this))
        , muzzle_speed_monitor_(
              create_partner_component<MuzzleSpeedMonitor>(
                  "auto_aim_muzzle_speed", *this,
                  get_parameter_or("muzzle_speed_min_change", 0.001)))
        , shooter_(*this, *auto_aim_command_)
        , gimbal_(*this, *auto_aim_command_)
        , lite_board_(
              *this, shooter_, gimbal_, get_parameter("board_serial_lite_board").as_string()) {
        register_output("/remote/switch/left", switch_left_, rmcs_msgs::Switch::UNKNOWN);
        register_output("/remote/switch/right", switch_right_, rmcs_msgs::Switch::UNKNOWN);
        register_output("/remote/joystick/left", joystick_left_, Eigen::Vector2d::Zero());
        register_output("/remote/joystick/right", joystick_right_, Eigen::Vector2d::Zero());
        register_output("/remote/keyboard", keyboard_, rmcs_msgs::Keyboard::zero());
        register_output("/remote/mouse", mouse_, rmcs_msgs::Mouse::zero());
        register_output(
            "/remote/rotary_knob_switch", rotary_knob_switch_, rmcs_msgs::Switch::UNKNOWN);
        register_output("/remote/rotary_knob", rotary_knob_, 0.0);

        gimbal_calibrate_subscription_ = create_subscription<std_msgs::msg::Int32>(
            "/gimbal/calibrate", rclcpp::QoS{1}, [this](std_msgs::msg::Int32::UniquePtr&&) {
                calibrate_requested_.store(true, std::memory_order_relaxed);
            });
    }

    ~AutoAimTest() override = default;

    void update() override {
        shooter_.update();
        gimbal_.update();
        if (calibrate_requested_.exchange(false, std::memory_order_relaxed))
            log_calibration();
        lite_board_.update();
        update_remote();
    }

    void command() { lite_board_.command(); }

private:
    using BoardSpec = librmcs::board::RmcsBoardLite::Callback::Spec;
    using BoardView = librmcs::board::RmcsBoardLite::Callback::View;

    class LiteBoard;

    void log_calibration() {
        RCLCPP_INFO(
            logger_, "yaw_raw=%d (%.4f rad), pitch_raw=%d (%.4f rad), feeder_raw=%d (%.4f rad)",
            gimbal_.yaw_motor_.get_raw_angle(), gimbal_.yaw_motor_.get_angle(),
            gimbal_.pitch_motor_.get_raw_angle(), gimbal_.pitch_motor_.get_angle(),
            shooter_.bullet_feeder_motor_.get_raw_angle(),
            shooter_.bullet_feeder_motor_.get_angle());
    }

    void update_remote() {
        const auto& dr16 = lite_board_.dr16_;
        const bool valid = dr16.valid();

        *switch_left_ = valid ? dr16.switch_left() : rmcs_msgs::Switch::UNKNOWN;
        *switch_right_ = valid ? dr16.switch_right() : rmcs_msgs::Switch::UNKNOWN;
        *joystick_left_ = valid ? dr16.joystick_left() : Eigen::Vector2d::Zero();
        *joystick_right_ = valid ? dr16.joystick_right() : Eigen::Vector2d::Zero();
        *keyboard_ = valid ? dr16.keyboard() : rmcs_msgs::Keyboard::zero();
        *mouse_ = valid ? dr16.mouse() : rmcs_msgs::Mouse::zero();
        *rotary_knob_switch_ = valid ? dr16.rotary_knob_switch() : rmcs_msgs::Switch::UNKNOWN;
        // 与 device::RemoteControl 保持一致：转发原始值，负值 = 上拨
        *rotary_knob_ = valid ? dr16.rotary_knob() : 0.0;
    }

    class AutoAimCommand : public rmcs_executor::Component {
    public:
        explicit AutoAimCommand(AutoAimTest& auto_aim)
            : auto_aim_(auto_aim) {}
        void update() override { auto_aim_.command(); }

        AutoAimTest& auto_aim_;
    };

    class MuzzleSpeedMonitor : public rmcs_executor::Component {
    public:
        MuzzleSpeedMonitor(AutoAimTest& auto_aim, double min_change)
            : auto_aim_(auto_aim)
            , min_change_(min_change) {
            register_input("/referee/shooter/initial_speed", initial_speed_);
            register_output("/shooting/muzzle_speed", muzzle_speed_, 0.0);
        }

        void update() override {
            const auto speed = static_cast<double>(*initial_speed_);
            *muzzle_speed_ = speed;

            if (std::abs(speed - last_logged_) < min_change_)
                return;
            last_logged_ = speed;

            RCLCPP_INFO(auto_aim_.logger_, "muzzle speed: %.3f m/s", speed);
        }

    private:
        AutoAimTest& auto_aim_;
        const double min_change_;

        double last_logged_ = 0.0;

        InputInterface<float> initial_speed_;
        OutputInterface<double> muzzle_speed_;
    };

    class Shooter final {
    public:
        friend class AutoAimTest;
        friend class LiteBoard;

        Shooter(AutoAimTest& auto_aim, AutoAimCommand& auto_aim_command)
            : friction_motors_(
                  {auto_aim, auto_aim_command, "/shooting/friction_motor/upper"},
                  {auto_aim, auto_aim_command, "/shooting/friction_motor/left"},
                  {auto_aim, auto_aim_command, "/shooting/friction_motor/right"})
            , gripper_motor_(auto_aim, auto_aim_command, "/shooting/gripper_motor")
            , bullet_feeder_motor_(auto_aim, auto_aim_command, "/gimbal/bullet_feeder") {
            friction_motors_[0].configure(
                device::DjiMotorConfig{device::DjiMotorType::M3508}.reverse().set_reduction_ratio(
                    1.0));
            friction_motors_[1].configure(
                device::DjiMotorConfig{device::DjiMotorType::M3508}.set_reduction_ratio(1.0));
            friction_motors_[2].configure(
                device::DjiMotorConfig{device::DjiMotorType::M3508}.reverse().set_reduction_ratio(
                    1.0));
            gripper_motor_.configure(
                device::DjiMotorConfig{device::DjiMotorType::M3508}
                    .enable_multi_turn_angle()
                    .set_reduction_ratio(1.0));
            bullet_feeder_motor_.configure(
                device::LKMotorConfig{device::LKMotorType::MG5010E_i10V3}
                    .reverse()
                    .enable_multi_turn_angle());
        }

        void update() {
            for (auto& motor : friction_motors_)
                motor.update();
            gripper_motor_.update();
            bullet_feeder_motor_.update();
        }

        void command(auto& tx) {
            tx.can_transmit(
                BoardSpec::kCans.kCan1,
                {
                    .can_id = 0x200,
                    .can_data =
                        device::CanPacket8{
                            friction_motors_[0].generate_command(),
                            friction_motors_[1].generate_command(),
                            friction_motors_[2].generate_command(),
                            gripper_motor_.generate_command(),
                        }
                            .as_bytes(),
                });
            // CAN2：拨弹盘 LK MG5010E（ID 1 → 0x141），独占一路，不和云台抢带宽
            tx.can_transmit(
                BoardSpec::kCans.kCan2,
                {
                    .can_id = 0x141,
                    .can_data = bullet_feeder_motor_.generate_torque_command().as_bytes(),
                });
        }

        void transmit_zero_torque(auto& tx) {
            tx.can_transmit(
                BoardSpec::kCans.kCan1,
                {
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
                BoardSpec::kCans.kCan2,
                {
                    .can_id = 0x141,
                    .can_data = bullet_feeder_motor_.lk_zero_torque_command().as_bytes(),
                });
        }

        bool can_receive_callback(const BoardSpec::Can& can, const BoardView::Can& data) {
            if (can == BoardSpec::kCans.kCan1) {
                if (data.can_id == 0x201) {
                    friction_motors_[0].store_status(data.can_data);
                    return true;
                }
                if (data.can_id == 0x202) {
                    friction_motors_[1].store_status(data.can_data);
                    return true;
                }
                if (data.can_id == 0x203) {
                    friction_motors_[2].store_status(data.can_data);
                    return true;
                }
                if (data.can_id == 0x204) {
                    gripper_motor_.store_status(data.can_data);
                    return true;
                }
            } else if (can == BoardSpec::kCans.kCan2) {
                if (data.can_id == 0x141) {
                    bullet_feeder_motor_.store_status(data.can_data);
                    return true;
                }
            }
            return false;
        }

    private:
        device::DjiMotor friction_motors_[3];
        device::DjiMotor gripper_motor_;
        device::LKMotor bullet_feeder_motor_;
    };

    class Gimbal final {
    public:
        friend class AutoAimTest;
        friend class LiteBoard;

        Gimbal(AutoAimTest& auto_aim, AutoAimCommand& auto_aim_command)
            : logger_(auto_aim.logger_)
            , yaw_motor_(auto_aim, auto_aim_command, "/gimbal/yaw")
            , pitch_motor_(auto_aim, auto_aim_command, "/gimbal/pitch")
            , bmi088_(make_bmi088_config(auto_aim))
            , exposure_gpio_(resolve_exposure_gpio(auto_aim, logger_)) {
            yaw_motor_.configure(make_gimbal_motor_config(auto_aim, "yaw", false));
            pitch_motor_.configure(make_gimbal_motor_config(auto_aim, "pitch", true));

            auto_aim.register_output("/tf", tf_);
            // tf_description.hpp 中 ImuLink 默认带 +90° Z 偏置；清零后统一由 imu_rpy 描述安装朝向
            tf_->set_transform<rmcs_description::PitchLink, rmcs_description::ImuLink>(
                Eigen::AngleAxisd{0.0, Eigen::Vector3d::UnitZ()});

            constexpr double nan = std::numeric_limits<double>::quiet_NaN();
            auto_aim.register_output("/gimbal/yaw/velocity_imu", yaw_velocity_imu_, nan);
            auto_aim.register_output("/gimbal/pitch/velocity_imu", pitch_velocity_imu_, nan);
            auto_aim.register_output("/gimbal/auto_aim/imu_snapshot", imu_snapshot_);
            auto_aim.register_output("/gimbal/auto_aim/exposure_signal", exposure_signal_);
        }

        void configure_gpio(auto& tx) {
            if (exposure_gpio_ != nullptr) {
                tx.gpio_digital_read(
                    *exposure_gpio_, {
                                         .period_ms = 0,
                                         .asap = false,
                                         .rising_edge = false,
                                         .falling_edge = true,
                                         .capture_timestamp = true,
                                         .pull = librmcs::data::GpioPull::kUp,
                                     });
            }
        }

        void update() {
            yaw_motor_.update();
            pitch_motor_.update();

            using namespace rmcs_description; // NOLINT(google-build-using-namespace)
            tf_->set_state<GimbalCenterLink, YawLink>(yaw_motor_.get_angle());
            tf_->set_state<YawLink, PitchLink>(pitch_motor_.get_angle());
            update_imu();
        }

        void command(auto& tx) {
            // CAN3：云台两轴，命令/反馈 ID = 0x140 + 电机 ID
            //   yaw   ID 2 → 0x142
            //   pitch ID 4 → 0x144
            tx.can_transmit(
                BoardSpec::kCans.kCan3,
                {
                    .can_id = 0x142,
                    .can_data = yaw_motor_.generate_torque_command().as_bytes(),
                });
            tx.can_transmit(
                BoardSpec::kCans.kCan3,
                {
                    .can_id = 0x144,
                    .can_data = pitch_motor_.generate_torque_command().as_bytes(),
                });
        }

        void transmit_zero_torque(auto& tx) {
            // yaw / pitch 也要各发一遍，否则它们会保持崩溃前最后一帧的力矩
            tx.can_transmit(
                BoardSpec::kCans.kCan3,
                {
                    .can_id = 0x142,
                    .can_data = yaw_motor_.lk_zero_torque_command().as_bytes(),
                });
            tx.can_transmit(
                BoardSpec::kCans.kCan3,
                {
                    .can_id = 0x144,
                    .can_data = pitch_motor_.lk_zero_torque_command().as_bytes(),
                });
        }

        bool can_receive_callback(const BoardSpec::Can& can, const BoardView::Can& data) {
            if (can != BoardSpec::kCans.kCan3)
                return false;
            if (data.can_id == 0x142) {
                yaw_motor_.store_status(data.can_data);
                return true;
            }
            if (data.can_id == 0x144) {
                pitch_motor_.store_status(data.can_data);
                return true;
            }
            return false;
        }

        void gpio_digital_read_result_callback(
            const BoardSpec::Gpio& gpio, const BoardView::GpioDigital& data) {
            if (exposure_gpio_ == nullptr || gpio != *exposure_gpio_ || !data.timestamp_quarter_us)
                return;

            if (const auto timestamp =
                    board_clock_lifter_.lift_timestamp(*data.timestamp_quarter_us))
                exposure_signal_.emit(*timestamp);
        }

        void accelerometer_receive_callback(const BoardView::ImuAccelerometer& data) {
            const auto timestamp = board_clock_lifter_.advance_timebase(data.timestamp_quarter_us);
            bmi088_.push_accelerometer_sample(data.x, data.y, data.z, timestamp);
        }

        void gyroscope_receive_callback(const BoardView::ImuGyroscope& data) {
            const auto timestamp = board_clock_lifter_.lift_timestamp(data.timestamp_quarter_us);
            if (!timestamp.has_value())
                return;

            if (const auto snapshot =
                    bmi088_.try_update_with_gyroscope_sample(data.x, data.y, data.z, *timestamp)) {
                imu_snapshot_.emit(*snapshot);
            }
        }

    private:
        static device::LKMotorConfig make_gimbal_motor_config(
            AutoAimTest& auto_aim, const std::string& axis_name, bool default_reversed = false) {
            auto config =
                device::LKMotorConfig{device::LKMotorType::MG5010E_i10V3}.set_encoder_zero_point(
                    static_cast<int>(
                        auto_aim.get_parameter(axis_name + "_encoder_zero_point").as_int()));
            if (default_reversed != auto_aim.get_parameter_or(axis_name + "_reversed", false))
                config.reverse();
            return config;
        }

        static device::Bmi088Ekf::Config make_bmi088_config(AutoAimTest& auto_aim) {
            const auto rpy =
                auto_aim.get_parameter_or("imu_rpy", std::vector<double>{0.0, 0.0, 0.0});
            if (rpy.size() != 3 || !std::all_of(rpy.begin(), rpy.end(), [](double v) {
                    return std::isfinite(v);
                })) {
                throw std::invalid_argument{
                    "Parameter 'imu_rpy' must contain 3 finite numbers [roll, pitch, yaw]"};
            }
            const Eigen::Matrix3d pitch_from_sensor =
                (Eigen::AngleAxisd{rpy[2], Eigen::Vector3d::UnitZ()}
                 * Eigen::AngleAxisd{rpy[1], Eigen::Vector3d::UnitY()}
                 * Eigen::AngleAxisd{rpy[0], Eigen::Vector3d::UnitX()})
                    .toRotationMatrix();
            return {.body_to_sensor = pitch_from_sensor.transpose()};
        }

        static const BoardSpec::Gpio*
            resolve_exposure_gpio(AutoAimTest& auto_aim, const rclcpp::Logger& logger) {
            const auto name =
                auto_aim.get_parameter_or<std::string>("exposure_sync_gpio", "uart1_tx");
            if (name.empty() || name == "none")
                return nullptr;
            if (name == "uart1_tx")
                return &BoardSpec::kGpios.kUart1Tx;
            if (name == "uart1_rx")
                return &BoardSpec::kGpios.kUart1Rx;
            if (name == "uart0_tx" || name == "uart0_rx") {
                RCLCPP_WARN(
                    logger, "exposure_sync_gpio='%s' shares UART0 pins with referee serial!",
                    name.c_str());
                return name == "uart0_tx" ? &BoardSpec::kGpios.kUart0Tx
                                          : &BoardSpec::kGpios.kUart0Rx;
            }
            throw std::invalid_argument{"Unknown exposure_sync_gpio: '" + name + "'"};
        }

        void update_imu() {
            const auto snapshot = bmi088_.snapshot();
            if (!snapshot)
                return;

            using namespace rmcs_description; // NOLINT(google-build-using-namespace)
            tf_->set_transform<ImuLink, OdomImu>(snapshot->orientation.conjugate());

            const auto gyro_yaw =
                fast_tf::cast<YawLink>(PitchLink::DirectionVector{snapshot->gyro_body}, *tf_);
            *yaw_velocity_imu_ = gyro_yaw->z();
            *pitch_velocity_imu_ = snapshot->gyro_body.y();
        }

        rclcpp::Logger logger_;

        device::LKMotor yaw_motor_;
        device::LKMotor pitch_motor_;
        device::Bmi088Ekf bmi088_;
        device::BoardClockLifter board_clock_lifter_;
        const BoardSpec::Gpio* const exposure_gpio_;

        OutputInterface<rmcs_description::Tf> tf_;
        OutputInterface<double> yaw_velocity_imu_;
        OutputInterface<double> pitch_velocity_imu_;
        EventOutputInterface<rmcs_msgs::ImuSnapshot> imu_snapshot_;
        EventOutputInterface<rmcs_msgs::BoardClock::time_point> exposure_signal_;
    };

    class LiteBoard final : public librmcs::board::RmcsBoardLite::Callback {
    public:
        friend class AutoAimTest;

        LiteBoard(
            AutoAimTest& auto_aim, Shooter& shooter, Gimbal& gimbal,
            const std::string& serial_filter)
            : shooter_(shooter)
            , gimbal_(gimbal) {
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
            auto_aim.register_output("/referee/serial", referee_serial_, std::move(referee_serial));

            board_ = std::make_unique<librmcs::board::RmcsBoardLite>(
                *this, static_cast<std::string>(serial_filter), librmcs::board::AdvancedOptions{});
            auto tx = board_->start_transmit();
            tx.uart_config(Spec::kUarts.kUart0, {.baudrate = 115200});
            gimbal_.configure_gpio(tx);
        }

        ~LiteBoard() final {
            if (!board_)
                return;
            try {
                // 连发多帧零力矩：每次独立发包，避免单次总线抖动全部丢失
                for (int i = 0; i < 10; i++) {
                    auto tx = board_->start_transmit();
                    shooter_.transmit_zero_torque(tx);
                    gimbal_.transmit_zero_torque(tx);
                }
            } catch (...) {
            }
        }

        void update() { dr16_.update_status(); }

        void command() {
            auto tx = board_->start_transmit();
            shooter_.command(tx);
            gimbal_.command(tx);
        }

    protected:
        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            // 非标准 CAN 帧直接丢弃：后面按 8 字节标准帧解包，FD/扩展帧格式不同
            if (data.is_fdcan || data.is_extended_can_id || data.is_remote_transmission)
                [[unlikely]]
                return;

            if (shooter_.can_receive_callback(can, data))
                return;
            gimbal_.can_receive_callback(can, data);
        }

        void uart_receive_callback(const Spec::Uart& uart, const View::Uart& data) override {
            if (uart == Spec::kUarts.kDbus) {
                dr16_.store_status(data.uart_data);
            } else if (uart == Spec::kUarts.kUart0) {
                auto* uart_data = data.uart_data.data();
                referee_ring_buffer_.push_back_n(
                    [&uart_data]() noexcept { return *uart_data++; }, data.uart_data.size());
            }
        }

        void gpio_digital_read_result_callback(
            const Spec::Gpio& gpio, const View::GpioDigital& data) override {
            gimbal_.gpio_digital_read_result_callback(gpio, data);
        }

        void accelerometer_receive_callback(const View::ImuAccelerometer& data) override {
            gimbal_.accelerometer_receive_callback(data);
        }

        void gyroscope_receive_callback(const View::ImuGyroscope& data) override {
            gimbal_.gyroscope_receive_callback(data);
        }

    private:
        Shooter& shooter_;
        Gimbal& gimbal_;

        device::Dr16 dr16_;
        rmcs_utility::RingBuffer<std::byte> referee_ring_buffer_{4096};
        OutputInterface<rmcs_msgs::SerialInterface> referee_serial_;

        // 放在最后：析构时最先销毁，保证回调线程停下后其他成员才析构
        std::unique_ptr<librmcs::board::RmcsBoardLite> board_;
    };

    rclcpp::Logger logger_;
    std::shared_ptr<AutoAimCommand> auto_aim_command_;
    std::shared_ptr<MuzzleSpeedMonitor> muzzle_speed_monitor_;

    OutputInterface<rmcs_msgs::Switch> switch_left_;
    OutputInterface<rmcs_msgs::Switch> switch_right_;
    OutputInterface<Eigen::Vector2d> joystick_left_;
    OutputInterface<Eigen::Vector2d> joystick_right_;
    OutputInterface<rmcs_msgs::Keyboard> keyboard_;
    OutputInterface<rmcs_msgs::Mouse> mouse_;
    OutputInterface<rmcs_msgs::Switch> rotary_knob_switch_;
    OutputInterface<double> rotary_knob_;

    std::atomic<bool> calibrate_requested_{false};

    Shooter shooter_;
    Gimbal gimbal_;
    LiteBoard lite_board_;

    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr gimbal_calibrate_subscription_;
};

} // namespace rmcs_core::hardware
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::AutoAimTest, rmcs_executor::Component)
