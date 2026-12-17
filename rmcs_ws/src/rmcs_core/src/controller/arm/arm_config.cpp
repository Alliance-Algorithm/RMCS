#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <mutex>
#include <numbers>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/visibility_control.hpp>
#include <rmcs_executor/component.hpp>
#include <stdexcept>
#include <string>
#include <urdf/model.h>
#include <vector>
namespace rmcs_core::controller::arm {
class ArmConfig
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    explicit ArmConfig()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true))
        , num_axis_(get_parameter("num_axis").as_int())
        , theta_jump_threshold_(
              has_parameter("theta_jump_threshold")
                  ? get_parameter("theta_jump_threshold").as_double()
                  : 0.1)
        , theta_jump_window_ms_(
              has_parameter("theta_jump_window_ms")
                  ? get_parameter("theta_jump_window_ms").as_int()
                  : 30)
        , angle_filters_(num_axis_)
        , joint_motor_angle(num_axis_)
        , joint_motor_velocity(num_axis_)
        , joint_motor_torque(num_axis_) {
        if (num_axis_ <= 0)
            throw std::invalid_argument("Parameter 'num_axis' must be positive");
        joint_names_.reserve(num_axis_);
        for (int64_t i = 0; i < num_axis_; ++i) {
            const auto index = std::to_string(i + 1);
            link.emplace_back(*this, "/arm/link_" + index);
            joint.emplace_back(*this, "/arm/joint_" + index);
            joint_names_.push_back("joint_" + index);
        }

        arm_urdf_sub = this->create_subscription<std_msgs::msg::String>(
            "/robot_description", rclcpp::QoS(1).transient_local().reliable(),
            [this](const std_msgs::msg::String::ConstSharedPtr& msg) { this->load_urdf(msg); });
        joint_states_pub =
            this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);

        for (int64_t i = 0; i < num_axis_; ++i) {
            register_input(
                "/arm/joint_" + std::to_string(i + 1) + "/motor/angle", joint_motor_angle[i]);
            register_input(
                "/arm/joint_" + std::to_string(i + 1) + "/motor/velocity", joint_motor_velocity[i]);
            register_input(
                "/arm/joint_" + std::to_string(i + 1) + "/motor/torque", joint_motor_torque[i]);
        }
        register_input("/arm/joint_2/encoder/angle", joint_encode_angle);
        register_output("urdf_loaded", is_load, false);
    };

    void update() override {
        std::lock_guard<std::mutex> lock(data_mutex_);
        for (int64_t i = 0; i < num_axis_; ++i) {
            const double raw_angle = (i == 1) ? *joint_encode_angle : *joint_motor_angle[i];
            joint[i].update(
                filter_angle(i, raw_angle), *joint_motor_velocity[i], *joint_motor_torque[i]);
        }
        static int count{0};
        if (++count >= 9) {
            count = 0;
            bool all_finite = true;
            for (int64_t i = 0; i < num_axis_; ++i) {
                const double pos = joint[i].get_angle();
                if (!std::isfinite(pos) || !std::isfinite(*joint_motor_velocity[i])) {
                    all_finite = false;
                    break;
                }
            }
            if (all_finite) {
                sensor_msgs::msg::JointState msg;
                msg.header.stamp    = this->now();
                msg.header.frame_id = "base_link";
                msg.name            = joint_names_;
                msg.position.resize(num_axis_);
                msg.velocity.resize(num_axis_);
                for (int64_t i = 0; i < num_axis_; ++i) {
                    msg.position[i] = joint[i].get_angle();
                    msg.velocity[i] = *joint_motor_velocity[i];
                }
                joint_states_pub->publish(msg);
            }
        }
    }

private:
    struct AngleFilter {
        bool initialized = false;
        double last_valid = NAN;
        int64_t reject_ticks = 0;
    };

    double filter_angle(int64_t i, double raw_angle) {
        auto& f = angle_filters_[i];
        if (!std::isfinite(raw_angle)) {
            f.initialized = false;
            f.last_valid = NAN;
            f.reject_ticks = 0;
            return raw_angle;
        }

        if (!f.initialized || theta_jump_threshold_ <= 0.0 || theta_jump_window_ms_ <= 0) {
            f.initialized = true;
            f.last_valid = raw_angle;
            f.reject_ticks = 0;
            return raw_angle;
        }

        const double delta = std::remainder(raw_angle - f.last_valid, 2.0 * std::numbers::pi);
        if (std::abs(delta) <= theta_jump_threshold_) {
            f.last_valid = raw_angle;
            f.reject_ticks = 0;
            return raw_angle;
        }

        ++f.reject_ticks;
        if (f.reject_ticks < theta_jump_window_ms_) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "Ignored joint_%lld theta jump: %.4f -> %.4f (delta=%+.4f rad)",
                static_cast<long long>(i + 1), f.last_valid, raw_angle, delta);
            return f.last_valid;
        }

        RCLCPP_WARN(
            get_logger(),
            "Resynced joint_%lld theta after %lld ms jump: %.4f -> %.4f (delta=%+.4f rad)",
            static_cast<long long>(i + 1), static_cast<long long>(f.reject_ticks), f.last_valid,
            raw_angle, delta);
        f.last_valid = raw_angle;
        f.reject_ticks = 0;
        return raw_angle;
    }

    const int64_t num_axis_;
    const double theta_jump_threshold_;
    const int64_t theta_jump_window_ms_;
    std::vector<AngleFilter> angle_filters_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_states_pub;

    void modify_link_length(const urdf::Model& model) {
        for (int64_t i = 0; i < num_axis_; ++i) {
            if (i + 1 < num_axis_) {
                const auto next_joint = model.getJoint("joint_" + std::to_string(i + 2));
                if (next_joint) {
                    const auto& p = next_joint->parent_to_joint_origin_transform.position;
                    link[i].load_length(std::hypot(p.x, p.y, p.z));
                } else {
                    link[i].load_length(0.0);
                }
            } else {
                link[i].load_length(0.0);
            }
        }
    }

    class Link {
    public:
        explicit Link(rmcs_executor::Component& status_component, const std::string& name_prefix) {
            status_component.register_output(
                name_prefix + "/com", com_,
                Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN()));
            status_component.register_output(name_prefix + "/length", length_, NAN);
            status_component.register_output(
                name_prefix + "/inertia", inertia_,
                Eigen::Matrix3d::Constant(std::numeric_limits<double>::quiet_NaN()));
            status_component.register_output(name_prefix + "/mass", mass_, NAN);
        }
        double get_mass() const { return *mass_; }
        double get_length() const { return *length_; }
        Eigen::Vector3d get_com() const { return *com_; }
        Eigen::Matrix3d get_inertia() const { return *inertia_; }

        void load_parameter(const double& m, const Eigen::Vector3d& c, const Eigen::Matrix3d& I) {
            *mass_    = m;
            *com_     = c;
            *inertia_ = I;
        }
        void load_length(const double& l) { *length_ = l; }

    private:
        OutputInterface<double> length_;
        OutputInterface<double> mass_;
        OutputInterface<Eigen::Vector3d> com_;
        OutputInterface<Eigen::Matrix3d> inertia_;
    };
    class Joint {
    public:
        explicit Joint(rmcs_executor::Component& status_component, const std::string& name_prefix) {
            status_component.register_output(name_prefix + "/lower_limit", lower_limit_, NAN);
            status_component.register_output(name_prefix + "/upper_limit", upper_limit_, NAN);
            status_component.register_output(name_prefix + "/velocity_limit", velocity_limit_, NAN);
            status_component.register_output(name_prefix + "/torque_limit", torque_limit_, NAN);
            status_component.register_output(name_prefix + "/theta", theta_, NAN);
            status_component.register_output(name_prefix + "/velocity", velocity_, NAN);
            status_component.register_output(name_prefix + "/torque", torque_, NAN);
            status_component.register_output(
                name_prefix + "/position", pos_,
                Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN()));
            status_component.register_output(name_prefix + "/friction", friction_, NAN);
        }

        double get_lower_limit() const { return *lower_limit_; }
        double get_upper_limit() const { return *upper_limit_; }
        double get_velocity_limit() const { return *velocity_limit_; }
        double get_torque_limit() const { return *torque_limit_; }
        double get_angle() { return *theta_; }

        void load_parameter(
            const double& upper, const double& lower, const double& vel, const double& torque,
            const Eigen::Vector3d& pos, const double& f) {
            *lower_limit_    = lower;
            *upper_limit_    = upper;
            *velocity_limit_ = vel;
            *torque_limit_   = torque;
            *pos_            = pos;
            *friction_       = f;
        }
        void update(const double& angle, const double& vel, const double& t) {
            *theta_    = angle;
            *velocity_ = vel;
            *torque_   = t;
        };

    private:
        OutputInterface<double> lower_limit_;
        OutputInterface<double> upper_limit_;
        OutputInterface<double> velocity_limit_;
        OutputInterface<double> torque_limit_;

        OutputInterface<double> theta_;
        OutputInterface<double> velocity_;
        OutputInterface<double> torque_;

        OutputInterface<double> friction_;

        OutputInterface<Eigen::Vector3d> pos_;
    };

    void load_urdf(const std_msgs::msg::String::ConstSharedPtr& msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (*is_load)
            return;
        const std::string& urdf_xml = msg->data;
        urdf::Model model;
        if (!model.initString(urdf_xml)) {
            RCLCPP_ERROR(get_logger(), "URDF parse failed");
            return;
        }
        for (int64_t i = 0; i < num_axis_; ++i) {
            const std::string link_name = "link_" + std::to_string(i + 1);
            auto link_urdf              = model.getLink(link_name);
            if (!link_urdf) {
                RCLCPP_ERROR(get_logger(), "URDF missing link: %s", link_name.c_str());
                return;
            }
            if (!link_urdf->inertial) {
                RCLCPP_ERROR(get_logger(), "URDF link has no inertial: %s", link_name.c_str());
                return;
            }
            const double mass = link_urdf->inertial->mass;

            const auto& p = link_urdf->inertial->origin.position;
            Eigen::Vector3d com(p.x, p.y, p.z);

            const auto& I = link_urdf->inertial;
            Eigen::Matrix3d inertia;
            inertia << I->ixx, I->ixy, I->ixz, I->ixy, I->iyy, I->iyz, I->ixz, I->iyz, I->izz;

            link[i].load_parameter(mass, com, inertia);

            const std::string joint_name = "joint_" + std::to_string(i + 1);
            auto joint_urdf              = model.getJoint(joint_name);
            if (!joint_urdf) {
                RCLCPP_ERROR(get_logger(), "URDF missing joint: %s", joint_name.c_str());
                return;
            }
            if (!joint_urdf->limits) {
                RCLCPP_ERROR(get_logger(), "URDF joint has no limits: %s", joint_name.c_str());
                return;
            }
            const auto& jp = joint_urdf->parent_to_joint_origin_transform.position;
            const Eigen::Vector3d joint_pos(jp.x, jp.y, jp.z);

            double friction = 0.0;
            if (joint_urdf->dynamics) {
                friction = joint_urdf->dynamics->friction;
            } else {
                RCLCPP_WARN(
                    get_logger(), "URDF joint %s has no <dynamics> tag; defaulting friction to 0.0",
                    joint_name.c_str());
            }

            joint[i].load_parameter(
                joint_urdf->limits->upper, joint_urdf->limits->lower, joint_urdf->limits->velocity,
                joint_urdf->limits->effort, joint_pos, friction);
        }
        modify_link_length(model);

        *is_load = true;
        arm_urdf_sub.reset();
    };

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr arm_urdf_sub;
    std::deque<Link> link;
    std::deque<Joint> joint;
    std::vector<std::string> joint_names_;

    OutputInterface<bool> is_load;
    std::mutex data_mutex_;

    std::vector<InputInterface<double>> joint_motor_angle;
    std::vector<InputInterface<double>> joint_motor_velocity;
    std::vector<InputInterface<double>> joint_motor_torque;
    InputInterface<double> joint_encode_angle;
};
} // namespace rmcs_core::controller::arm
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::controller::arm::ArmConfig, rmcs_executor::Component)
