#include "controller/pid/pid_calculator.hpp"
#include "std_msgs/msg/string.hpp"
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iterator>
#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <memory>
#include <numbers>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_utility/normalize_angle.hpp>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <vector>
namespace rmcs_core::controller::arm {

class ArmSolver final
    : public rmcs_executor::Component
    , public rclcpp::Node {

    using TorqueVec = Eigen::ArrayXd;

    struct KdlModel {
        KDL::Chain chain;
        std::vector<unsigned int> q_index;
    };

public:
    explicit ArmSolver()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true))
        , num_axis_(get_parameter("num_axis").as_int())
        , joint_control_torque(num_axis_)
        , joint_target_theta(num_axis_)
        , joint_lower_limit(num_axis_)
        , joint_upper_limit(num_axis_)
        , joint_friction(num_axis_)
        , joint_velocity(num_axis_)
        , joint_theta(num_axis_)
        , link_mass(num_axis_)
        , link_length(num_axis_)
        , link_com(num_axis_) {
        if (num_axis_ <= 0)
            throw std::invalid_argument("Parameter 'num_axis' must be positive");

        tau_cmd_.resize(num_axis_);
        tau_term_.resize(num_axis_);
        joint_vel_.resize(num_axis_);
        tau_c_.resize(num_axis_);
        speed_threshold_.resize(num_axis_);
        kdl_q_.resize(static_cast<unsigned int>(num_axis_));
        kdl_tau_g_.resize(static_cast<unsigned int>(num_axis_));

        joint_angle_pid_controller.reserve(num_axis_);
        joint_vel_pid_controller.reserve(num_axis_);
        for (int64_t i = 0; i < num_axis_; ++i) {
            const std::string joint_param_prefix = "joint_" + std::to_string(i + 1);
            joint_angle_pid_controller.push_back(
                pid::make_pid_calculator(*this, joint_param_prefix + "_angle_", 0.0, 0.0, 0.0));
            joint_vel_pid_controller.push_back(
                pid::make_pid_calculator(*this, joint_param_prefix + "_vel_", 0.0, 0.0, 0.0));
        }

        if (this->has_parameter("friction_speed_threshold")) {
            const auto thresholds =
                this->get_parameter("friction_speed_threshold").as_double_array();
            if (std::ssize(thresholds) != num_axis_)
                throw std::invalid_argument(
                    "Parameter 'friction_speed_threshold' length must match 'num_axis'");
            for (int64_t i = 0; i < num_axis_; ++i) {
                if (!(thresholds[i] > 0.0))
                    throw std::invalid_argument(
                        "Parameter 'friction_speed_threshold' entries must be positive");
                speed_threshold_(i) = thresholds[i];
            }
        } else if (num_axis_ == 6) {
            speed_threshold_ << 0.6, 0.2, 0.5, 0.6, 0.6, 0.6;
        } else {
            speed_threshold_.fill(0.6);
        }

        for (int64_t i = 0; i < num_axis_; ++i) {
            const std::string joint_prefix = "/arm/joint_" + std::to_string(i + 1);
            register_input(joint_prefix + "/theta", joint_theta[i]);
            register_input(joint_prefix + "/target_theta", joint_target_theta[i]);
            register_input(joint_prefix + "/lower_limit", joint_lower_limit[i]);
            register_input(joint_prefix + "/upper_limit", joint_upper_limit[i]);
            register_input(joint_prefix + "/velocity", joint_velocity[i]);
            register_input(joint_prefix + "/friction", joint_friction[i]);

            register_output(joint_prefix + "/motor/control_torque", joint_control_torque[i], NAN);
        }

        for (int64_t i = 0; i < num_axis_; ++i) {
            const std::string link_prefix = "/arm/link_" + std::to_string(i + 1);
            register_input(link_prefix + "/mass", link_mass[i]);
            register_input(link_prefix + "/com", link_com[i]);
            register_input(link_prefix + "/length", link_length[i]);
        }

        urdf_subscription_ = this->create_subscription<std_msgs::msg::String>(
            "/robot_description", rclcpp::QoS(1).transient_local().reliable(),
            [this](const std_msgs::msg::String::ConstSharedPtr& msg) {
                load_kdl_model(msg->data);
            });

        register_input("urdf_loaded", is_loaded);
        register_input("/arm/joint_4/position", joint4_position);
        register_input("/arm/enable_flag", is_arm_enable);
        register_output("/arm/pid_enabled", pid_enabled_output_, false);

        const auto list = this->get_parameter("controller_list").as_string_array();
        load_controller_list(list);

        if (this->has_parameter("pid_active_joint")) {
            pid_active_joint_ = this->get_parameter("pid_active_joint").as_int();
            if (pid_active_joint_ < 0 || pid_active_joint_ > num_axis_)
                throw std::invalid_argument(
                    "Parameter 'pid_active_joint' must be in [0, num_axis]");
        }
    }

    void update() override {
        const auto model = latest_received_model_.load(std::memory_order_acquire);
        static int log_tick = 0;

        if (!*is_loaded || !model) {
            for (int64_t i = 0; i < num_axis_; ++i)
                *joint_control_torque[i] = NAN;
            *pid_enabled_output_ = false;
            if (++log_tick >= 500) {
                log_tick = 0;
                // RCLCPP_INFO(
                //     get_logger(), "enable=OFF (urdf_loaded=%d, kdl_ready=%d)",
                //     static_cast<int>(*is_loaded), model ? 1 : 0);
            }
            last_arm_enable_ = false;
            return;
        }

        if (in_use_model_ != model) {
            in_use_dyn_param_.reset();
            in_use_model_ = model;
            in_use_dyn_param_ = std::make_unique<KDL::ChainDynParam>(
                in_use_model_->chain, KDL::Vector(0.0, 0.0, -9.81));
        }

        tau_cmd_.setZero();
        if (*is_arm_enable) {
            if (!last_arm_enable_) {
                for (auto& pid : joint_angle_pid_controller)
                    pid.reset();
                for (auto& pid : joint_vel_pid_controller)
                    pid.reset();
            }
            for (auto fn : controller_list) {
                (this->*fn)(tau_term_);
                tau_cmd_ += tau_term_;
            }
        } else {
            calculate_zero_torque(tau_cmd_);
        }
        const bool state_changed = (*is_arm_enable != last_arm_enable_);
        last_arm_enable_ = *is_arm_enable;
        *pid_enabled_output_ = *is_arm_enable && pid_enabled_;
        for (int64_t i = 0; i < num_axis_; ++i) {
            *joint_control_torque[i] = tau_cmd_(i);
        }
        if (state_changed || ++log_tick >= 500) {
            log_tick = 0;
            char buf[256];
            int pos = std::snprintf(
                buf, sizeof(buf), "enable=%s | tau_cmd(Nm):", *is_arm_enable ? "ON" : "OFF");
            for (int64_t i = 0; i < num_axis_ && pos > 0 && pos < static_cast<int>(sizeof(buf));
                 ++i) {
                pos += std::snprintf(
                    buf + pos, sizeof(buf) - static_cast<std::size_t>(pos), " j%lld=%+.3f",
                    static_cast<long long>(i + 1), tau_cmd_(i));
            }
            // RCLCPP_INFO(get_logger(), "%s", buf);
        }
        //*joint_control_torque[5] = NAN;
    }

private:
    using controller_type = void (ArmSolver::*)(TorqueVec&);

    void load_kdl_model(const std::string& urdf_xml) {
        auto building_model = std::make_shared<KdlModel>();

        try {
            KDL::Tree tree;
            if (!kdl_parser::treeFromString(urdf_xml, tree))
                throw std::runtime_error("kdl_parser::treeFromString failed");

            const std::string tip_link = "link_" + std::to_string(num_axis_);
            if (!tree.getChain("base_link", tip_link, building_model->chain))
                throw std::runtime_error("KDL::Tree::getChain failed: base_link -> " + tip_link);

            const auto& chain = building_model->chain;
            const auto expected_joints = static_cast<unsigned int>(num_axis_);
            if (chain.getNrOfJoints() != expected_joints) {
                throw std::runtime_error(
                    "Expected a " + std::to_string(num_axis_) + "-DOF KDL chain, but got "
                    + std::to_string(chain.getNrOfJoints()) + " joints");
            }

            std::unordered_map<std::string, unsigned int> joint_indices;
            joint_indices.reserve(chain.getNrOfJoints());
            unsigned int next_q_index = 0;
            for (unsigned int s = 0; s < chain.getNrOfSegments(); ++s) {
                const auto& joint = chain.getSegment(s).getJoint();
                if (joint.getType() != KDL::Joint::Fixed) {
                    joint_indices.emplace(joint.getName(), next_q_index++);
                }
            }

            building_model->q_index.resize(num_axis_);
            for (int64_t i = 0; i < num_axis_; ++i) {
                const std::string joint_name = "joint_" + std::to_string(i + 1);
                const auto it = joint_indices.find(joint_name);
                if (it == joint_indices.end())
                    throw std::runtime_error("KDL joint not found in chain: " + joint_name);

                building_model->q_index[i] = it->second;
                // RCLCPP_INFO(
                //     this->get_logger(), "KDL joint[%lld]: name=%s, q_index=%u",
                //     static_cast<long long>(i), joint_name.c_str(), it->second);
            }

            // RCLCPP_INFO(
            //     get_logger(), "KDL model loaded: segments=%u, joints=%u (base_link -> %s)",
            //     chain.getNrOfSegments(), chain.getNrOfJoints(), tip_link.c_str());

            latest_received_model_.store(building_model, std::memory_order_release);
        } catch (const std::exception& err) {
            RCLCPP_ERROR(this->get_logger(), "KDL URDF parse failed: %s", err.what());
        }
    }

    void calculate_pid(TorqueVec& tau_pid) {
        auto clamp_target_theta = [this](int64_t idx, double target_theta) {
            const double lower_limit = *joint_lower_limit[idx];
            const double upper_limit = *joint_upper_limit[idx];
            const double clamped_target = std::clamp(target_theta, lower_limit, upper_limit);

            return clamped_target;
        };

        tau_pid.setZero();

        for (int64_t i = 0; i < num_axis_; ++i) {
            if (pid_active_joint_ != 0 && (i + 1) != pid_active_joint_)
                continue;

            const double current_theta = *joint_theta[i];
            const double target_theta = clamp_target_theta(i, *joint_target_theta[i]);
            const double current_vel = *joint_velocity[i];

            const double angle_error = rmcs_utility::normalize_angle(target_theta - current_theta);
            const double target_vel = joint_angle_pid_controller[i].update(angle_error);
            const double vel_error = target_vel - current_vel;

            tau_pid(i) = joint_vel_pid_controller[i].update(vel_error);
        }
    }
    void calculate_friction_compensation(TorqueVec& tau_f) {
        // tau_f = tau_c * tanh(dq / v0)
        // joint1, joint5, joint6 = 0 on 6-DOF (manually disabled, feel was not good)
        // no viscous friction

        for (int64_t i = 0; i < num_axis_; ++i) {
            joint_vel_(i) = *joint_velocity[i];
            tau_c_(i) = *joint_friction[i];
        }

        tau_f = tau_c_ * (joint_vel_ / speed_threshold_).tanh();

        if (num_axis_ == 6) {
            tau_f(0) = 0.0;
            // tau_f(1) = 0.0;
            tau_f(4) = 0.0;
            tau_f(5) = 0.0;
        }
    }

    void calculate_gravity_compensation_with_kdl(TorqueVec& tau_g) {
        tau_g.setZero();

        if (!in_use_model_ || !in_use_dyn_param_)
            return;

        for (int64_t i = 0; i < num_axis_; ++i) {
            const double theta = *joint_theta[i];
            kdl_q_(in_use_model_->q_index[i]) = std::isfinite(theta) ? theta : 0.0;
        }

        const int ret = in_use_dyn_param_->JntToGravity(kdl_q_, kdl_tau_g_);
        if (ret != KDL::SolverI::E_NOERROR) {
            RCLCPP_ERROR_THROTTLE(
                get_logger(), *get_clock(), 1000, "KDL JntToGravity failed with error %d", ret);
            return;
        }

        for (int64_t i = 0; i < num_axis_; ++i) {
            tau_g(i) = kdl_tau_g_(in_use_model_->q_index[i]);
        }
    }

    void calculate_gravity_compensation(TorqueVec& tau_g) {
        tau_g.setZero();
        if (num_axis_ != 6) {
            RCLCPP_WARN_ONCE(
                get_logger(),
                "Analytical gravity compensation only supports 6 axes; outputting zero gravity "
                "torque for %lld axes",
                static_cast<long long>(num_axis_));
            return;
        }

        // The gravity compensation theoretical calculation for joint1 and joint6 is 0.
        static constexpr double g = 9.81;
        static constexpr double reverse = -1.0;
        const double theta_1 = -(*joint_theta[1]);
        const double theta_2 = -*joint_theta[2] + std::numbers::pi / 2.0;
        const double theta_4 = -*joint_theta[3];
        const double theta_3 = -*joint_theta[4];

        const double mass_1 = *link_mass[1];
        const double mass_2 = (*link_mass[3] + *link_mass[2]);
        const double mass_3 = (*link_mass[4] + *link_mass[5]);

        const double l_1m = link_com[1]->y();
        const double l_2m = ((link_com[2]->y() * (*link_mass[2]))
                             + ((joint4_position->y() + link_com[3]->z()) * (*link_mass[3])))
                          / ((*link_mass[2] + *link_mass[3]));
        constexpr double l_3m = 0.08;

        const double l1 = *link_length[1];
        const double l2 = *link_length[2];
        const double s12 = sin(theta_1 + theta_2);

        const double x = sin(theta_3) * cos(theta_4);
        const double phi = std::asin(std::clamp(x, -1.0, 1.0));
        const double denom = std::sqrt(std::max(0.0, 1.0 - x * x));

        const double k_5 = (denom > 0.0) ? ((cos(theta_3) * cos(theta_4)) / denom) : 0.0;

        const double k = l_3m * sin(theta_1 + theta_2 + phi);

        const double joint_5_tau_g = (-k * mass_3 * k_5) * g;
        const double joint_4_tau_g = (-mass_3 * l_3m * sin(theta_3) * sin(theta_4) * s12) * g;
        const double joint_3_tau_g = (-l_2m * s12 * mass_2 - (l2 * s12 + k) * mass_3) * g;

        const double k_2 = -l_1m * sin(theta_1) * mass_1;
        const double j_2 = -l1 * sin(theta_1) - l_2m * s12;
        const double i_2 = -(l1 * sin(theta_1) + l2 * s12 + k);
        const double joint2_tau_g = (k_2 + j_2 * mass_2 + i_2 * mass_3) * g;

        tau_g(1) = reverse * joint2_tau_g;
        tau_g(2) = reverse * joint_3_tau_g;
        tau_g(3) = joint_4_tau_g;
        tau_g(4) = reverse * joint_5_tau_g;
    }
    void calculate_zero_torque(TorqueVec& tau) { tau.fill(NAN); }

    static constexpr std::array<std::tuple<std::string_view, controller_type>, 5> term_table_{
        {{"gravity", &ArmSolver::calculate_gravity_compensation},
         {"gravity_kdl", &ArmSolver::calculate_gravity_compensation_with_kdl},
         {"pid", &ArmSolver::calculate_pid},
         {"friction", &ArmSolver::calculate_friction_compensation},
         {"zero_torque", &ArmSolver::calculate_zero_torque}}};

    std::vector<controller_type> controller_list;

    void load_controller_list(const std::vector<std::string>& list) {
        controller_list.clear();
        controller_list.reserve(list.size());
        pid_enabled_ = false;
        // record's string_views point into list's elements; list must outlive record
        std::unordered_set<std::string_view> record;
        record.reserve(list.size());

        for (const auto& l : list) {
            const std::string_view sv{l};

            if (!record.insert(sv).second)
                continue;

            bool matched = false;
            for (const auto& [name, fn] : term_table_) {
                if (sv == name) {
                    controller_list.push_back(fn);
                    if (sv == "pid")
                        pid_enabled_ = true;
                    matched = true;
                    break;
                }
            }

            if (!matched) {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "Unknown enable_terms entry: '%s' (allowed: gravity, gravity_kdl, pid, "
                    "friction, zero_torque)",
                    l.c_str());
            }
        }
    }
    const int64_t num_axis_;
    int64_t pid_active_joint_{0};
    std::atomic<std::shared_ptr<const KdlModel>> latest_received_model_{nullptr};
    std::shared_ptr<const KdlModel> in_use_model_;
    std::unique_ptr<KDL::ChainDynParam> in_use_dyn_param_;
    KDL::JntArray kdl_q_;
    KDL::JntArray kdl_tau_g_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr urdf_subscription_;

    TorqueVec tau_cmd_;
    TorqueVec tau_term_;
    TorqueVec joint_vel_;
    TorqueVec tau_c_;
    TorqueVec speed_threshold_;

    std::vector<pid::PidCalculator> joint_angle_pid_controller;
    std::vector<pid::PidCalculator> joint_vel_pid_controller;

    std::vector<OutputInterface<double>> joint_control_torque;

    std::vector<InputInterface<double>> joint_target_theta;
    std::vector<InputInterface<double>> joint_lower_limit;
    std::vector<InputInterface<double>> joint_upper_limit;
    std::vector<InputInterface<double>> joint_friction;
    std::vector<InputInterface<double>> joint_velocity;
    std::vector<InputInterface<double>> joint_theta;
    std::vector<InputInterface<double>> link_mass;
    std::vector<InputInterface<double>> link_length;
    std::vector<InputInterface<Eigen::Vector3d>> link_com;

    InputInterface<Eigen::Vector3d> joint4_position;
    InputInterface<bool> is_arm_enable;
    bool pid_enabled_{false};
    OutputInterface<bool> pid_enabled_output_;
    bool last_arm_enable_ = false;

    InputInterface<bool> is_loaded;
};

} // namespace rmcs_core::controller::arm

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rmcs_core::controller::arm::ArmSolver, rmcs_executor::Component)
