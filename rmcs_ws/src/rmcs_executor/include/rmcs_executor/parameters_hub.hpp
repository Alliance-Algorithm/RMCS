// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <any>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/node.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "rmcs_executor/config.hpp"

namespace rmcs_executor {

class ParametersHub final : public rclcpp::Node {
public:
    struct Change {
        std::string component;
        std::string field;
        detail::ParamValue value;
    };

    struct Status {
        std::uint64_t active_version{0};
        std::optional<std::uint64_t> staged_version;
        std::optional<std::uint64_t> committing_version;
        bool fatal{false};
        bool last_accepted{true};
        std::string last_error;
        std::uint64_t last_request{0};
    };

    struct SaveResult {
        bool ok{false};
        std::uint64_t active_version{0};
        std::size_t fields{0};
        std::string path;
        std::string error;
    };

    explicit ParametersHub(
        const std::string& node_name = "parameters_hub",
        const rclcpp::NodeOptions& options =
            rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

    void set_config_file(std::string path);
    void set_overlay_file(std::string path);

    void bind(std::vector<ConfigDeclaration*> declarations);

    SaveResult save();

    ValidationResult apply_transaction(std::vector<Change> changes);

    void commit_pending();

    Status status() const;

private:
    struct Target {
        ConfigDeclaration* declaration;
        std::string field;
        detail::FieldKind kind;
    };

    struct Staged {
        std::uint64_t version{0};
        std::uint64_t request_id{0};
        std::map<ConfigDeclaration*, std::any> configs;
    };

    rcl_interfaces::msg::SetParametersResult on_set_parameters(
        const std::vector<rclcpp::Parameter>& parameters);

    detail::ParamValue parameter_value(const Target& target,
                                       const rclcpp::Parameter& parameter) const;
    void declare_field_parameter(const std::string& name, const Target& target,
                                 const detail::ParamValue& value);
    void sync_ros_parameters(const std::map<ConfigDeclaration*, std::any>& configs);

    void apply_yaml_file(const std::string& path, bool required,
                         const std::vector<ConfigDeclaration*>& declarations,
                         std::map<ConfigDeclaration*, std::any>& candidates,
                         std::map<ConfigDeclaration*, bool>& changed);

    mutable std::mutex mutex_;
    std::mutex save_mutex_;
    std::string config_file_;
    std::string overlay_file_;
    std::vector<ConfigDeclaration*> declarations_;
    std::map<std::string, Target> targets_;
    std::map<ConfigDeclaration*, std::any> active_;
    std::map<ConfigDeclaration*, std::any> base_snapshots_;
    std::optional<Staged> staged_;
    std::optional<std::uint64_t> committing_version_;
    std::uint64_t active_version_{1};
    std::uint64_t last_request_{0};
    bool last_accepted_{true};
    bool fatal_{false};
    bool bound_{false};
    std::string last_error_;
    std::atomic<bool> binding_{false};
    std::atomic<bool> pending_{false};
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr callback_handle_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_service_;
};

} // namespace rmcs_executor
