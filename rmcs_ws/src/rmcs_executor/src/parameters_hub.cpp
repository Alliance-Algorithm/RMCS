// SPDX-License-Identifier: GPL-3.0-only
#include "rmcs_executor/parameters_hub.hpp"

#include <algorithm>
#include <cerrno>
#include <concepts>
#include <cstring>
#include <filesystem>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <rclcpp/logging.hpp>
#include <yaml-cpp/yaml.h>

namespace rmcs_executor {

namespace {

thread_local bool parameter_sync_in_progress = false;

std::string full_name(const std::string& component, const std::string& field) {
    return component + "." + field;
}

template <typename T>
T scalar_as(const detail::Value& value, const std::string& name) {
    if constexpr (std::same_as<T, bool>) {
        const auto* parsed = std::get_if<bool>(&value.data);
        if (!parsed)
            throw std::runtime_error("Field value does not match declared kind: " + name);
        return *parsed;
    } else if constexpr (std::integral<T>) {
        const auto* parsed = std::get_if<std::int64_t>(&value.data);
        if (!parsed)
            throw std::runtime_error("Field value does not match declared kind: " + name);
        return static_cast<T>(*parsed);
    } else if constexpr (std::floating_point<T>) {
        const auto* parsed = std::get_if<double>(&value.data);
        if (!parsed)
            throw std::runtime_error("Field value does not match declared kind: " + name);
        return static_cast<T>(*parsed);
    } else {
        const auto* parsed = std::get_if<std::string>(&value.data);
        if (!parsed)
            throw std::runtime_error("Field value does not match declared kind: " + name);
        return *parsed;
    }
}

template <typename T>
std::vector<T> array_as(const detail::Value& value, const std::string& name) {
    const auto* items = std::get_if<detail::ValueArray>(&value.data);
    if (!items)
        throw std::runtime_error("Field value is not an array: " + name);
    std::vector<T> result;
    result.reserve(items->size());
    for (const auto& item : *items) {
        if constexpr (std::same_as<T, bool>) {
            const auto* parsed = std::get_if<bool>(&item.data);
            if (!parsed)
                throw std::runtime_error("Array element does not match bool: " + name);
            result.push_back(*parsed);
        } else if constexpr (std::integral<T>) {
            const auto* parsed = std::get_if<std::int64_t>(&item.data);
            if (!parsed)
                throw std::runtime_error("Array element does not match integer: " + name);
            result.push_back(static_cast<T>(*parsed));
        } else if constexpr (std::floating_point<T>) {
            if (const auto* parsed = std::get_if<double>(&item.data))
                result.push_back(static_cast<T>(*parsed));
            else if (const auto* parsed = std::get_if<std::int64_t>(&item.data))
                result.push_back(static_cast<T>(*parsed));
            else
                throw std::runtime_error("Array element does not match number: " + name);
        } else {
            const auto* parsed = std::get_if<std::string>(&item.data);
            if (!parsed)
                throw std::runtime_error("Array element does not match string: " + name);
            result.push_back(*parsed);
        }
    }
    return result;
}

rclcpp::Parameter make_ros_parameter(const std::string& name, detail::FieldKind kind,
                                     const detail::Value& value) {
    switch (kind) {
    case detail::FieldKind::Bool:
        return rclcpp::Parameter{name, scalar_as<bool>(value, name)};
    case detail::FieldKind::Int:
        return rclcpp::Parameter{name, scalar_as<std::int64_t>(value, name)};
    case detail::FieldKind::Double:
        return rclcpp::Parameter{name, scalar_as<double>(value, name)};
    case detail::FieldKind::String:
        return rclcpp::Parameter{name, scalar_as<std::string>(value, name)};
    case detail::FieldKind::BoolArray:
        return rclcpp::Parameter{name, array_as<bool>(value, name)};
    case detail::FieldKind::IntArray:
        return rclcpp::Parameter{name, array_as<std::int64_t>(value, name)};
    case detail::FieldKind::DoubleArray:
        return rclcpp::Parameter{name, array_as<double>(value, name)};
    case detail::FieldKind::StringArray:
        return rclcpp::Parameter{name, array_as<std::string>(value, name)};
    case detail::FieldKind::Object:
    case detail::FieldKind::ObjectArray:
    case detail::FieldKind::Unsupported:
        throw std::runtime_error("Field kind cannot be synchronized as a ROS parameter: " + name);
    }
    throw std::runtime_error("Unsupported field kind: " + name);
}

bool ambiguous_yaml_string(const std::string& text) {
    if (text.empty() || text == "true" || text == "false" || text == "null"
        || text == "Null" || text == "NULL" || text == "~")
        return true;
    try {
        std::size_t consumed = 0;
        (void)std::stoll(text, &consumed);
        if (consumed == text.size())
            return true;
    } catch (const std::exception&) {
    }
    try {
        std::size_t consumed = 0;
        (void)std::stod(text, &consumed);
        if (consumed == text.size())
            return true;
    } catch (const std::exception&) {
    }
    return false;
}

detail::Value yaml_to_value(const YAML::Node& node) {
    if (node.IsScalar()) {
        const std::string text = node.Scalar();
        const std::string tag  = node.Tag();
        if (tag != "!" && tag != "!!str" && tag != "tag:yaml.org,2002:str") {
            if (text == "true")
                return detail::Value{true};
            if (text == "false")
                return detail::Value{false};
            try {
                std::size_t consumed = 0;
                const auto integer = std::stoll(text, &consumed);
                if (consumed == text.size())
                    return detail::Value{static_cast<std::int64_t>(integer)};
            } catch (const std::exception&) {
            }
            try {
                std::size_t consumed = 0;
                const auto number = std::stod(text, &consumed);
                if (consumed == text.size())
                    return detail::Value{number};
            } catch (const std::exception&) {
            }
        }
        return detail::Value{text};
    }
    if (node.IsSequence()) {
        detail::ValueArray values;
        values.reserve(node.size());
        for (const auto& item : node)
            values.push_back(yaml_to_value(item));
        return detail::Value{std::move(values)};
    }
    if (node.IsMap()) {
        detail::ValueObject object;
        object.reserve(node.size());
        for (const auto& entry : node)
            object.emplace_back(entry.first.as<std::string>(), yaml_to_value(entry.second));
        return detail::Value{std::move(object)};
    }
    throw std::runtime_error("Config YAML contains a null or unsupported value");
}

detail::ParamValue yaml_to_param(const YAML::Node& node, detail::FieldKind kind,
                                 const std::string& path) {
    try {
        switch (kind) {
        case detail::FieldKind::Bool:
            if (!node.IsScalar())
                throw std::runtime_error("expected a boolean");
            return detail::Value{node.as<bool>()};
        case detail::FieldKind::Int:
            if (!node.IsScalar())
                throw std::runtime_error("expected an integer");
            return detail::Value{static_cast<std::int64_t>(node.as<std::int64_t>())};
        case detail::FieldKind::Double:
            if (!node.IsScalar())
                throw std::runtime_error("expected a number");
            return detail::Value{node.as<double>()};
        case detail::FieldKind::String:
            if (!node.IsScalar())
                throw std::runtime_error("expected a string");
            return detail::Value{node.as<std::string>()};
        case detail::FieldKind::BoolArray: {
            if (!node.IsSequence())
                throw std::runtime_error("expected a boolean array");
            detail::ValueArray values;
            for (const auto& item : node)
                values.push_back(yaml_to_param(item, detail::FieldKind::Bool, path));
            return detail::Value{std::move(values)};
        }
        case detail::FieldKind::IntArray: {
            if (!node.IsSequence())
                throw std::runtime_error("expected an integer array");
            detail::ValueArray values;
            for (const auto& item : node)
                values.push_back(yaml_to_param(item, detail::FieldKind::Int, path));
            return detail::Value{std::move(values)};
        }
        case detail::FieldKind::DoubleArray: {
            if (!node.IsSequence())
                throw std::runtime_error("expected a numeric array");
            detail::ValueArray values;
            for (const auto& item : node)
                values.push_back(yaml_to_param(item, detail::FieldKind::Double, path));
            return detail::Value{std::move(values)};
        }
        case detail::FieldKind::StringArray: {
            if (!node.IsSequence())
                throw std::runtime_error("expected a string array");
            detail::ValueArray values;
            for (const auto& item : node)
                values.push_back(yaml_to_param(item, detail::FieldKind::String, path));
            return detail::Value{std::move(values)};
        }
        case detail::FieldKind::Object:
            return yaml_to_value(node);
        case detail::FieldKind::ObjectArray:
            if (!node.IsSequence())
                throw std::runtime_error("expected an object array");
            return yaml_to_value(node);
        case detail::FieldKind::Unsupported:
            throw std::runtime_error("unsupported field kind");
        }
    } catch (const YAML::Exception& error) {
        throw std::runtime_error("Invalid YAML value for " + path + ": " + error.what());
    } catch (const std::exception& error) {
        throw std::runtime_error("Invalid YAML value for " + path + ": " + error.what());
    }
    throw std::runtime_error("Unsupported YAML field " + path);
}

void apply_yaml_node(const YAML::Node& node, const std::string& path,
                     const std::map<std::string, detail::FieldKind>& kinds,
                     const ConfigDeclaration& declaration, std::any& candidate, bool& changed) {
    const auto known = kinds.find(path);
    if (known != kinds.end()) {
        const auto value = yaml_to_param(node, known->second, path);
        if (!declaration.set_field(candidate, path, value))
            throw std::runtime_error("YAML value does not match config field: " + path);
        changed = true;
        return;
    }
    if (!node.IsMap())
        return;
    for (const auto& entry : node) {
        const auto key        = entry.first.as<std::string>();
        const auto child_path = path.empty() ? key : path + "." + key;
        apply_yaml_node(entry.second, child_path, kinds, declaration, candidate, changed);
    }
}

YAML::Node value_to_yaml(const detail::Value& value) {
    if (const auto* scalar = std::get_if<bool>(&value.data))
        return YAML::Node(*scalar);
    if (const auto* scalar = std::get_if<std::int64_t>(&value.data))
        return YAML::Node(*scalar);
    if (const auto* scalar = std::get_if<double>(&value.data))
        return YAML::Node(*scalar);
    if (const auto* scalar = std::get_if<std::string>(&value.data)) {
        YAML::Node node(YAML::NodeType::Scalar);
        node = *scalar;
        if (ambiguous_yaml_string(*scalar))
            node.SetTag("tag:yaml.org,2002:str");
        return node;
    }
    if (const auto* items = std::get_if<detail::ValueArray>(&value.data)) {
        YAML::Node sequence(YAML::NodeType::Sequence);
        for (const auto& item : *items)
            sequence.push_back(value_to_yaml(item));
        return sequence;
    }
    if (const auto* object = std::get_if<detail::ValueObject>(&value.data)) {
        YAML::Node mapping(YAML::NodeType::Map);
        for (const auto& [key, item] : *object)
            mapping[key] = value_to_yaml(item);
        return mapping;
    }
    return YAML::Node{};
}

bool declaration_fields_equal(
    ConfigDeclaration* declaration, const std::any& lhs, const std::any& rhs) {
    for (const auto& field : declaration->fields) {
        const auto left  = declaration->get_field(lhs, field.name);
        const auto right = declaration->get_field(rhs, field.name);
        if (!left || !right || !(*left == *right))
            return false;
    }
    return true;
}

void set_yaml_path(YAML::Node root, std::string_view path, const YAML::Node& value) {
    const auto dot = path.find('.');
    if (dot == std::string_view::npos) {
        root[std::string{path}] = value;
        return;
    }
    const std::string key{path.substr(0, dot)};
    YAML::Node child = root[key];
    if (!child || !child.IsMap()) {
        root[key] = YAML::Node(YAML::NodeType::Map);
        child     = root[key];
    }
    set_yaml_path(child, path.substr(dot + 1), value);
}

bool write_file_atomic(const std::string& target_path, const std::string& content,
                       std::string& error) {
    const std::filesystem::path target{target_path};
    if (target_path.empty() || target.filename().empty()) {
        error = "overlay file path is empty";
        return false;
    }
    const std::filesystem::path directory =
        target.has_parent_path() ? target.parent_path() : std::filesystem::current_path();
    std::error_code ec;
    if (!std::filesystem::is_directory(directory, ec)) {
        error = "overlay directory does not exist: " + directory.string();
        return false;
    }

    std::string temp_template = (directory / ".rmcs_tuning_tmp_XXXXXX").string();
    std::vector<char> temp_buffer(temp_template.begin(), temp_template.end());
    temp_buffer.push_back('\0');
    const int fd = ::mkstemp(temp_buffer.data());
    if (fd < 0) {
        error = "failed to create temporary overlay: " + std::string{std::strerror(errno)};
        return false;
    }
    const std::string temp_path{temp_buffer.data()};
    auto remove_temp = [&]() { ::unlink(temp_path.c_str()); };
    auto fail = [&](const std::string& prefix) {
        error = prefix + ": " + std::string{std::strerror(errno)};
        ::close(fd);
        remove_temp();
        return false;
    };
    if (::fchmod(fd, 0644) != 0)
        return fail("failed to set overlay permissions");

    std::size_t offset = 0;
    while (offset < content.size()) {
        const ssize_t written = ::write(fd, content.data() + offset, content.size() - offset);
        if (written < 0) {
            if (errno == EINTR)
                continue;
            return fail("failed to write overlay");
        }
        offset += static_cast<std::size_t>(written);
    }
    if (::fsync(fd) != 0)
        return fail("failed to fsync overlay");
    if (::close(fd) != 0) {
        error = "failed to close overlay: " + std::string{std::strerror(errno)};
        remove_temp();
        return false;
    }
    if (::rename(temp_path.c_str(), target.c_str()) != 0) {
        error = "failed to replace overlay: " + std::string{std::strerror(errno)};
        remove_temp();
        return false;
    }
    const int dir_fd = ::open(directory.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (dir_fd >= 0) {
        (void)::fsync(dir_fd);
        (void)::close(dir_fd);
    }
    return true;
}

} // namespace

ParametersHub::ParametersHub(const std::string& node_name, const rclcpp::NodeOptions& options)
    : rclcpp::Node(node_name, options) {
    callback_handle_ = add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& parameters) {
            return on_set_parameters(parameters);
        });
    save_service_ = create_service<std_srvs::srv::Trigger>(
        "~/save",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr request,
               std_srvs::srv::Trigger::Response::SharedPtr response) {
            (void)request;
            const SaveResult result = save();
            response->success = result.ok;
            if (result.ok) {
                response->message = "saved " + std::to_string(result.fields)
                                  + (result.fields == 1 ? " field" : " fields") + " to "
                                  + result.path + " (version "
                                  + std::to_string(result.active_version) + ")";
            } else {
                response->message = result.error;
            }
        });
}

void ParametersHub::set_config_file(std::string path) {
    config_file_ = std::move(path);
}

void ParametersHub::set_overlay_file(std::string path) {
    std::lock_guard<std::mutex> lock{mutex_};
    overlay_file_ = std::move(path);
}

void ParametersHub::apply_yaml_file(const std::string& path, bool required,
                                    const std::vector<ConfigDeclaration*>& declarations,
                                    std::map<ConfigDeclaration*, std::any>& candidates,
                                    std::map<ConfigDeclaration*, bool>& changed) {
    if (path.empty())
        return;
    std::error_code ec;
    if (!required && !std::filesystem::exists(path, ec))
        return;
    YAML::Node root;
    try {
        root = YAML::LoadFile(path);
    } catch (const YAML::Exception& error) {
        throw std::runtime_error("Failed to read config YAML " + path + ": " + error.what());
    }
    if (!root || !root.IsMap())
        throw std::runtime_error("Config YAML root must be a mapping: " + path);

    for (auto* declaration : declarations) {
        const YAML::Node component = root[declaration->component];
        if (!component || !component.IsMap())
            continue;
        const YAML::Node parameters = component["ros__parameters"];
        if (!parameters || !parameters.IsMap())
            continue;

        std::map<std::string, detail::FieldKind> kinds;
        for (const auto& field : declaration->fields)
            kinds.emplace(field.name, field.kind);

        bool section_changed = false;
        apply_yaml_node(parameters, "", kinds, *declaration, candidates.at(declaration),
                        section_changed);
        if (section_changed)
            changed[declaration] = true;
    }
}

void ParametersHub::bind(std::vector<ConfigDeclaration*> declarations) {
    struct FlagGuard {
        std::atomic<bool>& flag;
        ~FlagGuard() { flag.store(false); }
    };
    binding_.store(true);
    FlagGuard guard{binding_};

    std::vector<ConfigDeclaration*> decls;
    std::map<ConfigDeclaration*, std::any> candidates;
    {
        std::lock_guard<std::mutex> lock{mutex_};
        if (bound_)
            throw std::runtime_error("ParametersHub is already bound");
        bound_ = true;
        declarations_ = std::move(declarations);
        decls = declarations_;
        targets_.clear();
        active_.clear();
        staged_.reset();
        committing_version_.reset();
        base_snapshots_.clear();
        fatal_ = false;
        pending_.store(false, std::memory_order_release);

        for (auto* declaration : decls) {
            for (const auto& field : declaration->fields) {
                const std::string name = full_name(declaration->component, field.name);
                if (!targets_.emplace(name, Target{declaration, field.name, field.kind}).second)
                    throw std::runtime_error("Duplicate config parameter: " + name);
            }
            auto snapshot = declaration->snapshot();
            active_[declaration] = snapshot;
            candidates.emplace(declaration, std::move(snapshot));
        }
    }

    std::map<ConfigDeclaration*, bool> changed;
    apply_yaml_file(config_file_, true, decls, candidates, changed);
    {
        std::lock_guard<std::mutex> lock{mutex_};
        base_snapshots_ = candidates;
    }
    std::string overlay_path;
    {
        std::lock_guard<std::mutex> lock{mutex_};
        overlay_path = overlay_file_;
    }
    apply_yaml_file(overlay_path, false, decls, candidates, changed);

    std::map<ConfigDeclaration*, std::any> applied_configs;
    for (auto* declaration : decls) {
        auto& candidate = candidates.at(declaration);
        for (const auto& field : declaration->fields) {
            if (field.kind == detail::FieldKind::ObjectArray
                || field.kind == detail::FieldKind::Object)
                continue;
            const std::string name = full_name(declaration->component, field.name);
            Target target{declaration, field.name, field.kind};
            const auto default_value = declaration->get_field(candidate, field.name);
            if (!default_value)
                throw std::runtime_error("Missing config field: " + name);
            declare_field_parameter(name, target, *default_value);
            const auto value = parameter_value(target, get_parameter(name));
            if (!declaration->set_field(candidate, field.name, value))
                throw std::runtime_error("Failed to apply config field: " + name);
            if (!(value == *default_value))
                changed[declaration] = true;
        }
        const auto result = declaration->validate(candidate);
        if (!result.ok)
            throw std::runtime_error("Invalid config for " + declaration->component
                                     + (config_file_.empty() ? "" : " in " + config_file_)
                                     + ": " + result.error);
        if (!changed[declaration])
            continue;
        std::any old_config;
        {
            std::lock_guard<std::mutex> lock{mutex_};
            old_config = active_.at(declaration);
        }
        const auto applied = declaration->apply(old_config, candidate);
        if (!applied.ok)
            throw std::runtime_error("Failed to apply startup config for "
                                     + declaration->component + ": " + applied.error);
        auto snapshot = declaration->snapshot();
        {
            std::lock_guard<std::mutex> lock{mutex_};
            active_[declaration] = snapshot;
        }
        applied_configs.emplace(declaration, std::move(snapshot));
    }
    sync_ros_parameters(applied_configs);
}

void ParametersHub::declare_field_parameter(const std::string& name, const Target& target,
                                            const detail::ParamValue& value) {
    if (has_parameter(name))
        return;
    switch (target.kind) {
    case detail::FieldKind::Bool:
        rclcpp::Node::declare_parameter<bool>(name, scalar_as<bool>(value, name));
        break;
    case detail::FieldKind::Int:
        rclcpp::Node::declare_parameter<std::int64_t>(
            name, scalar_as<std::int64_t>(value, name));
        break;
    case detail::FieldKind::Double:
        rclcpp::Node::declare_parameter<double>(name, scalar_as<double>(value, name));
        break;
    case detail::FieldKind::String:
        rclcpp::Node::declare_parameter<std::string>(
            name, scalar_as<std::string>(value, name));
        break;
    case detail::FieldKind::BoolArray:
        rclcpp::Node::declare_parameter<std::vector<bool>>(
            name, array_as<bool>(value, name));
        break;
    case detail::FieldKind::IntArray:
        rclcpp::Node::declare_parameter<std::vector<std::int64_t>>(
            name, array_as<std::int64_t>(value, name));
        break;
    case detail::FieldKind::DoubleArray:
        rclcpp::Node::declare_parameter<std::vector<double>>(
            name, array_as<double>(value, name));
        break;
    case detail::FieldKind::StringArray:
        rclcpp::Node::declare_parameter<std::vector<std::string>>(
            name, array_as<std::string>(value, name));
        break;
    case detail::FieldKind::Object:
    case detail::FieldKind::ObjectArray:
    case detail::FieldKind::Unsupported:
        throw std::runtime_error("Field kind cannot be declared as a ROS parameter: " + name);
    }
}

detail::ParamValue ParametersHub::parameter_value(const Target& target,
                                                  const rclcpp::Parameter& parameter) const {
    switch (target.kind) {
    case detail::FieldKind::Bool:
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_BOOL)
            throw std::runtime_error("Expected bool parameter: " + parameter.get_name());
        return detail::Value{parameter.as_bool()};
    case detail::FieldKind::Int:
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER)
            throw std::runtime_error("Expected integer parameter: " + parameter.get_name());
        return detail::Value{parameter.as_int()};
    case detail::FieldKind::Double:
        if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
            return detail::Value{parameter.as_double()};
        if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
            return detail::Value{static_cast<double>(parameter.as_int())};
        throw std::runtime_error("Expected numeric parameter: " + parameter.get_name());
    case detail::FieldKind::String:
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_STRING)
            throw std::runtime_error("Expected string parameter: " + parameter.get_name());
        return detail::Value{parameter.as_string()};
    case detail::FieldKind::BoolArray: {
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_BOOL_ARRAY)
            throw std::runtime_error("Expected bool array parameter: " + parameter.get_name());
        detail::ValueArray values;
        for (const bool item : parameter.as_bool_array())
            values.push_back(detail::Value{item});
        return detail::Value{std::move(values)};
    }
    case detail::FieldKind::IntArray: {
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY)
            throw std::runtime_error("Expected integer array parameter: " + parameter.get_name());
        detail::ValueArray values;
        for (const auto item : parameter.as_integer_array())
            values.push_back(detail::Value{item});
        return detail::Value{std::move(values)};
    }
    case detail::FieldKind::DoubleArray: {
        detail::ValueArray values;
        if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
            for (const double item : parameter.as_double_array())
                values.push_back(detail::Value{item});
            return detail::Value{std::move(values)};
        }
        if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
            for (const auto item : parameter.as_integer_array())
                values.push_back(detail::Value{static_cast<double>(item)});
            return detail::Value{std::move(values)};
        }
        throw std::runtime_error("Expected numeric array parameter: " + parameter.get_name());
    }
    case detail::FieldKind::StringArray: {
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_STRING_ARRAY)
            throw std::runtime_error("Expected string array parameter: " + parameter.get_name());
        detail::ValueArray values;
        for (const auto& item : parameter.as_string_array())
            values.push_back(detail::Value{item});
        return detail::Value{std::move(values)};
    }
    case detail::FieldKind::Object:
    case detail::FieldKind::ObjectArray:
    case detail::FieldKind::Unsupported:
        throw std::runtime_error("Unsupported parameter kind: " + parameter.get_name());
    }
    throw std::runtime_error("Unsupported parameter kind");
}

void ParametersHub::sync_ros_parameters(const std::map<ConfigDeclaration*, std::any>& configs) {
    std::vector<rclcpp::Parameter> parameters;
    try {
        for (const auto& [declaration, snapshot] : configs) {
            for (const auto& field : declaration->fields) {
                if (field.kind == detail::FieldKind::Object
                    || field.kind == detail::FieldKind::ObjectArray
                    || field.kind == detail::FieldKind::Unsupported) {
                    continue;
                }
                const std::string name = full_name(declaration->component, field.name);
                if (!has_parameter(name))
                    continue;
                const auto value = declaration->get_field(snapshot, field.name);
                if (!value) {
                    RCLCPP_ERROR(
                        get_logger(), "Missing config field while syncing ROS parameter %s",
                        name.c_str());
                    continue;
                }
                parameters.push_back(make_ros_parameter(name, field.kind, *value));
            }
        }
    } catch (const std::exception& error) {
        RCLCPP_ERROR(
            get_logger(), "Failed to build ROS parameter sync values: %s", error.what());
        return;
    } catch (...) {
        RCLCPP_ERROR(get_logger(), "Failed to build ROS parameter sync values");
        return;
    }
    if (parameters.empty())
        return;
    struct SyncGuard {
        bool previous;
        SyncGuard()
            : previous(parameter_sync_in_progress) {
            parameter_sync_in_progress = true;
        }
        ~SyncGuard() { parameter_sync_in_progress = previous; }
    } guard;
    try {
        const auto results = set_parameters(parameters);
        for (std::size_t index = 0; index < results.size() && index < parameters.size();
             ++index) {
            if (!results[index].successful) {
                RCLCPP_ERROR(
                    get_logger(), "Failed to synchronize ROS parameter %s: %s",
                    parameters[index].get_name().c_str(), results[index].reason.c_str());
            }
        }
    } catch (const std::exception& error) {
        RCLCPP_ERROR(get_logger(), "Failed to synchronize ROS parameters: %s", error.what());
    } catch (...) {
        RCLCPP_ERROR(get_logger(), "Failed to synchronize ROS parameters");
    }
}

ValidationResult ParametersHub::apply_transaction(std::vector<Change> changes) {
    std::lock_guard<std::mutex> lock{mutex_};
    ++last_request_;
    if (binding_.load(std::memory_order_acquire)) {
        last_accepted_ = false;
        last_error_    = "ParametersHub is binding";
        return ValidationResult::failure(last_error_);
    }
    if (fatal_) {
        last_accepted_ = false;
        return ValidationResult::failure("ParameterHub is in fatal state: " + last_error_);
    }
    if (committing_version_) {
        last_accepted_ = false;
        last_error_    = "a transaction is being committed";
        return ValidationResult::failure(last_error_);
    }
    if (staged_) {
        last_accepted_ = false;
        last_error_    = "a staged transaction is pending";
        return ValidationResult::failure(last_error_);
    }

    std::map<ConfigDeclaration*, std::any> candidates;
    for (const auto& change : changes) {
        const std::string name = full_name(change.component, change.field);
        const auto target = targets_.find(name);
        if (target == targets_.end()) {
            last_accepted_ = false;
            last_error_    = "Unknown parameter: " + name;
            return ValidationResult::failure(last_error_);
        }
        auto* declaration = target->second.declaration;
        auto it = candidates.find(declaration);
        if (it == candidates.end())
            it = candidates.emplace(declaration, active_.at(declaration)).first;
        if (!declaration->set_field(it->second, change.field, change.value)) {
            last_accepted_ = false;
            last_error_    = "Type or field mismatch for: " + name;
            return ValidationResult::failure(last_error_);
        }
    }

    for (const auto& [declaration, candidate] : candidates) {
        const auto result = declaration->validate(candidate);
        if (!result.ok) {
            last_accepted_ = false;
            last_error_    = result.error;
            return result;
        }
    }

    staged_        = Staged{active_version_ + 1, last_request_, std::move(candidates)};
    pending_.store(true, std::memory_order_release);
    last_accepted_ = true;
    last_error_.clear();
    return ValidationResult::success();
}

void ParametersHub::commit_pending() {
    if (!pending_.load(std::memory_order_acquire))
        return;

    std::optional<Staged> staged;
    std::map<ConfigDeclaration*, std::any> old_configs;
    {
        std::lock_guard<std::mutex> lock{mutex_};
        if (!staged_ || fatal_) {
            pending_.store(false, std::memory_order_release);
            return;
        }
        for (const auto& [declaration, unused] : staged_->configs) {
            (void)unused;
            old_configs.emplace(declaration, active_.at(declaration));
        }
        staged = std::move(*staged_);
        staged_.reset();
        pending_.store(false, std::memory_order_release);
        committing_version_ = staged->version;
    }

    std::vector<ConfigDeclaration*> applied;
    applied.reserve(staged->configs.size());
    std::map<ConfigDeclaration*, std::any> committed_configs;
    bool apply_failed               = false;
    std::string apply_error;
    ConfigDeclaration* failed_declaration = nullptr;
    for (auto& [declaration, next] : staged->configs) {
        auto result = ValidationResult::failure("apply did not return a result");
        try {
            result = declaration->apply(old_configs.at(declaration), next);
        } catch (const std::exception& error) {
            apply_failed       = true;
            apply_error        = error.what();
            failed_declaration = declaration;
            break;
        } catch (...) {
            apply_failed       = true;
            apply_error        = "unknown exception";
            failed_declaration = declaration;
            break;
        }
        if (!result.ok) {
            apply_failed       = true;
            apply_error        = result.error;
            failed_declaration = declaration;
            break;
        }
        try {
            committed_configs.emplace(declaration, declaration->snapshot());
        } catch (const std::exception& error) {
            apply_failed       = true;
            apply_error        = "snapshot failed: " + std::string{error.what()};
            failed_declaration = declaration;
            break;
        } catch (...) {
            apply_failed       = true;
            apply_error        = "snapshot failed";
            failed_declaration = declaration;
            break;
        }
        applied.push_back(declaration);
    }

    if (apply_failed) {
        bool rollback_failed = false;
        std::map<ConfigDeclaration*, std::any> rollback_sync = old_configs;
        auto rollback = [&](ConfigDeclaration* declaration, const std::any& current_snapshot) {
            auto result = ValidationResult::failure("rollback did not return a result");
            try {
                result = declaration->apply(current_snapshot, old_configs.at(declaration));
            } catch (const std::exception& error) {
                result = ValidationResult::failure(error.what());
            } catch (...) {
                result = ValidationResult::failure("unknown exception");
            }
            if (!result.ok) {
                rollback_failed = true;
                RCLCPP_FATAL(get_logger(), "Rollback apply failed for %s: %s",
                             declaration->component.c_str(), result.error.c_str());
                try {
                    rollback_sync[declaration] = declaration->snapshot();
                } catch (const std::exception&) {
                } catch (...) {
                }
                return;
            }
            try {
                const auto restored = declaration->snapshot();
                if (!declaration_fields_equal(declaration, restored, old_configs.at(declaration))) {
                    rollback_failed = true;
                    rollback_sync[declaration] = restored;
                    RCLCPP_FATAL(
                        get_logger(),
                        "Rollback verification failed for %s: component config does not match "
                        "the previous config",
                        declaration->component.c_str());
                }
            } catch (const std::exception& error) {
                rollback_failed = true;
                RCLCPP_FATAL(
                    get_logger(), "Rollback snapshot failed for %s: %s",
                    declaration->component.c_str(), error.what());
            } catch (...) {
                rollback_failed = true;
                RCLCPP_FATAL(
                    get_logger(), "Rollback snapshot failed for %s",
                    declaration->component.c_str());
            }
        };
        if (failed_declaration) {
            try {
                const auto failed_snapshot = failed_declaration->snapshot();
                rollback(failed_declaration, failed_snapshot);
            } catch (const std::exception& error) {
                rollback_failed = true;
                RCLCPP_FATAL(
                    get_logger(), "Failed declaration snapshot failed for %s: %s",
                    failed_declaration->component.c_str(), error.what());
            } catch (...) {
                rollback_failed = true;
                RCLCPP_FATAL(
                    get_logger(), "Failed declaration snapshot failed for %s",
                    failed_declaration->component.c_str());
            }
        }
        for (auto it = applied.rbegin(); it != applied.rend(); ++it) {
            auto* declaration = *it;
            const auto snapshot_it = committed_configs.find(declaration);
            if (snapshot_it == committed_configs.end()) {
                rollback_failed = true;
                RCLCPP_FATAL(
                    get_logger(), "Rollback snapshot missing for %s",
                    declaration->component.c_str());
                continue;
            }
            rollback(declaration, snapshot_it->second);
        }
        sync_ros_parameters(rollback_sync);
        {
            std::lock_guard<std::mutex> lock{mutex_};
            committing_version_.reset();
            if (rollback_failed) {
                fatal_         = true;
                last_accepted_ = false;
                last_error_    = "Config apply failed: " + apply_error + "; rollback failed";
            } else if (last_request_ == staged->request_id) {
                last_accepted_ = false;
                last_error_    = "Config apply failed: " + apply_error;
            }
        }
        return;
    }

    {
        std::lock_guard<std::mutex> lock{mutex_};
        for (const auto& [declaration, snapshot] : committed_configs)
            active_[declaration] = snapshot;
        active_version_ = staged->version;
    }
    sync_ros_parameters(committed_configs);
    {
        std::lock_guard<std::mutex> lock{mutex_};
        committing_version_.reset();
        if (last_request_ == staged->request_id) {
            last_accepted_ = true;
            last_error_.clear();
        }
    }
}

ParametersHub::Status ParametersHub::status() const {
    std::lock_guard<std::mutex> lock{mutex_};
    return Status{active_version_,
                  staged_ ? std::optional<std::uint64_t>{staged_->version} : std::nullopt,
                  committing_version_, fatal_, last_accepted_, last_error_, last_request_};
}

ParametersHub::SaveResult ParametersHub::save() {
    SaveResult result;
    std::unique_lock<std::mutex> save_lock{save_mutex_, std::try_to_lock};
    if (!save_lock.owns_lock()) {
        result.error = "a save is already in progress";
        return result;
    }

    std::map<ConfigDeclaration*, std::any> active_snapshot;
    std::map<ConfigDeclaration*, std::any> base_snapshot;
    std::vector<ConfigDeclaration*> declarations;
    std::string path;
    std::uint64_t version = 0;
    {
        std::lock_guard<std::mutex> lock{mutex_};
        if (binding_.load(std::memory_order_acquire)) {
            result.error = "ParametersHub is binding";
            return result;
        }
        if (!bound_) {
            result.error = "ParametersHub is not bound";
            return result;
        }
        if (fatal_) {
            result.error = "ParametersHub is in fatal state: " + last_error_;
            return result;
        }
        if (staged_) {
            result.error = "a staged transaction is pending";
            return result;
        }
        if (committing_version_) {
            result.error = "a transaction is being committed";
            return result;
        }
        if (overlay_file_.empty()) {
            result.error = "overlay file is not configured";
            return result;
        }
        active_snapshot = active_;
        base_snapshot   = base_snapshots_;
        declarations    = declarations_;
        path            = overlay_file_;
        version         = active_version_;
    }
    result.path           = path;
    result.active_version = version;

    try {
        YAML::Node root(YAML::NodeType::Map);
        std::size_t field_count = 0;
        for (auto* declaration : declarations) {
            const auto active_it = active_snapshot.find(declaration);
            const auto base_it   = base_snapshot.find(declaration);
            if (active_it == active_snapshot.end() || base_it == base_snapshot.end())
                continue;

            YAML::Node component;
            YAML::Node parameters;
            std::size_t component_fields = 0;
            for (const auto& field : declaration->fields) {
                const auto current = declaration->get_field(active_it->second, field.name);
                if (!current)
                    continue;
                const auto baseline = declaration->get_field(base_it->second, field.name);
                if (baseline && *baseline == *current)
                    continue;
                if (!component.IsMap()) {
                    YAML::Node existing_component = root[declaration->component];
                    if (existing_component.IsMap()) {
                        component = existing_component;
                    } else {
                        component = YAML::Node(YAML::NodeType::Map);
                        root[declaration->component] = component;
                    }
                    YAML::Node existing_parameters = component["ros__parameters"];
                    if (existing_parameters.IsMap()) {
                        parameters = existing_parameters;
                    } else {
                        parameters = YAML::Node(YAML::NodeType::Map);
                        component["ros__parameters"] = parameters;
                    }
                }
                set_yaml_path(parameters, field.name, value_to_yaml(*current));
                ++component_fields;
            }
            if (component_fields == 0)
                continue;
            field_count += component_fields;
        }

        std::string content = YAML::Dump(root);
        if (content.empty() || content.back() != '\n')
            content.push_back('\n');
        result.fields = field_count;
        if (!write_file_atomic(path, content, result.error)) {
            result.ok = false;
            return result;
        }
        result.ok = true;
        return result;
    } catch (const std::exception& error) {
        result.ok = false;
        result.error = "failed to serialize overlay: " + std::string{error.what()};
        return result;
    }
}

rcl_interfaces::msg::SetParametersResult ParametersHub::on_set_parameters(
    const std::vector<rclcpp::Parameter>& parameters) {
    rcl_interfaces::msg::SetParametersResult result;
    if (binding_.load() || parameter_sync_in_progress) {
        result.successful = true;
        return result;
    }
    std::vector<Target> targets;
    targets.reserve(parameters.size());
    {
        std::lock_guard<std::mutex> lock{mutex_};
        if (fatal_) {
            ++last_request_;
            last_accepted_   = false;
            result.successful = false;
            result.reason     = "ParameterHub is in fatal state: " + last_error_;
            return result;
        }
        if (binding_.load(std::memory_order_acquire)) {
            result.successful = true;
            return result;
        }
        if (committing_version_ || staged_) {
            ++last_request_;
            last_accepted_ = false;
            last_error_    = committing_version_ ? "a transaction is being committed"
                                                 : "a staged transaction is pending";
            result.successful = false;
            result.reason     = last_error_;
            return result;
        }
        for (const auto& parameter : parameters) {
            const auto target = targets_.find(parameter.get_name());
            if (target == targets_.end()) {
                ++last_request_;
                last_accepted_    = false;
                last_error_       = "Unknown parameter: " + parameter.get_name();
                result.successful = false;
                result.reason     = last_error_;
                return result;
            }
            targets.push_back(target->second);
        }
    }

    std::vector<Change> changes;
    changes.reserve(parameters.size());
    try {
        for (std::size_t index = 0; index < parameters.size(); ++index) {
            const auto& target = targets[index];
            changes.push_back(Change{target.declaration->component, target.field,
                                     parameter_value(target, parameters[index])});
        }
    } catch (const std::exception& error) {
        std::lock_guard<std::mutex> lock{mutex_};
        ++last_request_;
        last_accepted_    = false;
        last_error_       = error.what();
        result.successful = false;
        result.reason     = last_error_;
        return result;
    } catch (...) {
        std::lock_guard<std::mutex> lock{mutex_};
        ++last_request_;
        last_accepted_    = false;
        last_error_       = "unknown parameter conversion error";
        result.successful = false;
        result.reason     = last_error_;
        return result;
    }

    const auto outcome = apply_transaction(std::move(changes));
    result.successful  = outcome.ok;
    result.reason      = outcome.ok ? "" : outcome.error;
    return result;
}

} // namespace rmcs_executor
