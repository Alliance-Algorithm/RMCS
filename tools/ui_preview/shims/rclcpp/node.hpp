#pragma once

#include <chrono>
#include <string>
#include <unordered_map>

#ifndef RCLCPP_INFO
# define RCLCPP_INFO(...) ((void)0)
#endif
#ifndef RCLCPP_WARN
# define RCLCPP_WARN(...) ((void)0)
#endif
#ifndef RCLCPP_ERROR
# define RCLCPP_ERROR(...) ((void)0)
#endif
#ifndef RCLCPP_DEBUG
# define RCLCPP_DEBUG(...) ((void)0)
#endif

namespace rclcpp {

struct Logger {};

class NodeOptions {
public:
    NodeOptions& automatically_declare_parameters_from_overrides(bool) { return *this; }
};

class Node {
public:
    explicit Node(const std::string& name = "preview_node", const NodeOptions& = {})
        : name_(name) {}
    virtual ~Node() = default;

    Logger get_logger() const { return {}; }
    const std::string& get_name() const { return name_; }

    template <typename T>
    bool get_parameter_or(const std::string&, T& value, const T& alternative) const {
        value = alternative;
        return false;
    }

    template <typename T>
    T get_parameter_or(const std::string&, const T& alternative) const {
        return alternative;
    }

private:
    std::string name_;
};

} // namespace rclcpp
