// SPDX-License-Identifier: GPL-3.0-only
#include <array>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>

#include "dds_isolation.hpp"
#include "executor.hpp"
#include "rmcs_executor/component.hpp"

namespace {

::testing::Environment* const dds_isolation = ::testing::AddGlobalTestEnvironment(new DdsIsolation);

struct ShutdownGuard {
    ~ShutdownGuard() { rclcpp::shutdown(); }
};

using rmcs_executor::Component;
using rmcs_executor::ConfigInterface;
using rmcs_executor::ConfigOptions;
using rmcs_executor::ValidationResult;
using rmcs_executor::detail::ParamValue;
using rmcs_executor::detail::ValueArray;
using rmcs_executor::detail::ValueObject;

struct AxisGains {
    double kp{1.0};
    double ki{2.0};
};

struct Child {
    int id{1};
    double gain{2.5};
};

struct TestConfig {
    double kp{1.0};
    double ki{2.0};
    std::string mode{"normal"};
    std::array<double, 3> bias{0.1, 0.2, 0.3};
    std::vector<Child> children{};
    AxisGains roll{};
};

class ConfigComponent final : public Component {
public:
    ConfigComponent() {
        register_config(
            config_, ConfigOptions<TestConfig>{
                         .validate = [](const TestConfig& config) {
                             if (config.kp < 0.0)
                                 return ValidationResult::failure("kp must be non-negative");
                             return ValidationResult::success();
                         },
                     });
    }

    void update() override { observed = config_.value(); }

    ConfigInterface<TestConfig> config_;
    TestConfig observed{};
};

template <typename T>
std::shared_ptr<T> make_component(const std::string& name) {
    Component::initializing_component_name = name;
    return std::make_shared<T>();
}

struct TempDir {
    TempDir() {
        path = std::filesystem::temp_directory_path()
            / ("rmcs_parameters_hub_test_"
               + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        std::filesystem::create_directories(path);
    }
    ~TempDir() {
        std::error_code error;
        std::filesystem::remove_all(path, error);
    }
    std::filesystem::path path;
};

void wait_for(const std::function<bool()>& predicate) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds{500};
    while (std::chrono::steady_clock::now() < deadline) {
        if (predicate())
            return;
        std::this_thread::sleep_for(std::chrono::milliseconds{1});
    }
    EXPECT_TRUE(predicate());
}

TEST(ParametersHub, executor_reads_yaml_from_launch_parameters) {
    TempDir dir;
    const auto base_path = dir.path / "rover.yaml";
    {
        std::ofstream base(base_path);
        base << "config_test:\n"
                "  ros__parameters:\n"
                "    kp: 2.0\n"
                "    ki: 3.0\n"
                "    roll:\n"
                "      kp: 4.0\n"
                "    children:\n"
                "      - id: 7\n"
                "        gain: 8.5\n";
    }

    auto component = make_component<ConfigComponent>("config_test");
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    options.parameter_overrides({
        rclcpp::Parameter("parameters_hub_config", base_path.string()),
        rclcpp::Parameter("parameters_hub_overlay", (dir.path / "parameters.tuning.yaml").string()),
        rclcpp::Parameter("update_rate", 100.0),
    });

    rclcpp::init(0, nullptr);
    {
        rclcpp::executors::SingleThreadedExecutor rcl_executor;
        rmcs_executor::Executor executor("rmcs_executor_parameters_test", rcl_executor, options);
        ShutdownGuard shutdown_guard;
        executor.add_component(component);
        executor.start();
        wait_for([&] {
            return component->observed.kp == 2.0 && component->observed.roll.kp == 4.0
                && component->observed.children.size() == 1;
        });
    }
    EXPECT_DOUBLE_EQ(component->observed.ki, 3.0);
    EXPECT_EQ(component->observed.children[0].id, 7);
    EXPECT_DOUBLE_EQ(component->observed.children[0].gain, 8.5);
}

TEST(ParametersHub, transaction_save_overlay_and_restart_merge) {
    TempDir dir;
    const auto base_path    = dir.path / "rover.yaml";
    const auto overlay_path = dir.path / "parameters.tuning.yaml";
    {
        std::ofstream base(base_path);
        base << "config_test:\n"
                "  ros__parameters:\n"
                "    kp: 2.0\n"
                "    ki: 3.0\n"
                "    roll:\n"
                "      kp: 4.0\n";
    }

    auto component = make_component<ConfigComponent>("config_test");
    {
        rclcpp::NodeOptions options;
        options.automatically_declare_parameters_from_overrides(true);
        options.parameter_overrides({
            rclcpp::Parameter("parameters_hub_config", base_path.string()),
            rclcpp::Parameter("parameters_hub_overlay", overlay_path.string()),
            rclcpp::Parameter("update_rate", 100.0),
        });
        rclcpp::init(0, nullptr);
        rclcpp::executors::SingleThreadedExecutor rcl_executor;
        rmcs_executor::Executor executor("rmcs_executor_save_test", rcl_executor, options);
        ShutdownGuard shutdown_guard;
        executor.add_component(component);
        executor.start();

        auto& hub = executor.parameters_hub();
        ValueArray children;
        children.push_back(ParamValue{ValueObject{
            {"id", ParamValue{9}}, {"gain", ParamValue{4.25}}}});
        const auto accepted = hub.apply_transaction({
            {"config_test", "kp", ParamValue{5.5}},
            {"config_test", "roll.kp", ParamValue{7.25}},
            {"config_test", "children", ParamValue{std::move(children)}},
        });
        ASSERT_TRUE(accepted.ok) << accepted.error;
        wait_for([&] {
            return component->observed.kp == 5.5 && component->observed.roll.kp == 7.25
                && component->observed.children.size() == 1;
        });

        const auto saved = hub.save();
        ASSERT_TRUE(saved.ok) << saved.error;
        EXPECT_EQ(saved.active_version, 2u);
        EXPECT_EQ(saved.fields, 3u);

        const YAML::Node overlay = YAML::LoadFile(overlay_path.string());
        const YAML::Node parameters = overlay["config_test"]["ros__parameters"];
        EXPECT_DOUBLE_EQ(parameters["kp"].as<double>(), 5.5);
        EXPECT_DOUBLE_EQ(parameters["roll"]["kp"].as<double>(), 7.25);
        ASSERT_TRUE(parameters["children"].IsSequence());
        EXPECT_EQ(parameters["children"][0]["id"].as<int>(), 9);
    }

    auto restarted = make_component<ConfigComponent>("config_test");
    {
        rclcpp::NodeOptions options;
        options.automatically_declare_parameters_from_overrides(true);
        options.parameter_overrides({
            rclcpp::Parameter("parameters_hub_config", base_path.string()),
            rclcpp::Parameter("parameters_hub_overlay", overlay_path.string()),
            rclcpp::Parameter("update_rate", 100.0),
        });
        rclcpp::init(0, nullptr);
        rclcpp::executors::SingleThreadedExecutor rcl_executor;
        rmcs_executor::Executor executor("rmcs_executor_restart_test", rcl_executor, options);
        ShutdownGuard shutdown_guard;
        executor.add_component(restarted);
        executor.start();
        wait_for([&] {
            return restarted->observed.kp == 5.5 && restarted->observed.roll.kp == 7.25
                && restarted->observed.children.size() == 1;
        });
        EXPECT_DOUBLE_EQ(restarted->observed.ki, 3.0);
        EXPECT_EQ(restarted->observed.children[0].id, 9);
        EXPECT_DOUBLE_EQ(restarted->observed.children[0].gain, 4.25);
    }
}

TEST(ParametersHub, invalid_update_is_rejected_without_changing_active_config) {
    TempDir dir;
    const auto base_path = dir.path / "rover.yaml";
    {
        std::ofstream base(base_path);
        base << "config_test:\n"
                "  ros__parameters:\n"
                "    kp: 2.0\n";
    }

    auto component = make_component<ConfigComponent>("config_test");
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    options.parameter_overrides({
        rclcpp::Parameter("parameters_hub_config", base_path.string()),
        rclcpp::Parameter("parameters_hub_overlay", (dir.path / "parameters.tuning.yaml").string()),
        rclcpp::Parameter("update_rate", 100.0),
    });
    rclcpp::init(0, nullptr);
    rclcpp::executors::SingleThreadedExecutor rcl_executor;
    rmcs_executor::Executor executor("rmcs_executor_invalid_test", rcl_executor, options);
    ShutdownGuard shutdown_guard;
    executor.add_component(component);
    executor.start();

    auto& hub = executor.parameters_hub();
    const auto accepted = hub.apply_transaction({
        {"config_test", "kp", ParamValue{3.0}},
    });
    ASSERT_TRUE(accepted.ok) << accepted.error;
    wait_for([&] { return component->observed.kp == 3.0; });

    const auto rejected = hub.apply_transaction({
        {"config_test", "kp", ParamValue{-1.0}},
    });
    EXPECT_FALSE(rejected.ok);
    EXPECT_NE(rejected.error.find("non-negative"), std::string::npos);
    EXPECT_DOUBLE_EQ(component->observed.kp, 3.0);

    const auto saved = hub.save();
    ASSERT_TRUE(saved.ok) << saved.error;
    EXPECT_EQ(saved.active_version, 2u);
}

} // namespace
