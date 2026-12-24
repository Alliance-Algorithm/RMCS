// SPDX-License-Identifier: GPL-3.0-only
#include <array>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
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

struct EmptyConfig {};
static_assert(rmcs_executor::field_count<EmptyConfig>() == 0);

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

    void update() override {
        const auto value = config_.value();
        std::lock_guard<std::mutex> lock{observed_mutex_};
        observed = value;
    }

    TestConfig snapshot() const {
        std::lock_guard<std::mutex> lock{observed_mutex_};
        return observed;
    }

    ConfigInterface<TestConfig> config_;
    TestConfig observed{};

private:
    mutable std::mutex observed_mutex_;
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
            return component->snapshot().kp == 2.0 && component->snapshot().roll.kp == 4.0
                && component->snapshot().children.size() == 1;
        });
    }
    EXPECT_DOUBLE_EQ(component->snapshot().ki, 3.0);
    EXPECT_EQ(component->snapshot().children[0].id, 7);
    EXPECT_DOUBLE_EQ(component->snapshot().children[0].gain, 8.5);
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
            return component->snapshot().kp == 5.5 && component->snapshot().roll.kp == 7.25
                && component->snapshot().children.size() == 1;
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
            return restarted->snapshot().kp == 5.5 && restarted->snapshot().roll.kp == 7.25
                && restarted->snapshot().children.size() == 1;
        });
        EXPECT_DOUBLE_EQ(restarted->snapshot().ki, 3.0);
        EXPECT_EQ(restarted->snapshot().children[0].id, 9);
        EXPECT_DOUBLE_EQ(restarted->snapshot().children[0].gain, 4.25);
    }
}

struct DirectConfig {
    double kp{1.0};
    double ki{2.0};
};

rmcs_executor::ConfigDeclaration make_direct_declaration(
    const std::string& component, ConfigInterface<DirectConfig>& interface) {
    using rmcs_executor::ConfigDeclaration;
    using rmcs_executor::FieldMeta;
    ConfigDeclaration declaration;
    declaration.component = component;
    declaration.type      = &typeid(DirectConfig);
    declaration.fields    = {
        FieldMeta{"kp", rmcs_executor::detail::FieldKind::Double},
        FieldMeta{"ki", rmcs_executor::detail::FieldKind::Double},
    };
    declaration.snapshot = [&interface] { return std::any(interface.value()); };
    declaration.validate = [](const std::any&) { return ValidationResult::success(); };
    declaration.apply    = [&interface](const std::any&, const std::any& next_config) {
        interface.set(std::any_cast<const DirectConfig&>(next_config));
        return ValidationResult::success();
    };
    declaration.set_field = [](std::any& candidate, std::string_view path,
                               const ParamValue& value) {
        auto* config = std::any_cast<DirectConfig>(&candidate);
        return config != nullptr
            && rmcs_executor::detail::set_field_value(*config, path, value);
    };
    declaration.get_field = [](const std::any& candidate, std::string_view path) {
        return rmcs_executor::detail::get_field_value(
            std::any_cast<const DirectConfig&>(candidate), path);
    };
    return declaration;
}

struct FailingApplyConfig {
    double kp{1.0};
};

class FailingApplyComponent final : public Component {
public:
    FailingApplyComponent() {
        register_config(
            config_,
            ConfigOptions<FailingApplyConfig>{
                .apply = [this](ConfigInterface<FailingApplyConfig>& interface,
                                const FailingApplyConfig&, const FailingApplyConfig& next) {
                    interface.set(next);
                    if (fail_next_.exchange(false))
                        return ValidationResult::failure("apply failed after mutation");
                    return ValidationResult::success();
                },
            });
    }

    void update() override {
        const auto value = config_.value();
        std::lock_guard<std::mutex> lock{observed_mutex_};
        observed_ = value;
    }

    FailingApplyConfig snapshot() const {
        std::lock_guard<std::mutex> lock{observed_mutex_};
        return observed_;
    }

    ConfigInterface<FailingApplyConfig> config_;
    std::atomic<bool> fail_next_{false};

private:
    FailingApplyConfig observed_{};
    mutable std::mutex observed_mutex_;
};

TEST(ParametersHub, direct_transaction_syncs_ros_parameters_and_keeps_latest_rejection_status) {
    rclcpp::init(0, nullptr);
    ShutdownGuard shutdown_guard;

    ConfigInterface<DirectConfig> interface;
    auto declaration = make_direct_declaration("direct_config", interface);
    rmcs_executor::ParametersHub hub("direct_parameters_hub");
    hub.bind({&declaration});

    const auto first = hub.apply_transaction({
        {"direct_config", "kp", ParamValue{2.5}},
    });
    ASSERT_TRUE(first.ok) << first.error;
    hub.commit_pending();
    EXPECT_DOUBLE_EQ(interface.value().kp, 2.5);
    EXPECT_DOUBLE_EQ(hub.get_parameter("direct_config.kp").as_double(), 2.5);

    const auto second = hub.apply_transaction({
        {"direct_config", "ki", ParamValue{4.0}},
    });
    ASSERT_TRUE(second.ok) << second.error;
    const auto rejected = hub.apply_transaction({
        {"direct_config", "kp", ParamValue{3.5}},
    });
    EXPECT_FALSE(rejected.ok);
    hub.commit_pending();

    const auto status = hub.status();
    EXPECT_EQ(status.active_version, 3u);
    EXPECT_EQ(status.last_request, 3u);
    EXPECT_FALSE(status.last_accepted);
    EXPECT_NE(status.last_error.find("staged transaction is pending"), std::string::npos);
    EXPECT_DOUBLE_EQ(interface.value().ki, 4.0);
    EXPECT_DOUBLE_EQ(hub.get_parameter("direct_config.ki").as_double(), 4.0);
}

TEST(ParametersHub, active_snapshot_uses_component_actual_config_after_apply) {
    rclcpp::init(0, nullptr);
    ShutdownGuard shutdown_guard;

    ConfigInterface<DirectConfig> interface;
    double old_kp_seen = 0.0;
    auto declaration = make_direct_declaration("snapshot_config", interface);
    declaration.apply = [&](const std::any& old_config, const std::any& next_config) {
        old_kp_seen = std::any_cast<const DirectConfig&>(old_config).kp;
        auto applied = std::any_cast<const DirectConfig&>(next_config);
        applied.kp = 2.0;
        interface.set(applied);
        return ValidationResult::success();
    };
    rmcs_executor::ParametersHub hub("snapshot_parameters_hub");
    hub.bind({&declaration});

    ASSERT_TRUE(hub.apply_transaction({
        {"snapshot_config", "kp", ParamValue{5.0}},
    }).ok);
    hub.commit_pending();
    EXPECT_DOUBLE_EQ(interface.value().kp, 2.0);
    EXPECT_DOUBLE_EQ(hub.get_parameter("snapshot_config.kp").as_double(), 2.0);

    ASSERT_TRUE(hub.apply_transaction({
        {"snapshot_config", "ki", ParamValue{7.0}},
    }).ok);
    hub.commit_pending();
    EXPECT_DOUBLE_EQ(old_kp_seen, 2.0);
    EXPECT_DOUBLE_EQ(interface.value().ki, 7.0);
}

TEST(ParametersHub, failed_apply_rolls_back_current_component_and_ros_parameter) {
    TempDir dir;
    const auto base_path = dir.path / "rover.yaml";
    {
        std::ofstream base(base_path);
        base << "failing_config:\n"
                "  ros__parameters:\n"
                "    kp: 1.0\n";
    }

    auto component = make_component<FailingApplyComponent>("failing_config");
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
        rmcs_executor::Executor executor("rmcs_executor_rollback_test", rcl_executor, options);
        ShutdownGuard shutdown_guard;
        executor.add_component(component);
        executor.start();
        wait_for([&] { return component->snapshot().kp == 1.0; });

        auto& hub = executor.parameters_hub();
        component->fail_next_.store(true);
        const auto staged = hub.set_parameter(rclcpp::Parameter("failing_config.kp", 2.0));
        ASSERT_TRUE(staged.successful) << staged.reason;
        wait_for([&] {
            const auto status = hub.status();
            return !status.last_accepted
                && status.last_error.find("apply failed after mutation") != std::string::npos
                && component->snapshot().kp == 1.0;
        });

        const auto status = hub.status();
        EXPECT_FALSE(status.fatal);
        EXPECT_EQ(status.active_version, 1u);
        EXPECT_DOUBLE_EQ(component->snapshot().kp, 1.0);
        EXPECT_DOUBLE_EQ(hub.get_parameter("failing_config.kp").as_double(), 1.0);
    }
}

TEST(ParametersHub, empty_aggregate_config_has_no_reflected_fields) {
    static_assert(rmcs_executor::field_count<EmptyConfig>() == 0);
    EmptyConfig empty{};
    std::size_t count = 0;
    rmcs_executor::detail::for_each_leaf_field(
        empty, [&](std::string_view, const auto&) { ++count; });
    EXPECT_EQ(count, 0u);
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
    wait_for([&] { return component->snapshot().kp == 3.0; });

    const auto rejected = hub.apply_transaction({
        {"config_test", "kp", ParamValue{-1.0}},
    });
    EXPECT_FALSE(rejected.ok);
    EXPECT_NE(rejected.error.find("non-negative"), std::string::npos);
    EXPECT_DOUBLE_EQ(component->snapshot().kp, 3.0);

    const auto saved = hub.save();
    ASSERT_TRUE(saved.ok) << saved.error;
    EXPECT_EQ(saved.active_version, 2u);
}

} // namespace
