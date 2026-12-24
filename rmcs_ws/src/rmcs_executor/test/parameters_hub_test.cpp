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

template <typename Config>
rmcs_executor::ConfigDeclaration make_declaration(
    const std::string& component, ConfigInterface<Config>& interface,
    rmcs_executor::ConfigOptions<Config> options = {}) {
    using rmcs_executor::ConfigDeclaration;
    using rmcs_executor::FieldMeta;
    Config default_config{};
    std::vector<FieldMeta> fields;
    rmcs_executor::detail::for_each_leaf_field(
        default_config, [&](std::string_view path, const auto& value) {
            using FieldT = std::remove_cvref_t<decltype(value)>;
            fields.push_back(FieldMeta{
                std::string{path}, rmcs_executor::detail::field_kind_of<FieldT>()});
        });
    ConfigDeclaration declaration;
    declaration.component = component;
    declaration.type      = &typeid(Config);
    declaration.fields    = std::move(fields);
    declaration.snapshot  = [&interface] { return std::any(interface.value()); };
    declaration.validate  = [options](const std::any& candidate) {
        return options.validate(std::any_cast<const Config&>(candidate));
    };
    declaration.apply = [options, &interface](
                            const std::any& old_config, const std::any& next_config) {
        return options.apply(
            interface, std::any_cast<const Config&>(old_config),
            std::any_cast<const Config&>(next_config));
    };
    declaration.set_field = [](std::any& candidate, std::string_view path,
                               const ParamValue& value) {
        auto* config = std::any_cast<Config>(&candidate);
        return config != nullptr
            && rmcs_executor::detail::set_field_value(*config, path, value);
    };
    declaration.get_field = [](const std::any& candidate, std::string_view path) {
        return rmcs_executor::detail::get_field_value(
            std::any_cast<const Config&>(candidate), path);
    };
    return declaration;
}

struct StringChild {
    std::string value{"normal"};
};
struct StringChildrenConfig {
    std::vector<StringChild> children{};
};
struct RollbackConfig {
    double kp{1.0};
};
struct StuckRollbackConfig {
    double kp{1.0};
};
struct MultiKpConfig {
    double kp{1.0};
};
struct MultiKiConfig {
    double ki{2.0};
};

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

TEST(ParametersHub, object_array_string_values_round_trip_through_save_and_restart) {
    rclcpp::init(0, nullptr);
    ShutdownGuard shutdown_guard;
    TempDir dir;
    const auto overlay_path = dir.path / "parameters.tuning.yaml";

    ConfigInterface<StringChildrenConfig> interface;
    auto declaration = make_declaration("string_children", interface);
    rmcs_executor::ParametersHub hub("string_children_hub");
    hub.set_overlay_file(overlay_path.string());
    hub.bind({&declaration});

    ValueArray children;
    children.push_back(ParamValue{ValueObject{{"value", ParamValue{std::string{"123"}}}}});
    children.push_back(ParamValue{ValueObject{{"value", ParamValue{std::string{"true"}}}}});
    children.push_back(ParamValue{ValueObject{{"value", ParamValue{std::string{"normal"}}}}});
    ASSERT_TRUE(hub.apply_transaction({
        {"string_children", "children", ParamValue{std::move(children)}},
    }).ok);
    hub.commit_pending();
    ASSERT_EQ(interface.value().children.size(), 3u);
    EXPECT_EQ(interface.value().children[0].value, "123");
    EXPECT_EQ(interface.value().children[1].value, "true");
    EXPECT_EQ(interface.value().children[2].value, "normal");

    const auto saved = hub.save();
    ASSERT_TRUE(saved.ok) << saved.error;
    EXPECT_EQ(saved.fields, 1u);
    const YAML::Node overlay = YAML::LoadFile(overlay_path.string());
    const auto first_value = overlay["string_children"]["ros__parameters"]["children"][0]["value"];
    EXPECT_EQ(first_value.Tag(), "tag:yaml.org,2002:str");

    ConfigInterface<StringChildrenConfig> restarted_interface;
    auto restarted_declaration = make_declaration("string_children", restarted_interface);
    rmcs_executor::ParametersHub restarted_hub("string_children_restarted_hub");
    restarted_hub.set_overlay_file(overlay_path.string());
    ASSERT_NO_THROW(restarted_hub.bind({&restarted_declaration}));
    ASSERT_EQ(restarted_interface.value().children.size(), 3u);
    EXPECT_EQ(restarted_interface.value().children[0].value, "123");
    EXPECT_EQ(restarted_interface.value().children[1].value, "true");
    EXPECT_EQ(restarted_interface.value().children[2].value, "normal");
}

TEST(ParametersHub, rollback_passes_actual_snapshots_as_old_config) {
    rclcpp::init(0, nullptr);
    ShutdownGuard shutdown_guard;

    ConfigInterface<RollbackConfig> first_interface;
    double first_rollback_old = -1.0;
    rmcs_executor::ConfigOptions<RollbackConfig> first_options;
    first_options.apply = [&](ConfigInterface<RollbackConfig>& interface,
                              const RollbackConfig& old_config,
                              const RollbackConfig& next_config) {
        if (next_config.kp == 1.0) {
            first_rollback_old = old_config.kp;
            interface.set(next_config);
            return ValidationResult::success();
        }
        auto normalized = next_config;
        normalized.kp   = 1.5;
        interface.set(normalized);
        return ValidationResult::success();
    };

    ConfigInterface<RollbackConfig> second_interface;
    double second_rollback_old = -1.0;
    rmcs_executor::ConfigOptions<RollbackConfig> second_options;
    second_options.apply = [&](ConfigInterface<RollbackConfig>& interface,
                               const RollbackConfig& old_config,
                               const RollbackConfig& next_config) {
        if (next_config.kp == 1.0) {
            second_rollback_old = old_config.kp;
            interface.set(next_config);
            return ValidationResult::success();
        }
        return ValidationResult::failure("apply failed");
    };

    std::vector<rmcs_executor::ConfigDeclaration> declarations;
    declarations.reserve(2);
    declarations.push_back(
        make_declaration("first_rollback", first_interface, first_options));
    declarations.push_back(
        make_declaration("second_rollback", second_interface, second_options));
    rmcs_executor::ParametersHub hub("rollback_old_config_hub");
    hub.bind({&declarations[0], &declarations[1]});
    ASSERT_TRUE(hub.apply_transaction({
        {"first_rollback", "kp", ParamValue{2.0}},
        {"second_rollback", "kp", ParamValue{2.0}},
    }).ok);
    hub.commit_pending();

    EXPECT_DOUBLE_EQ(first_rollback_old, 1.5);
    EXPECT_DOUBLE_EQ(second_rollback_old, 1.0);
    EXPECT_DOUBLE_EQ(first_interface.value().kp, 1.0);
    EXPECT_DOUBLE_EQ(second_interface.value().kp, 1.0);
    const auto status = hub.status();
    EXPECT_FALSE(status.fatal);
    EXPECT_EQ(status.active_version, 1u);
    EXPECT_NE(status.last_error.find("apply failed"), std::string::npos);
}

TEST(ParametersHub, rollback_verification_failure_enters_fatal_state) {
    rclcpp::init(0, nullptr);
    ShutdownGuard shutdown_guard;

    ConfigInterface<StuckRollbackConfig> first_interface;
    rmcs_executor::ConfigOptions<StuckRollbackConfig> first_options;
    first_options.apply = [&](ConfigInterface<StuckRollbackConfig>& interface,
                              const StuckRollbackConfig&,
                              const StuckRollbackConfig& next_config) {
        auto applied = next_config;
        applied.kp   = 2.0;
        interface.set(applied);
        return ValidationResult::success();
    };

    ConfigInterface<StuckRollbackConfig> second_interface;
    rmcs_executor::ConfigOptions<StuckRollbackConfig> second_options;
    second_options.apply = [&](ConfigInterface<StuckRollbackConfig>& interface,
                               const StuckRollbackConfig& old_config,
                               const StuckRollbackConfig& next_config) {
        if (next_config.kp == old_config.kp) {
            interface.set(next_config);
            return ValidationResult::success();
        }
        return ValidationResult::failure("apply failed");
    };

    std::vector<rmcs_executor::ConfigDeclaration> declarations;
    declarations.reserve(2);
    declarations.push_back(
        make_declaration("stuck_first", first_interface, first_options));
    declarations.push_back(
        make_declaration("stuck_second", second_interface, second_options));
    rmcs_executor::ParametersHub hub("stuck_rollback_hub");
    hub.bind({&declarations[0], &declarations[1]});
    ASSERT_TRUE(hub.apply_transaction({
        {"stuck_first", "kp", ParamValue{3.0}},
        {"stuck_second", "kp", ParamValue{3.0}},
    }).ok);
    hub.commit_pending();

    const auto status = hub.status();
    EXPECT_TRUE(status.fatal);
    EXPECT_FALSE(status.last_accepted);
    EXPECT_NE(status.last_error.find("rollback failed"), std::string::npos);
    EXPECT_EQ(status.active_version, 1u);
    EXPECT_DOUBLE_EQ(first_interface.value().kp, 2.0);
    EXPECT_DOUBLE_EQ(second_interface.value().kp, 1.0);
}

TEST(ParametersHub, save_merges_multiple_configs_for_same_component) {
    rclcpp::init(0, nullptr);
    ShutdownGuard shutdown_guard;
    TempDir dir;
    const auto overlay_path = dir.path / "parameters.tuning.yaml";

    ConfigInterface<MultiKpConfig> kp_interface;
    ConfigInterface<MultiKiConfig> ki_interface;
    auto kp_declaration = make_declaration("multi_config", kp_interface);
    auto ki_declaration = make_declaration("multi_config", ki_interface);
    rmcs_executor::ParametersHub hub("multi_config_hub");
    hub.set_overlay_file(overlay_path.string());
    hub.bind({&kp_declaration, &ki_declaration});
    ASSERT_TRUE(hub.apply_transaction({
        {"multi_config", "kp", ParamValue{1.5}},
        {"multi_config", "ki", ParamValue{3.5}},
    }).ok);
    hub.commit_pending();

    const auto saved = hub.save();
    ASSERT_TRUE(saved.ok) << saved.error;
    EXPECT_EQ(saved.fields, 2u);
    const YAML::Node overlay  = YAML::LoadFile(overlay_path.string());
    const YAML::Node parameters = overlay["multi_config"]["ros__parameters"];
    EXPECT_DOUBLE_EQ(parameters["kp"].as<double>(), 1.5);
    EXPECT_DOUBLE_EQ(parameters["ki"].as<double>(), 3.5);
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
