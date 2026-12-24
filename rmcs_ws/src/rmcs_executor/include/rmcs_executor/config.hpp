// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <any>
#include <cstddef>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <typeinfo>
#include <utility>
#include <vector>

#include "parameter_reflection.hpp"

namespace rmcs_executor {

struct ValidationResult {
    bool ok{true};
    std::string error;

    static ValidationResult success() { return ValidationResult{}; }
    static ValidationResult failure(std::string message) {
        return ValidationResult{false, std::move(message)};
    }
};

template <typename Config>
class ConfigInterface {
public:
    const Config& value() const { return value_; }

    void set(const Config& value) { value_ = value; }

    bool registered() const { return registered_; }
    void mark_registered() { registered_ = true; }

private:
    Config value_{};
    bool registered_{false};
};

template <typename Config>
struct ConfigOptions {
    using ValidateFn =
        std::function<ValidationResult(const Config&)>;
    using ApplyFn =
        std::function<ValidationResult(ConfigInterface<Config>&, const Config&, const Config&)>;

    ValidateFn validate = [](const Config&) { return ValidationResult::success(); };
    ApplyFn apply = [](ConfigInterface<Config>& interface, const Config&, const Config& next) {
        interface.set(next);
        return ValidationResult::success();
    };
};

struct FieldMeta {
    std::string name;
    detail::FieldKind kind{detail::FieldKind::Unsupported};
};

struct ConfigDeclaration {
    std::string component;
    const std::type_info* type{&typeid(void)};
    std::vector<FieldMeta> fields;

    std::function<std::any()> snapshot;
    std::function<ValidationResult(const std::any&)> validate;
    std::function<ValidationResult(const std::any&, const std::any&)> apply;
    std::function<bool(std::any&, std::string_view, const detail::ParamValue&)> set_field;
    std::function<std::optional<detail::ParamValue>(const std::any&, std::string_view)> get_field;
};

} // namespace rmcs_executor
