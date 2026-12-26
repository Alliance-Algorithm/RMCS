#pragma once

#include <memory>

#include <rmcs_executor/component.hpp>

#define PLUGINLIB_EXPORT_CLASS(ClassType, BaseType)                   \
    namespace {                                                       \
    const bool rmcs_ui_preview_registered_ = []() {                   \
        ::rmcs_executor::preview_component_class_name() = #ClassType; \
        ::rmcs_executor::preview_component_factory() =                \
            []() -> std::unique_ptr<::rmcs_executor::Component> {     \
            return std::make_unique<ClassType>();                     \
        };                                                            \
        return true;                                                  \
    }();                                                              \
    }
