#pragma once

#include <any>
#include <functional>
#include <memory>
#include <string>
#include <typeindex>
#include <unordered_map>

namespace rmcs_executor {

// Lightweight in-memory blackboard used by tools/ui_preview to feed any RMCS UI Component
// without requiring a running ROS 2 executor.
class PreviewBlackboard {
public:
    static PreviewBlackboard& instance() {
        static PreviewBlackboard bb;
        return bb;
    }

    template <typename T>
    std::shared_ptr<T> get_or_create(const std::string& name) {
        auto& by_type = slots_[name];
        const auto key = std::type_index(typeid(T));
        auto it = by_type.find(key);
        if (it == by_type.end()) {
            auto ptr = std::make_shared<T>();
            by_type.emplace(key, ptr);
            return ptr;
        }
        return std::any_cast<std::shared_ptr<T>>(it->second);
    }

    template <typename T>
    void set(const std::string& name, const T& value) {
        *get_or_create<T>(name) = value;
    }

    template <typename T>
    bool has(const std::string& name) const {
        auto it = slots_.find(name);
        if (it == slots_.end())
            return false;
        return it->second.find(std::type_index(typeid(T))) != it->second.end();
    }

private:
    std::unordered_map<std::string, std::unordered_map<std::type_index, std::any>> slots_;
};

template <typename T>
class InputInterface {
public:
    InputInterface() = default;

    bool ready() const noexcept { return ptr_ != nullptr; }
    bool active() const noexcept { return ptr_ != nullptr; }

    const T& operator*() const noexcept { return *ptr_; }
    const T* operator->() const noexcept { return ptr_; }

    void bind_directly(const T& value) noexcept {
        owned_.reset();
        ptr_ = &value;
    }

    void bind_shared(std::shared_ptr<T> shared) noexcept {
        owned_ = std::move(shared);
        ptr_ = owned_.get();
    }

private:
    std::shared_ptr<T> owned_{};
    const T* ptr_ = nullptr;
};

template <typename T>
class OutputInterface {
public:
    OutputInterface() = default;

    bool ready() const noexcept { return ptr_ != nullptr; }

    T& operator*() const noexcept { return *ptr_; }
    T* operator->() const noexcept { return ptr_; }

    void bind_shared(std::shared_ptr<T> shared) noexcept {
        owned_ = std::move(shared);
        ptr_ = owned_.get();
    }

private:
    std::shared_ptr<T> owned_{};
    T* ptr_ = nullptr;
};

class Component {
public:
    template <typename T>
    using InputInterface = ::rmcs_executor::InputInterface<T>;

    template <typename T>
    using OutputInterface = ::rmcs_executor::OutputInterface<T>;

    virtual ~Component() = default;

    virtual void before_pairing() {}
    virtual void before_updating() {}
    virtual void update() = 0;

protected:
    static std::string get_component_name() { return "ui_preview_component"; }

    template <typename T>
    void register_input(const std::string& name, InputInterface<T>& iface, bool = true) {
        iface.bind_shared(PreviewBlackboard::instance().get_or_create<T>(name));
    }

    template <typename T>
    void register_output(const std::string& name, OutputInterface<T>& iface) {
        iface.bind_shared(PreviewBlackboard::instance().get_or_create<T>(name));
    }

    template <typename T, typename U>
    void register_output(const std::string& name, OutputInterface<T>& iface, U&& initial) {
        auto ptr = PreviewBlackboard::instance().get_or_create<T>(name);
        *ptr = static_cast<T>(std::forward<U>(initial));
        iface.bind_shared(std::move(ptr));
    }
};

using ComponentFactory = std::function<std::unique_ptr<Component>()>;

inline ComponentFactory& preview_component_factory() {
    static ComponentFactory factory;
    return factory;
}

inline std::string& preview_component_class_name() {
    static std::string name;
    return name;
}

} // namespace rmcs_executor
