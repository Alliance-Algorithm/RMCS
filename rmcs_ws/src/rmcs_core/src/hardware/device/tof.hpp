#pragma once

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <span>
#include <stdexcept>
#include <string>

#include <rmcs_executor/component.hpp>

#include "hardware/util/feedback_freshness.hpp"

namespace rmcs_core::hardware::device {

class Tof {
public:
    struct Config {
        Config& set_id(uint8_t value) { return id = value, *this; }
        Config& set_timeout_ms(double value) {
            if (!std::isfinite(value) || value <= 0. || value > 5000.)
                throw std::invalid_argument("TOF feedback timeout must be finite in (0, 5000] ms");
            timeout_ns = static_cast<std::uint64_t>(value * 1.e6);
            return *this;
        }
        uint8_t id = 0;
        std::uint64_t timeout_ns = 200'000'000;
    };

    explicit Tof(rmcs_executor::Component& status_component, const std::string& name_prefix) {
        status_component.register_output(
            name_prefix + "/distance", distance_, std::numeric_limits<double>::quiet_NaN());
        status_component.register_output(
            name_prefix + "/feedback_steady_ns", feedback_steady_ns_, std::uint64_t{0});
    }

    void configure(const Config& config) {
        id_ = config.id;
        timeout_ns_ = config.timeout_ns;
    }
    uint32_t recv_id() const { return 0x200 + id_; }
    double distance() const { return *distance_; }
    std::uint64_t feedback_steady_ns() const { return *feedback_steady_ns_; }

    // ACTIVE CAN Frame0: distance[3], status, signal strength[2], reserved[2].
    void store_status(std::span<const std::byte> can_data) { store_status(can_data, steady_ns()); }

    void store_status(std::span<const std::byte> can_data, std::uint64_t now_ns) {
        if (can_data.size() != 8) [[unlikely]]
            return;
        Package package{};
        std::memcpy(&package, can_data.data(), 6);
        package.received = true;
        package_.store(package, std::memory_order_relaxed);
        received_ns_.store(now_ns, std::memory_order_release);
    }

    void update_status() { update_status(steady_ns()); }

    void update_status(std::uint64_t now_ns) {
        const auto recv_ns = received_ns_.load(std::memory_order_acquire);
        const auto package = package_.load(std::memory_order_relaxed);
        const bool fresh = feedback_fresh(now_ns, recv_ns, timeout_ns_);
        const uint32_t raw =
            package.distance[0] | (package.distance[1] << 8) | (package.distance[2] << 16);
        *distance_ = fresh && package.received && package.status == 0 && raw > 0
                       ? static_cast<double>(raw) / 1000.
                       : std::numeric_limits<double>::quiet_NaN();
        *feedback_steady_ns_ = recv_ns;
    }

private:
    static std::uint64_t steady_ns() {
        return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                              std::chrono::steady_clock::now().time_since_epoch())
                                              .count());
    }

    struct alignas(uint64_t) Package {
        uint8_t distance[3], status, signal_strength[2], reserved;
        bool received;
    };
    static_assert(sizeof(Package) == 8);
    static_assert(std::atomic<Package>::is_always_lock_free);

    rmcs_executor::Component::OutputInterface<double> distance_;
    rmcs_executor::Component::OutputInterface<std::uint64_t> feedback_steady_ns_;
    std::atomic<Package> package_{Package{}};
    std::atomic<std::uint64_t> received_ns_{0};
    std::uint64_t timeout_ns_ = 200'000'000;
    uint8_t id_ = 0;
};

} // namespace rmcs_core::hardware::device
