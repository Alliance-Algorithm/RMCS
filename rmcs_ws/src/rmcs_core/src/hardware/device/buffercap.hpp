#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

#include <rmcs_executor/component.hpp>
#include <rmcs_utility/endian_promise.hpp>

namespace rmcs_core::hardware::device {

class Buffercap {
public:
    explicit Buffercap(rmcs_executor::Component& status_component) {
        status_component.register_output("/chassis/buffercap/voltage", voltage_, kNaN);
    }

    void store_status(std::span<const std::byte> can_data) {
        if (can_data.size() != 2) [[unlikely]]
            return;

        const auto raw_voltage = rmcs_utility::le_uint16_t::decode({can_data[0], can_data[1]});
        raw_voltage_.store(raw_voltage, std::memory_order_relaxed);
    }

    void update_status() {
        const auto raw_voltage = raw_voltage_.load(std::memory_order_relaxed);
        *voltage_ = raw_voltage >= 0 ? raw_voltage / 10.0 : kNaN;
    }

private:
    static constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

    rmcs_executor::Component::OutputInterface<double> voltage_;
    std::atomic<std::int32_t> raw_voltage_{-1};
};

} // namespace rmcs_core::hardware::device
