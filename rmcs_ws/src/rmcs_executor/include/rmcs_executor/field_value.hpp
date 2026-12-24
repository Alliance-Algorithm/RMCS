// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <array>
#include <cmath>
#include <concepts>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace rmcs_executor::detail {

enum class FieldKind {
    Bool,
    Int,
    Double,
    String,
    BoolArray,
    IntArray,
    DoubleArray,
    StringArray,
    Object,
    ObjectArray,
    Unsupported
};

struct Value;
using ValueArray = std::vector<Value>;
using ValueObject = std::vector<std::pair<std::string, Value>>;

struct Value {
    using Storage =
        std::variant<bool, std::int64_t, double, std::string, ValueArray, ValueObject>;

    Storage data;

    template <typename T>
    requires(!std::same_as<std::remove_cvref_t<T>, Value>)
    Value(T&& value) : data(std::forward<T>(value)) {}

    Value(const Value&)            = default;
    Value(Value&&)                 = default;
    Value& operator=(const Value&) = default;
    Value& operator=(Value&&)      = default;

    bool operator==(const Value& other) const;
    bool operator!=(const Value& other) const { return !(*this == other); }
};

inline bool Value::operator==(const Value& other) const {
    if (data.index() != other.data.index())
        return false;
    if (const auto* value = std::get_if<bool>(&data))
        return *value == std::get<bool>(other.data);
    if (const auto* value = std::get_if<std::int64_t>(&data))
        return *value == std::get<std::int64_t>(other.data);
    if (const auto* value = std::get_if<double>(&data))
        return *value == std::get<double>(other.data);
    if (const auto* value = std::get_if<std::string>(&data))
        return *value == std::get<std::string>(other.data);
    if (const auto* value = std::get_if<ValueArray>(&data))
        return *value == *std::get_if<ValueArray>(&other.data);
    if (const auto* value = std::get_if<ValueObject>(&data))
        return *value == *std::get_if<ValueObject>(&other.data);
    return false;
}

using ParamValue = Value;

inline bool finite_number(double value) { return std::isfinite(value); }

template <typename T>
concept ScalarField = std::same_as<std::remove_cvref_t<T>, bool> || std::integral<T>
                      || std::floating_point<T> || std::same_as<std::remove_cvref_t<T>, std::string>;

template <typename T>
struct is_std_array : std::false_type {};

template <typename T, std::size_t N>
struct is_std_array<std::array<T, N>> : std::true_type {};

template <typename T>
struct is_std_vector : std::false_type {};

template <typename T>
struct is_std_vector<std::vector<T>> : std::true_type {};

template <typename T>
concept SequenceField =
    is_std_array<std::remove_cvref_t<T>>::value || is_std_vector<std::remove_cvref_t<T>>::value;

template <typename T>
concept ReflectedObject = std::is_aggregate_v<std::remove_cvref_t<T>> && !ScalarField<T>
                          && !SequenceField<T>;

template <typename T>
constexpr FieldKind scalar_array_kind() {
    using U = std::remove_cvref_t<T>;
    if constexpr (std::same_as<U, bool>)
        return FieldKind::BoolArray;
    else if constexpr (std::integral<U>)
        return FieldKind::IntArray;
    else if constexpr (std::floating_point<U>)
        return FieldKind::DoubleArray;
    else if constexpr (std::same_as<U, std::string>)
        return FieldKind::StringArray;
    else
        return FieldKind::Unsupported;
}

template <typename T>
std::int64_t encode_integer(const T& value) {
    using U = std::remove_cvref_t<T>;
    if constexpr (std::signed_integral<U>) {
        if constexpr (sizeof(U) < sizeof(std::int64_t)) {
            return static_cast<std::int64_t>(value);
        } else {
            if (value < static_cast<U>(std::numeric_limits<std::int64_t>::lowest())
                || value > static_cast<U>(std::numeric_limits<std::int64_t>::max()))
                throw std::out_of_range("integer field out of int64 range");
            return static_cast<std::int64_t>(value);
        }
    } else {
        if constexpr (sizeof(U) < sizeof(std::int64_t)) {
            return static_cast<std::int64_t>(value);
        } else {
            if (static_cast<std::uint64_t>(value)
                > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max()))
                throw std::out_of_range("unsigned integer field out of int64 range");
            return static_cast<std::int64_t>(value);
        }
    }
}

template <typename T>
bool decode_integer(std::int64_t value, T& out) {
    using U = std::remove_cvref_t<T>;
    if constexpr (std::signed_integral<U>) {
        if (value < static_cast<std::int64_t>(std::numeric_limits<U>::lowest())
            || value > static_cast<std::int64_t>(std::numeric_limits<U>::max()))
            return false;
    } else {
        if (value < 0
            || static_cast<std::uint64_t>(value)
                   > static_cast<std::uint64_t>(std::numeric_limits<U>::max()))
            return false;
    }
    out = static_cast<U>(value);
    return true;
}

template <typename T>
bool decode_floating(const Value& value, T& out) {
    using U = std::remove_cvref_t<T>;
    double number{};
    if (const auto* v = std::get_if<double>(&value.data))
        number = *v;
    else if (const auto* v = std::get_if<std::int64_t>(&value.data))
        number = static_cast<double>(*v);
    else
        return false;
    if (!finite_number(number))
        return false;
    if constexpr (!std::same_as<U, double>) {
        if (number < static_cast<double>(std::numeric_limits<U>::lowest())
            || number > static_cast<double>(std::numeric_limits<U>::max()))
            return false;
    }
    out = static_cast<U>(number);
    return true;
}

template <typename T>
struct FieldTraits {
    static constexpr bool supported = false;
    static constexpr FieldKind kind = FieldKind::Unsupported;

    static Value encode(const T&) {
        throw std::invalid_argument("Unsupported config field type");
    }

    static bool decode(const Value&, T&) { return false; }
};

template <>
struct FieldTraits<bool> {
    static constexpr bool supported = true;
    static constexpr FieldKind kind = FieldKind::Bool;

    static Value encode(bool value) { return Value{value}; }

    static bool decode(const Value& value, bool& out) {
        const auto* parsed = std::get_if<bool>(&value.data);
        if (!parsed)
            return false;
        out = *parsed;
        return true;
    }
};

template <typename T>
requires(std::integral<T> && !std::same_as<std::remove_cvref_t<T>, bool>)
struct FieldTraits<T> {
    static constexpr bool supported = true;
    static constexpr FieldKind kind = FieldKind::Int;

    static Value encode(const T& value) { return Value{encode_integer(value)}; }

    static bool decode(const Value& value, T& out) {
        const auto* parsed = std::get_if<std::int64_t>(&value.data);
        return parsed != nullptr && decode_integer(*parsed, out);
    }
};

template <typename T>
requires std::floating_point<T>
struct FieldTraits<T> {
    static constexpr bool supported = true;
    static constexpr FieldKind kind = FieldKind::Double;

    static Value encode(const T& value) {
        const double number = static_cast<double>(value);
        if (!finite_number(number))
            throw std::invalid_argument("Floating config field must be finite");
        return Value{number};
    }

    static bool decode(const Value& value, T& out) {
        return decode_floating(value, out);
    }
};

template <>
struct FieldTraits<std::string> {
    static constexpr bool supported = true;
    static constexpr FieldKind kind = FieldKind::String;

    static Value encode(const std::string& value) { return Value{value}; }

    static bool decode(const Value& value, std::string& out) {
        const auto* parsed = std::get_if<std::string>(&value.data);
        if (!parsed)
            return false;
        out = *parsed;
        return true;
    }
};

} // namespace rmcs_executor::detail
