// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

#include "field_value.hpp"


namespace rmcs_executor::detail {

// Aggregate field counter; requires a public aggregate type.
struct StructCounter {
    template <typename T>
    requires(std::is_aggregate_v<std::remove_cvref_t<T>>)
    static constexpr std::size_t count() {
        using T_                   = std::remove_cvref_t<T>;
        constexpr std::size_t all  = count_all<T_>();
        return all - count_array<T_, all>();
    }

private:
    struct Count {
        std::size_t c;

        template <typename T>
        requires(!std::is_copy_constructible_v<T> && !std::is_move_constructible_v<T>)
        constexpr operator T() const;

        template <typename T>
        requires std::is_copy_constructible_v<T>
        constexpr operator T&() const;

        template <typename T>
        requires std::is_move_constructible_v<T>
        constexpr operator T&&() const;
    };

    template <typename T>
    static constexpr std::size_t count_all() {
        using T_ = std::remove_cvref_t<T>;
        return count_impl<T_>();
    }

    template <typename T, bool Last = false>
    static constexpr std::size_t count_impl(auto&&... args) {
        constexpr bool constructible = requires { T{args...}; };
        if constexpr (!constructible && Last)
            return sizeof...(args) - 1;
        else if constexpr (sizeof...(args) < 128)
            return count_impl<T, constructible>(args..., Count{});
        else
            static_assert(sizeof...(args) < 128, "Too many aggregate fields");
    }

    template <typename T, std::size_t Total>
    static constexpr std::size_t count_array() {
        if constexpr (Total == 0) {
            return 0;
        } else {
            return []<std::size_t... Before>(std::index_sequence<Before...>) {
                std::size_t count   = 0;
                std::size_t next    = 0;
                (void)next;
                ((count += test_array_at<T, Total, Before>(next)), ...);
                return count;
            }(std::make_index_sequence<Total - 1>{});
        }
    }

    template <typename T, std::size_t Total, std::size_t Pos>
    static constexpr std::size_t test_array_at(std::size_t& next) {
        return test_array_at_impl<T, Total>(
            std::make_index_sequence<Pos>{}, std::make_index_sequence<2>{},
            std::make_index_sequence<Total - 2 - Pos>{}, next);
    }

    template <typename T, std::size_t Total, std::size_t... Before,
              std::size_t... Array, std::size_t... After>
    static constexpr std::size_t test_array_at_impl(
        std::index_sequence<Before...>, std::index_sequence<Array...>,
        std::index_sequence<After...>, std::size_t& next,
        std::size_t count = 0) {
        constexpr bool as_array = requires {
            T{Count{Before}..., {Count{Array}...}, Count{After}...};
        };
        constexpr bool as_struct = requires {
            T{Count{Before}..., {Count{Array}...}, Count{}, Count{After}...};
        };
        if (sizeof...(Before) != next)
            return 0;
        if constexpr (as_array && !as_struct) {
            next = sizeof...(Before) + sizeof...(Array) - 1;
            return count + sizeof...(Array) - 1;
        } else if constexpr (sizeof...(After) > 0) {
            return test_array_at_impl<T, Total>(
                std::make_index_sequence<sizeof...(Before)>{},
                std::make_index_sequence<sizeof...(Array) + 1>{},
                std::make_index_sequence<Total - 1 - sizeof...(Before)
                                        - sizeof...(Array)>{},
                next, count);
        } else {
            ++next;
            return count;
        }
    }
};

template <typename T>
struct DeclVal {
    static T value;
};

#if !defined(__PRETTY_FUNCTION__) && !defined(__GNUC__)
#define __PRETTY_FUNCTION__ __FUNCSIG__
#endif

template <auto ptr>
constexpr auto field_name() {
    constexpr std::string_view pretty = __PRETTY_FUNCTION__;
#if defined(__clang__)
    return pretty.substr(0, pretty.size() - 1).substr(pretty.find_last_of('.') + 1);
#elif defined(__GNUC__)
    return pretty.substr(0, pretty.size() - 2).substr(pretty.find_last_of(':') + 1);
#elif defined(_MSC_VER)
    return pretty.substr(0, pretty.size() - 7).substr(pretty.find_last_of('-') + 2);
#else
    static_assert(sizeof(ptr) == 0, "Unsupported compiler");
#endif
}

template <typename T, std::size_t N>
struct FieldNamesImpl;

template <typename T, std::size_t N>
struct FieldTupleImpl;

template <typename T>
struct FieldNamesImpl<T, 0> {
    template <std::size_t... Idx>
    static constexpr std::array<std::string_view, 0> get(std::index_sequence<Idx...>) {
        return {};
    }
};

template <typename T>
struct FieldTupleImpl<T, 0> {
    static auto get(T&) { return std::tuple<>{}; }
    static auto get(const T&) { return std::tuple<>{}; }
};

#define RMCS_REFLECT_FIELDS(N, ...)                                            \
    template <typename T>                                                     \
    struct FieldNamesImpl<T, N> {                                             \
        template <std::size_t... Idx>                                         \
        static constexpr std::array<std::string_view, N> get(                 \
            std::index_sequence<Idx...>) {                                    \
            constexpr auto members = [] {                                     \
                auto& [__VA_ARGS__] = DeclVal<T>::value;                      \
                return std::tie(__VA_ARGS__);                                 \
            }();                                                              \
            return {field_name<&std::get<Idx>(members)>()...};                \
        }                                                                     \
    };                                                                        \
    template <typename T>                                                     \
    struct FieldTupleImpl<T, N> {                                             \
        static auto get(T& object) {                                          \
            auto& [__VA_ARGS__] = object;                                     \
            return std::tie(__VA_ARGS__);                                     \
        }                                                                     \
        static auto get(const T& object) {                                    \
            const auto& [__VA_ARGS__] = object;                               \
            return std::tie(__VA_ARGS__);                                     \
        }                                                                     \
    };

#include "rmcs_executor/parameter_reflection_arity.inc"

#undef RMCS_REFLECT_FIELDS

template <typename T>
constexpr auto field_tuple(T& object) {
    using U                     = std::remove_cvref_t<T>;
    constexpr std::size_t count = StructCounter::count<U>();
    return FieldTupleImpl<U, count>::get(object);
}

template <typename T>
constexpr auto field_names() {
    using U                     = std::remove_cvref_t<T>;
    constexpr std::size_t count = StructCounter::count<U>();
    return FieldNamesImpl<U, count>::get(std::make_index_sequence<count>{});
}

template <typename T, typename Fn>
void for_each_field(T& object, Fn&& fn) {
    using U                     = std::remove_cvref_t<T>;
    constexpr std::size_t count = StructCounter::count<U>();
    static constexpr auto names = field_names<U>();
    auto tuple                  = field_tuple(object);
    [&]<std::size_t... Idx>(std::index_sequence<Idx...>) {
        (fn(names[Idx], std::get<Idx>(tuple)), ...);
    }(std::make_index_sequence<count>{});
}

template <typename T>
Value encode_field_value(const T& value);

template <typename T>
bool decode_field_value(const Value& value, T& out);

template <typename T>
requires ReflectedObject<T>
struct FieldTraits<T> {
    static constexpr bool supported = true;
    static constexpr FieldKind kind = FieldKind::Object;

    static Value encode(const T& object) {
        ValueObject fields;
        fields.reserve(StructCounter::count<T>());
        for_each_field(object, [&](std::string_view name, const auto& field) {
            fields.emplace_back(std::string{name}, encode_field_value(field));
        });
        return Value{std::move(fields)};
    }

    static bool decode(const Value& value, T& out) {
        const auto* fields = std::get_if<ValueObject>(&value.data);
        if (!fields)
            return false;
        bool ok    = true;
        std::size_t seen = 0;
        for_each_field(out, [&](std::string_view name, auto& field) {
            const Value* matched = nullptr;
            for (const auto& entry : *fields) {
                if (std::string_view{entry.first} == name) {
                    matched = &entry.second;
                    break;
                }
            }
            if (!matched) {
                ok = false;
                return;
            }
            ++seen;
            if (!decode_field_value(*matched, field))
                ok = false;
        });
        return ok && seen == fields->size();
    }
};

template <typename T, std::size_t N>
struct FieldTraits<std::array<T, N>> {
    using E = std::remove_cvref_t<T>;
    static constexpr bool supported = ScalarField<E> || ReflectedObject<E>;
    static constexpr FieldKind kind = ScalarField<E> ? scalar_array_kind<E>() : FieldKind::ObjectArray;

    static Value encode(const std::array<T, N>& value) {
        ValueArray items;
        items.reserve(N);
        for (const auto& item : value)
            items.push_back(encode_field_value(item));
        return Value{std::move(items)};
    }

    static bool decode(const Value& value, std::array<T, N>& out) {
        const auto* items = std::get_if<ValueArray>(&value.data);
        if (!items || items->size() != N)
            return false;
        for (std::size_t index = 0; index < N; ++index) {
            if (!decode_field_value((*items)[index], out[index]))
                return false;
        }
        return true;
    }
};

template <typename T>
struct FieldTraits<std::vector<T>> {
    using E = std::remove_cvref_t<T>;
    static constexpr bool supported = ScalarField<E> || ReflectedObject<E>;
    static constexpr FieldKind kind = ScalarField<E> ? scalar_array_kind<E>() : FieldKind::ObjectArray;

    static Value encode(const std::vector<T>& value) {
        ValueArray items;
        items.reserve(value.size());
        for (const auto& item : value)
            items.push_back(encode_field_value(item));
        return Value{std::move(items)};
    }

    static bool decode(const Value& value, std::vector<T>& out) {
        const auto* items = std::get_if<ValueArray>(&value.data);
        if (!items)
            return false;
        out.clear();
        out.reserve(items->size());
        for (const auto& item : *items) {
            T decoded{};
            if (!decode_field_value(item, decoded))
                return false;
            out.push_back(std::move(decoded));
        }
        return true;
    }
};

template <typename T>
Value encode_field_value(const T& value) {
    return FieldTraits<std::remove_cvref_t<T>>::encode(value);
}

template <typename T>
bool decode_field_value(const Value& value, T& out) {
    return FieldTraits<std::remove_cvref_t<T>>::decode(value, out);
}

template <typename T>
constexpr FieldKind field_kind_of() {
    return FieldTraits<std::remove_cvref_t<T>>::kind;
}

template <typename T>
constexpr bool is_supported_field_v = FieldTraits<std::remove_cvref_t<T>>::supported;

template <typename T, typename Fn>
void for_each_leaf_field(const T& object, Fn&& fn, std::string_view prefix = {}) {
    for_each_field(object, [&](std::string_view name, const auto& field) {
        using FieldT = std::remove_cvref_t<decltype(field)>;
        std::string path;
        if (!prefix.empty()) {
            path.reserve(prefix.size() + 1 + name.size());
            path.append(prefix);
            path.push_back('.');
            path.append(name);
        } else {
            path.assign(name);
        }
        if constexpr (ReflectedObject<FieldT>) {
            for_each_leaf_field(field, fn, path);
        } else if constexpr (FieldTraits<FieldT>::supported) {
            fn(path, field);
        } else {
            static_assert(FieldTraits<FieldT>::supported,
                          "Unsupported config field type: add a FieldTraits specialization");
        }
    });
}

inline std::pair<std::string_view, std::string_view> split_path(std::string_view path) {
    const auto dot = path.find('.');
    if (dot == std::string_view::npos)
        return {path, {}};
    return {path.substr(0, dot), path.substr(dot + 1)};
}

template <typename T>
std::optional<Value> get_field_value(const T& object, std::string_view path) {
    if (path.empty())
        return std::nullopt;
    const auto [head, tail] = split_path(path);
    std::optional<Value> result;
    for_each_field(object, [&](std::string_view name, const auto& field) {
        if (result || name != head)
            return;
        using FieldT = std::remove_cvref_t<decltype(field)>;
        if constexpr (ReflectedObject<FieldT>) {
            if (tail.empty())
                result = FieldTraits<FieldT>::encode(field);
            else
                result = get_field_value(field, tail);
        } else if constexpr (FieldTraits<FieldT>::supported) {
            if (tail.empty())
                result = FieldTraits<FieldT>::encode(field);
        }
    });
    return result;
}

template <typename T>
bool set_field_value(T& object, std::string_view path, const Value& value) {
    if (path.empty())
        return false;
    const auto [head, tail] = split_path(path);
    bool found = false;
    bool ok    = false;
    for_each_field(object, [&](std::string_view name, auto& field) {
        if (found || name != head)
            return;
        using FieldT = std::remove_cvref_t<decltype(field)>;
        if constexpr (ReflectedObject<FieldT>) {
            found = true;
            if (tail.empty())
                ok = FieldTraits<FieldT>::decode(value, field);
            else
                ok = set_field_value(field, tail, value);
        } else if constexpr (FieldTraits<FieldT>::supported) {
            if (!tail.empty())
                return;
            found = true;
            ok    = FieldTraits<FieldT>::decode(value, field);
        }
    });
    return found && ok;
}

} // namespace rmcs_executor::detail

namespace rmcs_executor {

template <typename T>
constexpr std::size_t field_count() {
    return detail::StructCounter::count<std::remove_cvref_t<T>>();
}

template <typename T>
constexpr auto field_names() {
    return detail::field_names<T>();
}

template <typename T, typename Fn>
void for_each_field(T& object, Fn&& fn) {
    detail::for_each_field(object, std::forward<Fn>(fn));
}

template <typename T>
std::optional<detail::Value> get_field_value(const T& object, std::string_view path) {
    return detail::get_field_value(object, path);
}

template <typename T>
bool set_field_value(T& object, std::string_view path, const detail::Value& value) {
    return detail::set_field_value(object, path, value);
}

} // namespace rmcs_executor
