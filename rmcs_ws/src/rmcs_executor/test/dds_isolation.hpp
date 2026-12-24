// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <cstdlib>
#include <optional>
#include <string>
#include <unistd.h>

#include <gtest/gtest.h>

class DdsIsolation : public ::testing::Environment {
public:
    void SetUp() override {
        domain_    = std::to_string(static_cast<long>(::getpid()) % 200L + 1L);
        localhost_ = "1";

        previous_domain_    = copy_env("ROS_DOMAIN_ID");
        previous_localhost_ = copy_env("ROS_LOCALHOST_ONLY");

        ::setenv("ROS_DOMAIN_ID", domain_.c_str(), 1);
        ::setenv("ROS_LOCALHOST_ONLY", localhost_.c_str(), 1);
    }

    void TearDown() override {
        restore("ROS_DOMAIN_ID", previous_domain_);
        restore("ROS_LOCALHOST_ONLY", previous_localhost_);
    }

private:
    static std::optional<std::string> copy_env(const char* name) {
        const char* value = ::getenv(name);
        if (value == nullptr)
            return std::nullopt;
        return std::string{value};
    }

    static void restore(const char* name, const std::optional<std::string>& previous) {
        if (previous)
            ::setenv(name, previous->c_str(), 1);
        else
            ::unsetenv(name);
    }

    std::string domain_;
    std::string localhost_;
    std::optional<std::string> previous_domain_;
    std::optional<std::string> previous_localhost_;
};
