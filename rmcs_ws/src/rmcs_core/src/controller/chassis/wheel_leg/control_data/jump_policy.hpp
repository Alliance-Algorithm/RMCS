#pragma once

#include <array>

// Jump policy command & overtravel constants derived from the RL training contract.
// Generation alone does not qualify a model for hardware deployment.
namespace rmcs_core::controller::chassis::wheel_leg::jump_policy {

inline constexpr double kForwardLimit = 2.7000000000000002;
inline constexpr double kYawLimit = 10.471975511965978;
inline constexpr double kHeightMin = 0.23000000000000001;
inline constexpr double kHeightMax = 0.41999999999999998;
inline constexpr double kHeightRate = 0.66666666666666663;
inline constexpr double kLegKp = 80;
inline constexpr double kLegKd = 1.5;
inline constexpr double kOvertravel = 0.20000000000000001;
inline constexpr double kStandingHeight = 0.30499999999999999;
inline constexpr double kCrouchHeight = 0.25;
inline constexpr double kReleaseHeight = 0.39000000000000001;
inline constexpr double kCrouchSeconds = 0.34999999999999998;
inline constexpr double kRequestDuration = 3.7000000000000002;
inline constexpr double kMinimumApex = 0.41999999999999998;
inline constexpr double kMaximumApex = 0.54000000000000004;
inline constexpr double kMovingVxMax = 0.5;
inline constexpr std::array<std::array<double, 2>, 2> kBounds{
    {{-0.14089326779459421, 1.4282761689185115}, {-0.14084732125908495, 1.4283102010168576}}};

} // namespace rmcs_core::controller::chassis::wheel_leg::jump_policy
