#pragma once
#include <entt/entt.hpp>
#include <raylib.h>
#include "BicopterStructs.hpp"

constexpr Vector3 up_dir = Vector3{ 0.0, 1.0, 0.0 };
constexpr Vector3 right_dir = Vector3{ 1.0, 0.0, 0.0 };
constexpr Vector3 forward_dir = Vector3{ 0.0, 0.0, -1.0 };

void UpdatePhysics(entt::registry& registry);

inline Vector3 ComputeBicopterInertia(const BicopterUserConfig& userConfig)
{
    auto square = [] (double val) constexpr { return val * val; };
    double one_twelfth = 1.0 / 12.0;
    double inertia_x = one_twelfth * userConfig.bicopter_body_mass_kg * (square(userConfig.bicopter_height_m) + square(userConfig.bicopter_length_m));
    double rotor_moment = (userConfig.left_rotor_weight_kg * square(userConfig.left_rotor_radius_m)) + (userConfig.right_rotor_weight_kg * square(userConfig.right_rotor_radius_m));
    double inertia_y = one_twelfth * userConfig.bicopter_body_mass_kg * (square(userConfig.bicopter_width_m) + square(userConfig.bicopter_length_m)) + rotor_moment;
    double inertia_z = one_twelfth * userConfig.bicopter_body_mass_kg * (square(userConfig.bicopter_width_m) + square(userConfig.bicopter_height_m)) + rotor_moment;
    return Vector3 { static_cast<float>(inertia_x), static_cast<float>(inertia_y), static_cast<float>(inertia_z) };
}