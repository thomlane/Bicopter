#pragma once
#include <entt/entt.hpp>
#include <raylib.h>
#include "BicopterStructs.hpp"
#include "Integrator.hpp"

template<std::derived_from<Integrator> Integrator>
inline void UpdatePhysics(entt::registry& registry)
{
    const double& deltaTime = registry.ctx().get<FrameTime>().physicsDeltaTime;
    const double halfDeltaTime = deltaTime * 0.5;
    auto view = registry.view<BicopterPhysics, BicopterState, BicopterConfig>();
    for (auto [entity, physics, state, config] : view.each())
    {
        state = Integrator::ComputeNextState(deltaTime, physics, state, config);
    }
}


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