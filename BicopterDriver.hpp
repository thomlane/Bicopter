#pragma once
#include <entt/entt.hpp>

#include "BicopterStructs.hpp"

class BicopterDriver
{
    static void UpdateRotor(const double& deltaTime, Rotor& rotorState, const Rotor& rotorInput, const BicopterConfig& config);
public:
    static void UpdateDriver(entt::registry& registry, const BicopterInput& input);
};