#include "BicopterDriver.hpp"
#include <algorithm>
#include <cmath>
#include <raymath.h>
#include <entt/entt.hpp>

#include "PID.hpp"

void BicopterDriver::UpdateDriver(entt::registry& registry, const BicopterInput& input)
{
    const double& deltaTime = registry.ctx().get<FrameTime>().physicsDeltaTime;
    auto view = registry.view<BicopterConfig, BicopterState>();
    for (auto [entity, config, state] : view.each())
    {
        double k = config.max_thrust_N / 
        PID pid (0.2, )
        // Update Left Rotor
        auto& left_rotor = state.left_rotor;
        UpdateRotor(deltaTime, state.left_rotor, input.left_rotor_input, config);
        // Update Right Rotor
        auto& right_rotor = state.right_rotor;
        UpdateRotor(deltaTime, state.right_rotor, input.right_rotor_input, config);
    }
}

void BicopterDriver::UpdateRotor(const double &deltaTime, Rotor &rotorState, const Rotor &rotorInput, const BicopterConfig& config)
{
    // --- 1. Linear Slew-Rate Tilt ---
    double max_tilt_rad = static_cast<double>(config.rotor_max_tilt_rad);
    double target_tilt = std::clamp(rotorInput.tilt_rad, -max_tilt_rad, max_tilt_rad);
    double rotor_tilt_diff = target_tilt - rotorState.tilt_rad;
    if (std::abs(rotor_tilt_diff) > EPSILON)
    {
        double tilt_this_tick_rad = config.rotor_tilt_rate_rps * deltaTime;
        rotorState.tilt_rad += std::clamp(rotor_tilt_diff, -tilt_this_tick_rad, tilt_this_tick_rad);
    }
    else
    {
        rotorState.tilt_rad = target_tilt;
    }

    // --- 2. Exponential Motor Lag ---
    double target_throttle = std::clamp(rotorInput.throttle, -1.0, 1.0);
    double rotor_throttle_diff = target_throttle - rotorState.throttle;
    if (std::abs(rotor_throttle_diff) > EPSILON)
    {
        double alpha = 1.0 - std::exp(-deltaTime / config.motor_tau);
        rotorState.throttle += rotor_throttle_diff * alpha;
    }
    else
    {
        rotorState.throttle = target_throttle;
    }
}
