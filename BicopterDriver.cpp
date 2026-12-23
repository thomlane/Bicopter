#include "BicopterDriver.hpp"
#include <algorithm>
#include <cmath>
#include <raymath.h>
#include <entt/entt.hpp>

#include "PID.hpp"

void BicopterDriver::UpdateDriver(entt::registry& registry, const BicopterInput& input)
{
    const double& deltaTime = registry.ctx().get<FrameTime>().physicsDeltaTime;
    auto view = registry.view<BicopterConfig, BicopterState, BicopterPhysics>();
    for (auto [entity, config, state, physics] : view.each())
    {
        double kp = 2.0;
        double ki = 0.0;
        double kd = 0.0;
        double target_y_velocity = 0.0;
        PID climb_rate_controller(kp, ki, kd, -1, 1);
        Vector3 local_up = Vector3RotateByQuaternion(up_dir, state.orientation);
        Vector3 local_right = Vector3RotateByQuaternion(right_dir, state.orientation);
        BicopterInput updatedInput = input;
        // -- Feedforward --//
        Vector3 left_thrust_direction = Vector3RotateByAxisAngle(local_up, local_right, static_cast<float>(state.left_rotor.tilt_rad));
        Vector3 right_thrust_direction = Vector3RotateByAxisAngle(local_up, local_right, static_cast<float>(state.right_rotor.tilt_rad));

        double vertical_component = static_cast<double>(left_thrust_direction.y) + static_cast<double>(right_thrust_direction.y); 
        double max_vertical_thrust = std::max(static_cast<double>(config.max_thrust_N) * vertical_component, 1e-6);
        // Use -gravity_mps.y so feedforward throttle is positive [0.0, 1.0]
        double hover_force = -physics.gravity_mps.y * physics.bicopter_mass_kg;
        double feedforward = std::clamp(hover_force / max_vertical_thrust, -1.0, 1.0);
        double throttle = climb_rate_controller.UpdatePID(target_y_velocity, state.linear_velocity.y, deltaTime, feedforward);
        // --- Update Left Rotor --- //
        updatedInput.left_rotor_input.throttle = throttle;
        UpdateRotor(deltaTime, state.left_rotor, updatedInput.left_rotor_input, config);
        // --- Update Right Rotor --- //
        updatedInput.right_rotor_input.throttle = throttle;
        UpdateRotor(deltaTime, state.right_rotor, updatedInput.right_rotor_input, config);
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
