#pragma once
#include <raylib.h>
#include <raymath.h>
#include <concepts>
#include "BicopterStructs.hpp"

class Integrator
{
protected:
    Integrator() = default;
    struct Derivative
    {
        Vector3 linear_velocity;
        Vector3 acceleration;
        Quaternion angular_velocity;
        Vector3 angular_acceleration;
    };

    static Quaternion ComputeOrientationDerivative(const Quaternion& q, const Vector3& omega);

    static Vector3 ComputeLinearAcceleration (const BicopterPhysics& physics, const BicopterState& state, const BicopterConfig& config);

    static Vector3 ComputeAngularAcceleration(const BicopterPhysics &physics, const BicopterState &state, const BicopterConfig &config);

    static Derivative EvaluateDerivative (const BicopterPhysics& physics, const BicopterState& state, const BicopterConfig& config);

    static BicopterState AdvanceState (const BicopterState& current_state, const Derivative& derivative, const double& deltaTime);
};

// Enforces that T inherits from Integrator AND defines the static ComputeNextState method
template <typename T>
concept IntegratorType = std::derived_from<T, Integrator> && requires(
    double dt,
    const BicopterPhysics& physics,
    const BicopterState& state,
    const BicopterConfig& config)
{
    { T::ComputeNextState(dt, physics, state, config) } -> std::same_as<BicopterState>;
};
