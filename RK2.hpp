#pragma once
#include "Integrator.hpp"

class RK2 : public Integrator
{
public:
    static BicopterState ComputeNextState(double deltaTime, const BicopterPhysics& physics,
        const BicopterState& state, const BicopterConfig& config)
    {
        // 1. Find the slopes at t0
        Derivative k1 = EvaluateDerivative(physics, state, config);
    
        // 2. Advance state to midpoint
        BicopterState mid_point_state = AdvanceState(state, k1, deltaTime * 0.5);
    
        // 3. Find the slopes at the midpoint (t0 + 0.5 * dt)
        Derivative k2 = EvaluateDerivative(physics, mid_point_state, config);
    
        // 4. Calculate whole step from t0 to t1 using midpoint
        return AdvanceState(state, k2, deltaTime);
    }
};

static_assert(IntegratorType<RK2>, "RK2 must inherit from Integrator and implement static ComputeNextState");
