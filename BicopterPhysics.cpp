// #include <entt/entt.hpp>
#include "BicopterPhysics.hpp"
#include "BicopterStructs.hpp"
#include "raylib.h"
#include "raymath.h"


namespace 
{
    struct Derivative
    {
        Vector3 linear_velocity;
        Vector3 acceleration;
        Quaternion angular_velocity;
        Vector3 angular_acceleration;
    };

    Quaternion ComputeOrientationDerivative(const Quaternion& q, const Vector3& omega)
    {
        Quaternion omega_quat = { omega.x, omega.y, omega.z, 0.0 };
        Quaternion q_dot = QuaternionMultiply(q, omega_quat);
        return q_dot * 0.5;
    }

    
    Vector3 ComputeLinearAcceleration (const BicopterPhysics& physics, const BicopterState& state, const BicopterConfig& config)
    {
        Vector3 total_force_N {0.0};
        Vector3 bicopter_up_dir = Vector3RotateByQuaternion(up_dir, state.orientation);
        Vector3 bicopter_right_dir = Vector3RotateByQuaternion(right_dir, state.orientation);
        
        double right_rotor_force_N = state.right_rotor.throttle * config.max_thrust_N;
        Vector3 right_rotor_direction = Vector3RotateByAxisAngle (
            bicopter_up_dir,
            bicopter_right_dir,
            static_cast<float>(state.right_rotor.tilt_rad)
        );
        total_force_N += right_rotor_direction * static_cast<float>(right_rotor_force_N);
        
        double left_rotor_force_N = state.left_rotor.throttle * config.max_thrust_N;
        Vector3 left_rotor_direction = Vector3RotateByAxisAngle(
            bicopter_up_dir,
            bicopter_right_dir,
            static_cast<float>(state.left_rotor.tilt_rad)
        );
        total_force_N += left_rotor_direction * static_cast<float>(left_rotor_force_N);
        Vector3 thrust_accel_mps2 = Vector3Scale(total_force_N, 1.0f / physics.bicopter_mass_kg);
        
        return Vector3Add(thrust_accel_mps2, physics.gravity_mps);
    }
    
    Vector3 ComputeAngularAcceleration(const BicopterPhysics &physics, const BicopterState &state, const BicopterConfig &config)
    {
        // 1. Local thrust vectors
        float right_rotor_force_N = static_cast<float>(state.right_rotor.throttle) * config.max_thrust_N;
        Vector3 right_dir_local = Vector3RotateByAxisAngle(up_dir, right_dir, static_cast<float>(state.right_rotor.tilt_rad));
        Vector3 right_force_local = Vector3Scale(right_dir_local, right_rotor_force_N);
        
        float left_rotor_force_N = static_cast<float>(state.left_rotor.throttle) * config.max_thrust_N;
        Vector3 left_dir_local = Vector3RotateByAxisAngle(up_dir, -1 * right_dir, static_cast<float>(state.left_rotor.tilt_rad));
        Vector3 left_force_local = Vector3Scale(left_dir_local, left_rotor_force_N);
        
        // 2. Lever arms from Center of Mass (left is -X, right is +X)
        Vector3 r_right = right_dir * config.right_rotor_radius_m;
        Vector3 r_left = (-1 * right_dir) * config.left_rotor_radius_m;
        
        // 3. Net local torque: tau = (r_L x F_L) + (r_R x F_R)
        Vector3 torque_local = Vector3Add(
            Vector3CrossProduct(r_left, left_force_local),
            Vector3CrossProduct(r_right, right_force_local)
        );
        
        // 4. Euler's rotation equation: alpha = (tau - omega x (I * omega)) / I
        Vector3 I = physics.inertia_kgm2;
        Vector3 omega = state.angular_velocity;
        Vector3 I_omega = { I.x * omega.x, I.y * omega.y, I.z * omega.z };
        Vector3 gyroscopic = Vector3CrossProduct(omega, I_omega);
        Vector3 net_torque = Vector3Subtract(torque_local, gyroscopic);
        
        return {
            net_torque.x / I.x,
            net_torque.y / I.y,
            net_torque.z / I.z
        };
    }
    
    Derivative EvaluateDerivative (const BicopterPhysics& physics, const BicopterState& state, const BicopterConfig& config)
    {
        Derivative derivative;
        derivative.linear_velocity = state.linear_velocity;
        derivative.acceleration = ComputeLinearAcceleration(physics, state, config);
        derivative.angular_velocity = ComputeOrientationDerivative(state.orientation, state.angular_velocity);
        derivative.angular_acceleration = ComputeAngularAcceleration(physics, state, config);
        return derivative;
    }
    
    BicopterState AdvanceState (const BicopterState& current_state, const Derivative& derivative, const double& deltaTime)
    {
        BicopterState next_state = current_state;
        next_state.position = Vector3Add(current_state.position, Vector3Scale(derivative.linear_velocity, deltaTime));
        next_state.linear_velocity = Vector3Add(current_state.linear_velocity, Vector3Scale(derivative.acceleration, deltaTime));
        
        Quaternion next_orientation =  current_state.orientation + (derivative.angular_velocity * deltaTime);
        next_state.orientation = QuaternionNormalize(next_orientation);
        
        next_state.angular_velocity = Vector3Add(current_state.angular_velocity, Vector3Scale(derivative.angular_acceleration, deltaTime));
        return next_state;
    }
}

void UpdatePhysics(entt::registry& registry)
{
    const double& deltaTime = registry.ctx().get<FrameTime>().physicsDeltaTime;
    const double halfDeltaTime = deltaTime * 0.5;
    auto view = registry.view<BicopterPhysics, BicopterState, BicopterConfig>();
    for (auto [entity, physics, state, config] : view.each())
    {
        // 1. Find the slopes at t0
        Derivative k1 = EvaluateDerivative(physics, state, config);

        // 2. Advance state to midpoint
        BicopterState mid_point_state = AdvanceState(state, k1, halfDeltaTime);

        // 3. Find the slopes at the midpoint (t0 + 0.5 * dt)
        Derivative k2 = EvaluateDerivative(physics, mid_point_state, config);

        // 4. Calculate whole step from t0 to t1 using midpoint
        state = AdvanceState(state, k2, deltaTime);
    }
}
