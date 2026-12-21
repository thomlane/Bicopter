#include <chrono>
#include <entt/entt.hpp>
#include <raylib.h>
#include "raymath.h"
#include "BicopterStructs.hpp"
#include "BicopterRenderer.hpp"
#include "BicopterDriver.hpp"
#include "BicopterPhysics.hpp"

void InitializeBicopter (entt::registry& registry, entt::entity& bicopter, const BicopterUserConfig& userConfig = {})
{
    BicopterConfig config
    {
        .rotor_max_tilt_rad = userConfig.rotor_max_tilt_deg * DEG2RAD,
        .rotor_tilt_rate_rps = userConfig.rotor_tilt_rate_dps * DEG2RAD,
        .motor_tau = userConfig.time_to_95 / 3.0f,
        .max_thrust_N = userConfig.max_thrust_N,

        .bicopter_length_m = userConfig.bicopter_length_m,
        .bicopter_width_m = userConfig.bicopter_width_m,
        .bicopter_height_m = userConfig.bicopter_height_m,
        .left_rotor_radius_m = userConfig.left_rotor_radius_m,
        .right_rotor_radius_m = userConfig.right_rotor_radius_m,
    };

    BicopterPhysics physics
    {
        .gravity_mps = userConfig.gravity_mps,
        .bicopter_mass_kg = userConfig.bicopter_body_mass_kg + userConfig.left_rotor_weight_kg + userConfig.right_rotor_weight_kg,
        .inertia_kgm2 = ComputeBicopterInertia(userConfig)
    };

    BicopterState state
    {
        .position = userConfig.starting_position,
        .linear_velocity = userConfig.starting_linear_velocity,
        .orientation = QuaternionFromEuler(userConfig.starting_pitch_deg * DEG2RAD, userConfig.starting_yaw_deg * DEG2RAD, userConfig.starting_roll_deg * DEG2RAD),

        .left_rotor = userConfig.starting_left_rotor,
        .right_rotor = userConfig.starting_right_rotor
    };

    registry.emplace<BicopterConfig>(bicopter, config);
    registry.emplace<BicopterPhysics>(bicopter, physics);
    registry.emplace<BicopterState>(bicopter, state);
}

int main() {
    InitWindow(1280, 720, "Bicopter Viz");
    SetTargetFPS(60);

    entt::registry registry;
    BicopterRenderer renderer;

    // 1. Create camera entity
    auto camEntity = registry.create();
    registry.emplace<BicopterCamera>(camEntity);

    // 2. Create bicopter entity
    auto bicopter = registry.create();
    registry.emplace<HudTrackTag>(bicopter);
    InitializeBicopter(registry, bicopter);

    // 3. Create system context components
    auto& time = registry.ctx().emplace<FrameTime>();
    const double physicsTick = 0.01;
    time.physicsDeltaTime = physicsTick;
    const auto startTime = std::chrono::steady_clock::now();
    auto lastFrameStartTime = std::chrono::steady_clock::now();
    BicopterInput input = {
        .right_rotor_input = {
            .throttle = .495
        },
        .left_rotor_input = {
            .throttle = .495
        }
    };

    while (!WindowShouldClose()) {
        const auto thisFrameStartTime = std::chrono::steady_clock::now();
        time.renderDeltaTime = std::chrono::duration<double>(thisFrameStartTime - lastFrameStartTime).count();
        if (time.renderDeltaTime > 0.25) {
            time.renderDeltaTime = 0.25;
        }
        
        time.physicsTimeAccumulator += time.renderDeltaTime;

        // Step physics in deterministic 0.01s increments
        while (time.physicsTimeAccumulator >= physicsTick) {
            UpdatePhysics(registry);
            BicopterDriver::UpdateDriver(registry, input);
            time.physicsTimeAccumulator -= physicsTick;
        }

        renderer.drawScene(registry);
    }

    CloseWindow();
    return 0;
}
