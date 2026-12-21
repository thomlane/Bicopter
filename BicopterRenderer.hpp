#pragma once

#include "raylib.h"
#include "rlgl.h"
#include <cmath>

struct BicopterCamera
{
    Camera camera = {
        .position   = { 5.0f, 10.0f, 5.0f },
        .target     = { 0.0f, 1.5f, 0.0f },
        .up         = { 0.0f, 1.0f, 0.0f },
        .fovy       = 45.0f,
        .projection = CAMERA_PERSPECTIVE,
    };
};

struct HudTrackTag {};

class BicopterRenderer {
public:
    void drawScene(const entt::registry& registry) const {
        // Grab the first entity with a BicopterCamera component
        auto camView = registry.view<const BicopterCamera>();
        if (camView.empty()) return;

        const auto& activeCam = camView.get<const BicopterCamera>(camView.front()).camera;

        BeginDrawing();
        ClearBackground(RAYWHITE);

        BeginMode3D(activeCam);
            DrawGrid(20, 1.0f);

            // Render every entity that has a BicopterState component
            auto craftView = registry.view<const BicopterState>();
            for (auto entity : craftView) {
                const auto& state = craftView.get<const BicopterState>(entity);
                drawCraft(state);
            }
        EndMode3D();

        // Draw HUD for the player-controlled bicopter (or the first bicopter found)
        auto hudView = registry.view<const BicopterState, const HudTrackTag>();
        if (auto hudEntity = hudView.front(); hudEntity != entt::null) {
            drawHud(hudView.get<const BicopterState>(hudEntity));
        } else if (auto fallbackEntity = craftView.front(); fallbackEntity != entt::null) {
            drawHud(craftView.get<const BicopterState>(fallbackEntity));
        }

        EndDrawing();
    }

private:
    void drawCraft(const BicopterState& state) const {
        rlPushMatrix();
            rlTranslatef(state.position.x, state.position.y, state.position.z);
            Vector3 eulerRad = QuaternionToEuler(state.orientation);

            float roll_rad  = eulerRad.x;
            float pitch_rad = eulerRad.y;
            float yaw_rad   = eulerRad.z;
            // Apply craft attitude in Yaw -> Pitch -> Roll order (Y-up coordinate system)
            rlRotatef(yaw_rad   * RAD2DEG, 0.0f, 1.0f, 0.0f);
            rlRotatef(pitch_rad * RAD2DEG, 1.0f, 0.0f, 0.0f);
            rlRotatef(roll_rad  * RAD2DEG, 0.0f, 0.0f, 1.0f);

            // Chassis cube + forward nose indicator
            DrawCube({ 0.0f, 0.0f, 0.0f }, 1.0f, 0.3f, 0.4f, DARKGRAY);
            DrawCubeWires({ 0.0f, 0.0f, 0.0f }, 1.0f, 0.3f, 0.4f, BLACK);
            DrawLine3D({ 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.6f }, GREEN); // Forward (+Z)

            // Left & right rotor assemblies
            drawRotor({ -0.8f, 0.1f, 0.0f }, state.left_rotor.tilt_rad,  state.left_rotor.throttle,  BLUE);
            drawRotor({  0.8f, 0.1f, 0.0f }, state.right_rotor.tilt_rad, state.right_rotor.throttle, RED);
        rlPopMatrix();
    }

    void drawRotor(Vector3 offset, float tiltRad, float throttle, Color color) const {
        rlPushMatrix();
            rlTranslatef(offset.x, offset.y, offset.z);
            rlRotatef(tiltRad * RAD2DEG, 1.0f, 0.0f, 0.0f);

            // Rotor disc
            DrawCylinder({ 0.0f, 0.0f, 0.0f }, 0.45f, 0.45f, 0.02f, 24, color);

            // Thrust vector arrow proportional to throttle
            float arrowLen = 0.2f + throttle * 1.2f;
            DrawLine3D({ 0.0f, 0.0f, 0.0f }, { 0.0f, arrowLen, 0.0f }, ORANGE);
        rlPopMatrix();
    }

    void drawHud(const BicopterState& state) const {
        DrawText(TextFormat("Alt: %.2f m", state.position.y), 20, 20, 20, DARKGRAY);
        DrawText(TextFormat("Tilt L/R: %.1f / %.1f deg",
                 state.left_rotor.tilt_rad * RAD2DEG, state.right_rotor.tilt_rad * RAD2DEG), 20, 45, 20, DARKGRAY);
        DrawText(TextFormat("Throttle L/R: %.0f%% / %.0f%%",
                 state.left_rotor.throttle * 100.0f, state.right_rotor.throttle * 100.0f), 20, 70, 20, DARKGRAY);
    }
};
