#pragma once

#include <raylib.h>
#include <rlgl.h>
#include <cmath>
#include<entt/entt.hpp>
#include <raymath.h>
#include "BicopterStructs.hpp"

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
        
        const double alpha = registry.ctx().get<FrameTime>().interpolationAlpha;
        auto craftView = registry.view<const BicopterState, const PreviousBicopterState>();
        for (auto [entity, current, previous] : craftView.each()) {
            drawCraft(InterpolateState(previous, current, alpha));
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
    static Rotor LerpRotor(const Rotor& from, const Rotor& to, double alpha)
    {
        return { .tilt_rad = from.tilt_rad + (to.tilt_rad - from.tilt_rad) * alpha,
                .throttle = from.throttle + (to.throttle - from.throttle) * alpha };
    }
    
    static BicopterState InterpolateState(const BicopterState& previous, const BicopterState& current, double alpha)
    {
        BicopterState blended = current;
        blended.position    = Vector3Lerp(previous.position, current.position, alpha);
        blended.orientation = QuaternionSlerp(previous.orientation, current.orientation, alpha);
        blended.left_rotor  = LerpRotor(previous.left_rotor, current.left_rotor, alpha);
        blended.right_rotor = LerpRotor(previous.right_rotor, current.right_rotor, alpha);
        return blended;
    }

    void drawCraft(const BicopterState& state) const {
        rlPushMatrix();
            rlTranslatef(state.position.x, state.position.y, state.position.z);
            Matrix rotation = QuaternionToMatrix(state.orientation);
            rlMultMatrixf(MatrixToFloat(rotation));

            // Chassis cube + forward nose indicator
            DrawCube({ 0.0f, 0.0f, 0.0f }, 1.0f, 0.3f, 0.4f, DARKGRAY);
            DrawCubeWires({ 0.0f, 0.0f, 0.0f }, 1.0f, 0.3f, 0.4f, BLACK);
            DrawLine3D({ 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, -0.6f }, GREEN); // Forward (-Z)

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
        DrawText(TextFormat("Yaw: %.1f deg", QuaternionToEuler(state.orientation).y * RAD2DEG), 20, 95, 20, DARKGRAY);
        DrawText(TextFormat("Pitch: %.1f deg", QuaternionToEuler(state.orientation).x * RAD2DEG), 20, 120, 20, DARKGRAY);
        DrawText(TextFormat("Roll: %.1f deg", QuaternionToEuler(state.orientation).z * RAD2DEG), 20, 145, 20, DARKGRAY);
        DrawText(TextFormat("Position: (%.2f, %.2f, %.2f)", state.position.x, state.position.y, state.position.z), 20, 170, 20, DARKGRAY);
        DrawText(TextFormat("Velocity: (%.2f, %.2f, %.2f)", state.linear_velocity.x, state.linear_velocity.y, state.linear_velocity.z), 20, 220, 20, DARKGRAY);
        DrawText(TextFormat("FPS: %d", GetFPS()), 20, 195, 20, DARKGRAY);
    }
};
