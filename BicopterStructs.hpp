#pragma once
#include "raylib.h"
#include <chrono>

constexpr Vector3 up_dir = Vector3{ 0.0, 1.0, 0.0 };
constexpr Vector3 right_dir = Vector3{ 1.0, 0.0, 0.0 };
constexpr Vector3 forward_dir = Vector3{ 0.0, 0.0, -1.0 };

using timepoint = std::chrono::steady_clock::time_point;
struct FrameTime
{
    const timepoint startTime;
    double physicsDeltaTime = 0.0;
    double renderDeltaTime = 0.0;
    double physicsTimeAccumulator = 0.0;

    double interpolationAlpha = 0.0;
};

struct Rotor
{
    double tilt_rad = 0.0;
    double throttle = 0.0;
};

struct BicopterUserConfig
{
    const float rotor_max_tilt_deg = 30;
    const float rotor_tilt_rate_dps = 120;
    const float time_to_95 = .6;
    const float max_thrust_N = 2000;

    const Vector3 gravity_mps = {0.0f,-9.8f,0.0f};
    const float bicopter_body_mass_kg = 140;
    const float bicopter_length_m = 1.5;
    const float bicopter_width_m = 0.8;
    const float bicopter_height_m = 1.2;
    const float left_rotor_radius_m = 5;
    const float right_rotor_radius_m = 5;
    const float left_rotor_weight_kg = 30;
    const float right_rotor_weight_kg = 30;

    const Vector3 starting_position = { 0.0f, 1.5f, 0.0f };
    const Vector3 starting_linear_velocity = { 0.0, 0.0, 0.0 };

    const Vector3 starting_angular_velocity = { 0.0, 0.0, 0.0 };
    
    const float starting_yaw_deg   = 0.0f;
    const float starting_pitch_deg = 0.0f;
    const float starting_roll_deg  = 0.0f;

    const Rotor starting_left_rotor = { .tilt_rad {0.0}, .throttle {0.0}};
    const Rotor starting_right_rotor = { .tilt_rad {0.0}, .throttle {0.0}};
};

struct BicopterPhysics
{
    const Vector3 gravity_mps;
    const float bicopter_mass_kg;
    const Vector3 inertia_kgm2;
};

struct BicopterConfig
{
    const float rotor_max_tilt_rad;
    const float rotor_tilt_rate_rps;
    const float motor_tau;
    const float max_thrust_N;

    const float bicopter_length_m;
    const float bicopter_width_m;
    const float bicopter_height_m;
    const float left_rotor_radius_m;
    const float right_rotor_radius_m;
};

struct BicopterInput
{
    Rotor right_rotor_input;
    Rotor left_rotor_input;
};

struct BicopterState
{
    Vector3 position { 0.0f, 1.5f, 0.0f };
    Vector3 linear_velocity { 0.0, 0.0, 0.0 };
    Quaternion orientation;
    Vector3 angular_velocity { 0.0, 0.0, 0.0 };
    Rotor left_rotor;
    Rotor right_rotor;
};

struct PreviousBicopterState : BicopterState {};