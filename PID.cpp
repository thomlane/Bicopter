#include "PID.hpp"
#include <algorithm>

inline double PID::Proportional(double error) const
{
    return error * kP;
}

double PID::Integral(double error, double  deltaTime)
{
    integral += error * deltaTime;
    return integral * kI;
}

double PID::Derivative(double value, double  deltaTime)
{
    if (first_tick)
    {
        last_tick_value = value;
        first_tick = false;
        return 0.0;
    }
    double d = -kD * (value - last_tick_value) / deltaTime;
    last_tick_value = value;
    return d;
}

double PID::UpdatePID(double target, double current, double deltaTime, double feedforward = 0.0)
{
    double error = target - current;
    return std::clamp(feedforward + Proportional(error) + Integral(error, deltaTime) + Derivative(current, deltaTime), min, max);
}
