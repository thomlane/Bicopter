#pragma once

class PID
{
    const double kP;
    const double kI;
    const double kD;
    const double min;
    const double max;

    double integral = 0.0;
    double last_tick_value = 0.0;

    bool first_tick = true;

    double Proportional (double error) const;
    double Integral (double error, double deltaTime);
    double Derivative (double value, double deltaTime);
public:
    PID(double kP, double kI, double kD, double min, double max) : kP(kP), kI(kI), kD(kD), min(min), max(max) {}
    double UpdatePID (double target, double current, double deltaTime, double feedforward = 0.0);
    inline void Reset() { integral = 0.0; last_tick_value = 0.0; first_tick = true; }
};
