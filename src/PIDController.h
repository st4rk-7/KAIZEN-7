#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <PID_v1.h>
#include "config.h"

class PIDController {
public:
    PIDController();

    // Initialize PID output limits, sample time, and mode.
    void begin();

    // Run both PID computations with the latest sensor values.
    // After calling this, use getMotorSpeed1() and getMotorSpeed2().
    void compute(double pitchAngle, double yawRate);

    // Get the computed motor speeds (differential drive).
    // Motor1 = pitchOutput + yawOutput
    // Motor2 = pitchOutput - yawOutput
    int getMotorSpeed1() const;
    int getMotorSpeed2() const;

private:
    // Pitch PID (balance control)
    double pitchInput;
    double pitchOutput;
    double pitchSetpoint;
    PID pitchPID;

    // Yaw PID (straight-line control)
    double yawInput;
    double yawOutput;
    double yawSetpoint;
    PID yawPID;
};

#endif // PID_CONTROLLER_H