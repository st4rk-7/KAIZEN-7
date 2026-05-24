#include "PIDController.h"

PIDController::PIDController()
    : pitchInput(0), pitchOutput(0),
      pitchSetpoint(SETPOINT_PITCH_ANGLE_OFFSET),
      pitchPID(&pitchInput, &pitchOutput, &pitchSetpoint,
               PID_PITCH_KP, PID_PITCH_KI, PID_PITCH_KD, DIRECT),
      yawInput(0), yawOutput(0), yawSetpoint(0),
      yawPID(&yawInput, &yawOutput, &yawSetpoint,
             PID_YAW_KP, PID_YAW_KI, PID_YAW_KD, DIRECT)
{
}

void PIDController::begin() {
    pitchPID.SetOutputLimits(PID_MIN_LIMIT, PID_MAX_LIMIT);
    pitchPID.SetMode(AUTOMATIC);
    pitchPID.SetSampleTime(PID_SAMPLE_TIME_IN_MILLI);

    yawPID.SetOutputLimits(PID_MIN_LIMIT, PID_MAX_LIMIT);
    yawPID.SetMode(AUTOMATIC);
    yawPID.SetSampleTime(PID_SAMPLE_TIME_IN_MILLI);
}

void PIDController::compute(double pitchAngle, double yawRate) {
    pitchInput = pitchAngle;
    yawInput   = yawRate;

    pitchPID.Compute(true);
    yawPID.Compute(true);
}

int PIDController::getMotorSpeed1() const {
    return static_cast<int>(pitchOutput + yawOutput);
}

int PIDController::getMotorSpeed2() const {
    return static_cast<int>(pitchOutput - yawOutput);
}