#ifndef MOTOR_CONTROLLER_H
#define MOTOR_CONTROLLER_H

#include "config.h"

class MotorController {
public:
    MotorController();

    // Configure all motor pins as outputs and stop both motors.
    void begin();

    // Drive both motors with independent speeds.
    // Positive = forward, negative = reverse.
    // Speed is constrained to [MIN_ABSOLUTE_SPEED, 255].
    void rotateMotor(int speed1, int speed2);
};

#endif // MOTOR_CONTROLLER_H