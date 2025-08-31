#ifndef MOTOR_CONTROLLER_H
#define MOTOR_CONTROLLER_H

#include "Config.h" // Includes our pin definitions

class MotorController {
public:
    MotorController();
    void begin();
    void setSpeed(int speed);

private:
    // No member variables needed for this simple version
};

#endif // MOTOR_CONTROLLER_H