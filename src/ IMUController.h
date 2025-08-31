#ifndef IMU_CONTROLLER_H
#define IMU_CONTROLLER_H

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

class IMUController {
public:
    // Constructor: This is called when we create an IMUController object.
    IMUController();

    // Initializes the sensor and returns true on success, false on failure.
    bool begin();

    // The main update function. Must be called repeatedly in the main loop.
    void update();

    // Public method to get the current stable angle.
    float getAngle() const;

private:
    Adafruit_MPU6050 mpu;
    float currentAngle;
    unsigned long previousTimeMicros;

    void initializeAngle();
};

#endif // IMU_CONTROLLER_H