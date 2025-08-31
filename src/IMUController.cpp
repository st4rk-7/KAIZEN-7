#include "IMUController.h"

IMUController::IMUController() : currentAngle(0.0), previousTimeMicros(0) {
    // Constructor body is empty, initialization is done in the initializer list.
}

bool IMUController::begin() {
    if (!mpu.begin()) {
        return false; // Failed to initialize
    }
    // Initialize the angle once to prevent a jump at the start.
    initializeAngle();
    previousTimeMicros = micros();
    return true; // Success
}

void IMUController::initializeAngle() {
    sensors_event_t a_init, g_init, temp_init;
    mpu.getEvent(&a_init, &g_init, &temp_init);
    currentAngle = atan2(a_init.acceleration.x, a_init.acceleration.z) * RAD_TO_DEG;
}

void IMUController::update() {
    unsigned long currentTimeMicros = micros();
    double dt = (currentTimeMicros - previousTimeMicros) / 1000000.0;
    previousTimeMicros = currentTimeMicros;

    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    // Calculate the angle from the accelerometer.
    double accel_angle = atan2(a.acceleration.x, a.acceleration.z) * RAD_TO_DEG;

    // Get the rate of rotation from the gyroscope.
    double gyro_rate = g.gyro.y;

    // Apply the Complementary Filter.
    currentAngle = 0.98 * (currentAngle + gyro_rate * dt) + 0.02 * accel_angle;
}

float IMUController::getAngle() const {
    return currentAngle;
}