//#define PRINT_DEBUG_BUILD  // Uncomment to print MPU data on serial monitor

#include <Arduino.h>
#include "IMUController.h"
#include "MotorController.h"
#include "PIDController.h"
#include "config.h"

// Create the global controller objects
IMUController imu;
MotorController motors;
PIDController pid;

void setup() {
    Serial.begin(115200);

    // Initialize motors first (so they're stopped during MPU boot)
    motors.begin();

    // Initialize MPU6050 with DMP
    if (!imu.begin()) {
        Serial.println("FATAL: MPU6050 DMP initialization failed.");
        while (1); // Halt execution
    }

    // Initialize dual PID controllers
    pid.begin();

    Serial.println("System Initialized. Engaging balance protocol.");
}

void loop() {
    // Read the latest DMP packet from the FIFO
    if (imu.update()) {
        // Feed sensor data into the dual PID controllers
        pid.compute(imu.getPitchAngle(), imu.getYawRate());

        // Command motors with differential drive output
        motors.rotateMotor(pid.getMotorSpeed1(), pid.getMotorSpeed2());

        #ifdef PRINT_DEBUG_BUILD
            Serial.println("Pitch angle:");
            Serial.println(imu.getPitchAngle());
            Serial.println("Pitch PID output (motor1):");
            Serial.println(pid.getMotorSpeed1());
            Serial.println("Yaw rate:");
            Serial.println(imu.getYawRate());
            delay(500);
        #endif
    }
}