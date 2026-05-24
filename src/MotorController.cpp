#include "MotorController.h"
#include <Arduino.h>

MotorController::MotorController() {}

void MotorController::begin() {
    pinMode(ENABLE_MOTOR1, OUTPUT);
    pinMode(MOTOR1_PIN1, OUTPUT);
    pinMode(MOTOR1_PIN2, OUTPUT);

    pinMode(MOTOR2_PIN1, OUTPUT);
    pinMode(MOTOR2_PIN2, OUTPUT);
    pinMode(ENABLE_MOTOR2, OUTPUT);

    // Start with motors stopped
    rotateMotor(0, 0);
}

void MotorController::rotateMotor(int speed1, int speed2) {
    // Motor 1 direction
    if (speed1 < 0) {
        digitalWrite(MOTOR1_PIN1, LOW);
        digitalWrite(MOTOR1_PIN2, HIGH);
    } else {
        digitalWrite(MOTOR1_PIN1, HIGH);
        digitalWrite(MOTOR1_PIN2, LOW);
    }

    // Motor 2 direction
    if (speed2 < 0) {
        digitalWrite(MOTOR2_PIN1, LOW);
        digitalWrite(MOTOR2_PIN2, HIGH);
    } else {
        digitalWrite(MOTOR2_PIN1, HIGH);
        digitalWrite(MOTOR2_PIN2, LOW);
    }

    // Apply absolute speed with minimum threshold and constrain to [0, 255]
    speed1 = abs(speed1) + MIN_ABSOLUTE_SPEED;
    speed2 = abs(speed2) + MIN_ABSOLUTE_SPEED;

    speed1 = constrain(speed1, MIN_ABSOLUTE_SPEED, 255);
    speed2 = constrain(speed2, MIN_ABSOLUTE_SPEED, 255);

    analogWrite(ENABLE_MOTOR1, speed1);
    analogWrite(ENABLE_MOTOR2, speed2);
}