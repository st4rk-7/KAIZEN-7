#include "MotorController.h"
#include <Arduino.h>

MotorController::MotorController() {}

void MotorController::begin() {
    pinMode(ENA_PIN, OUTPUT);
    pinMode(IN1_PIN, OUTPUT);
    pinMode(IN2_PIN, OUTPUT);
    pinMode(IN3_PIN, OUTPUT);
    pinMode(IN4_PIN, OUTPUT);
    pinMode(ENB_PIN, OUTPUT);
}

void MotorController::setSpeed(int speed) {
    int constrainedSpeed = constrain(speed, -255, 255);
    bool isForward = constrainedSpeed > 0;

    // IMPORTANT: Verify motor direction. You may need to swap the HIGH/LOW pairs here
    // based on your physical robot's behavior.
    digitalWrite(IN1_PIN, isForward ? HIGH : LOW);
    digitalWrite(IN2_PIN, isForward ? LOW : HIGH);
    
    digitalWrite(IN3_PIN, isForward ? HIGH : LOW);
    digitalWrite(IN4_PIN, isForward ? LOW : HIGH);
    
    analogWrite(ENA_PIN, abs(constrainedSpeed));
    analogWrite(ENB_PIN, abs(constrainedSpeed));
}