#ifndef CONFIG_H
#define CONFIG_H

// --- HARDWARE PIN DEFINITIONS ---
// Motor Driver Pins
const int ENA_PIN = 9;  // Left Motor Speed (PWM)
const int IN1_PIN = 8;  // Left Motor Direction
const int IN2_PIN = 7;
const int IN3_PIN = 6;  // Right Motor Direction
const int IN4_PIN = 5;
const int ENB_PIN = 3;  // Right Motor Speed (PWM)


// --- PID CONTROL CONSTANTS ---
// These are your primary tuning variables.
// Start with these, and tune them methodically.
const double KP = 25.0;
const double KI = 0.1;
const double KD = 90.0;


// --- SYSTEM CALIBRATION & BEHAVIOR ---
// This is your unique "zero angle" from the calibration sketch.
// REPLACE THIS with the value you measured.
const double ANGLE_SETPOINT_OFFSET = -85.7312; 

// A "dead zone" to prevent the integral term from accumulating error when balanced.
const double INTEGRAL_DEADZONE_DEGREES = 1.0; 

// A safety limit to prevent the integral from growing infinitely.
const double INTEGRAL_MAX_WINDUP = 100.0;

#endif // CONFIG_H