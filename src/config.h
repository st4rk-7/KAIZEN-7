#ifndef CONFIG_H
#define CONFIG_H

// --- HARDWARE PIN DEFINITIONS ---
// Motor 1 (Left)
const int ENABLE_MOTOR1 = 9;   // PWM speed control
const int MOTOR1_PIN1   = 5;   // Direction pin A
const int MOTOR1_PIN2   = 6;   // Direction pin B

// Motor 2 (Right)
const int MOTOR2_PIN1   = 7;   // Direction pin A
const int MOTOR2_PIN2   = 8;   // Direction pin B
const int ENABLE_MOTOR2 = 10;  // PWM speed control

// MPU6050 Interrupt
const int INTERRUPT_PIN = 2;   // DMP data-ready interrupt (pin 2 on Arduino Uno)


// --- PID CONTROL CONSTANTS ---
// PID output limits
const int PID_MIN_LIMIT = -255;
const int PID_MAX_LIMIT = 255;
const int PID_SAMPLE_TIME_IN_MILLI = 10;  // 10ms sample period (100Hz)

// Pitch PID gains (balance control)
const double PID_PITCH_KP = 9.5;
const double PID_PITCH_KI = 85;
const double PID_PITCH_KD = 1;

// Yaw PID gains (straight-line control)
const double PID_YAW_KP = 0.5;
const double PID_YAW_KI = 0.5;
const double PID_YAW_KD = 0;


// --- SYSTEM CALIBRATION ---
// Pitch angle offset to keep robot vertical. Adjust if robot drifts in one direction.
const double SETPOINT_PITCH_ANGLE_OFFSET = -1.9;

// Minimum absolute motor speed (set to 0 for no minimum)
const int MIN_ABSOLUTE_SPEED = 0;

// MPU6050 calibration offsets (from Calibration_self_balance.ino)
// Run the calibration sketch to get your own values.
const int MPU_X_ACCEL_OFFSET = -6526;
const int MPU_Y_ACCEL_OFFSET = 5058;
const int MPU_Z_ACCEL_OFFSET = 9574;
const int MPU_X_GYRO_OFFSET  = 13;
const int MPU_Y_GYRO_OFFSET  = 39;
const int MPU_Z_GYRO_OFFSET  = -2;

#endif // CONFIG_H