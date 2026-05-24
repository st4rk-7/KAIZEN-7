#ifndef IMU_CONTROLLER_H
#define IMU_CONTROLLER_H

#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
    #include "Wire.h"
#endif

#include "config.h"

class IMUController {
public:
    IMUController();

    // Initializes I2C, DMP, loads calibration offsets.
    // Returns true if DMP initialization succeeded.
    bool begin();

    // Reads the latest DMP FIFO packet and updates internal angle/rate values.
    // Returns true if a new packet was successfully read.
    bool update();

    // Get the current pitch angle in degrees (from DMP yaw/pitch/roll).
    float getPitchAngle() const;

    // Get the current yaw rotation rate (raw gyro Z).
    float getYawRate() const;

    // ISR callback — sets the interrupt flag.
    static void dmpDataReady();

private:
    MPU6050 mpu;

    // DMP state
    bool dmpReady;
    uint8_t devStatus;
    uint16_t packetSize;
    uint8_t fifoBuffer[64];

    // Orientation data containers
    Quaternion q;
    VectorFloat gravity;
    float ypr[3];          // [yaw, pitch, roll]
    VectorInt16 gy;        // raw gyro readings

    // Computed values
    float pitchAngle;
    float yawRate;

    static volatile bool mpuInterrupt;
};

#endif // IMU_CONTROLLER_H
