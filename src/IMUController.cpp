#include "IMUController.h"

// Static member initialization
volatile bool IMUController::mpuInterrupt = false;

void IMUController::dmpDataReady() {
    mpuInterrupt = true;
}

IMUController::IMUController()
    : dmpReady(false), devStatus(0), packetSize(0),
      pitchAngle(0.0), yawRate(0.0) {
}

bool IMUController::begin() {
    // Join I2C bus
    #if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
        Wire.begin();
        Wire.setClock(400000); // 400kHz I2C clock
    #elif I2CDEV_IMPLEMENTATION == I2CDEV_BUILTIN_FASTWIRE
        Fastwire::setup(400, true);
    #endif

    mpu.initialize();
    pinMode(INTERRUPT_PIN, INPUT);

    // Initialize DMP
    devStatus = mpu.dmpInitialize();

    // Load calibration offsets (from Calibration_self_balance.ino)
    mpu.setXAccelOffset(MPU_X_ACCEL_OFFSET);
    mpu.setYAccelOffset(MPU_Y_ACCEL_OFFSET);
    mpu.setZAccelOffset(MPU_Z_ACCEL_OFFSET);
    mpu.setXGyroOffset(MPU_X_GYRO_OFFSET);
    mpu.setYGyroOffset(MPU_Y_GYRO_OFFSET);
    mpu.setZGyroOffset(MPU_Z_GYRO_OFFSET);

    if (devStatus == 0) {
        // DMP initialized successfully — enable it
        mpu.setDMPEnabled(true);

        // Read initial interrupt status
        mpu.getIntStatus();

        dmpReady = true;

        // Store expected packet size for FIFO reads
        packetSize = mpu.dmpGetFIFOPacketSize();
        return true;
    }

    // DMP initialization failed
    return false;
}

bool IMUController::update() {
    if (!dmpReady) return false;

    // Read the latest FIFO packet from DMP
    if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {
        mpu.dmpGetQuaternion(&q, fifoBuffer);
        mpu.dmpGetGravity(&gravity, &q);
        mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
        mpu.dmpGetGyro(&gy, fifoBuffer);

        // Extract the values we need for control
        yawRate    = gy.z;                     // rotation rate (degrees/sec)
        pitchAngle = ypr[1] * 180.0 / M_PI;   // pitch angle in degrees

        return true;
    }

    return false;
}

float IMUController::getPitchAngle() const {
    return pitchAngle;
}

float IMUController::getYawRate() const {
    return yawRate;
}