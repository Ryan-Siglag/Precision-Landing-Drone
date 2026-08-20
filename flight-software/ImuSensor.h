#ifndef IMU_SENSOR_H
#define IMU_SENSOR_H

#include <Arduino.h>

#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"

#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
#include "Wire.h"
#endif

struct AttitudeSample {
    float yawDeg;
    float pitchDeg;
    float rollDeg;
    bool valid;
};

class ImuSensor {
public:
    bool begin();
    bool ready() const { return _dmpReady; }

    // Returns true when a fresh DMP packet was decoded into outSample.
    bool readAttitude(AttitudeSample& outSample);

    static void handleInterrupt();

private:
    bool initializeDmp();

    MPU6050 _mpu;
    bool _dmpReady = false;
    uint8_t _mpuIntStatus = 0;
    uint16_t _packetSize = 0;
    uint8_t _fifoBuffer[64] = {0};

    Quaternion _q;
    VectorFloat _gravity;
    float _ypr[3] = {0.0f, 0.0f, 0.0f};

    static volatile bool _interruptFlag;
};

#endif
