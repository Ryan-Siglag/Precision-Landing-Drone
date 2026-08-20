#include "ImuSensor.h"

#include "Config.h"

volatile bool ImuSensor::_interruptFlag = false;

void ImuSensor::handleInterrupt() {
    _interruptFlag = true;
}

bool ImuSensor::begin() {
#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    Wire.setClock(I2C_CLOCK_HZ);
#elif I2CDEV_IMPLEMENTATION == I2CDEV_BUILTIN_FASTWIRE
    Fastwire::setup(400, true);
#endif

    Serial.println(F("Initializing I2C devices..."));
    _mpu.initialize();
    pinMode(MPU_INTERRUPT_PIN, INPUT);

    Serial.println(F("Testing MPU6050 connection..."));
    if (!_mpu.testConnection()) {
        Serial.println(F("MPU6050 connection failed"));
        return false;
    }
    Serial.println(F("MPU6050 connection successful"));

    return initializeDmp();
}

bool ImuSensor::initializeDmp() {
    Serial.println(F("Initializing DMP..."));
    const uint8_t devStatus = _mpu.dmpInitialize();

    _mpu.setXGyroOffset(MPU_GYRO_OFFSET_X);
    _mpu.setYGyroOffset(MPU_GYRO_OFFSET_Y);
    _mpu.setZGyroOffset(MPU_GYRO_OFFSET_Z);
    _mpu.setZAccelOffset(MPU_ACCEL_OFFSET_Z);

    if (devStatus != 0) {
        Serial.print(F("DMP Initialization failed (code "));
        Serial.print(devStatus);
        Serial.println(F(")"));
        _dmpReady = false;
        return false;
    }

    _mpu.CalibrateAccel(6);
    _mpu.CalibrateGyro(6);
    _mpu.PrintActiveOffsets();

    Serial.println(F("Enabling DMP..."));
    _mpu.setDMPEnabled(true);

    attachInterrupt(digitalPinToInterrupt(MPU_INTERRUPT_PIN),
                    ImuSensor::handleInterrupt, RISING);
    _mpuIntStatus = _mpu.getIntStatus();
    _packetSize = _mpu.dmpGetFIFOPacketSize();
    _dmpReady = true;

    Serial.println(F("DMP ready"));
    return true;
}

bool ImuSensor::readAttitude(AttitudeSample& outSample) {
    outSample.valid = false;

    if (!_dmpReady) {
        return false;
    }

    if (!_mpu.dmpGetCurrentFIFOPacket(_fifoBuffer)) {
        return false;
    }

    _mpu.dmpGetQuaternion(&_q, _fifoBuffer);
    _mpu.dmpGetGravity(&_gravity, &_q);
    _mpu.dmpGetYawPitchRoll(_ypr, &_q, &_gravity);

    // MotionApps YPR: [0]=yaw, [1]=pitch, [2]=roll (radians)
    outSample.yawDeg = _ypr[0] * 180.0f / M_PI;
    outSample.pitchDeg = _ypr[1] * 180.0f / M_PI;
    outSample.rollDeg = _ypr[2] * 180.0f / M_PI;
    outSample.valid = true;

    _interruptFlag = false;
    return true;
}
