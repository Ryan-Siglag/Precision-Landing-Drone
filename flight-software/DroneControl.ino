#include "AttitudeController.h"
#include "CameraStream.h"
#include "CommandLink.h"
#include "Config.h"
#include "ImuSensor.h"
#include "MotorMixer.h"
#include "PrecisionLandingController.h"
#include "Secrets.h"

ImuSensor imu;
MotorMixer motors;
AttitudeController attitudeController;
PrecisionLandingController landingController;
CommandLink commandLink;
CameraStream cameraStream;

FlightSetpoint setpoint = {};
uint32_t lastControlUs = 0;
bool blinkState = false;

void setup() {
    Serial.begin(SERIAL_BAUD);
    delay(200);

    pinMode(STATUS_LED_PIN, OUTPUT);
    digitalWrite(STATUS_LED_PIN, LOW);

    Serial.println(F("Precision Landing Drone — AprilTag suite"));

    if (!motors.begin()) {
        Serial.println(F("Motor mixer init failed"));
    }
    motors.stop();

    if (!imu.begin()) {
        Serial.println(F("IMU init failed — control loop will idle"));
    }

    if (!commandLink.begin(WIFI_SSID, WIFI_PASSWORD, TELEMETRY_PORT)) {
        Serial.println(F("WiFi command link unavailable — Serial-only debug"));
    } else if (!cameraStream.begin(CAMERA_STREAM_PORT)) {
        Serial.println(F("Camera stream unavailable — landing vision offline"));
    }

    setpoint.throttle = 0.0f;
    setpoint.pitchTiltDeg = 0.0f;
    setpoint.rollTiltDeg = 0.0f;
    setpoint.yawRateDeg = 0.0f;

    lastControlUs = micros();
    Serial.println(F("Setup complete. ARM, hover, then LAND with ground-vision running."));
}

void loop() {
    cameraStream.loop();
    commandLink.update(setpoint, attitudeController, landingController);

    AttitudeSample attitude = {};
    const bool gotSample = imu.readAttitude(attitude);

    const uint32_t nowUs = micros();
    float dt = (nowUs - lastControlUs) * 1e-6f;
    lastControlUs = nowUs;
    if (dt <= 0.0f || dt > 0.05f) {
        dt = CONTROL_DT_SEC;
    }

    if (landingController.active()) {
        setpoint = landingController.update(dt, setpoint);
        if (landingController.shouldDisarm()) {
            landingController.abort();
            attitudeController.setArmed(false);
            setpoint.throttle = 0.0f;
            setpoint.pitchTiltDeg = 0.0f;
            setpoint.rollTiltDeg = 0.0f;
            setpoint.yawRateDeg = 0.0f;
            motors.stop();
            Serial.println(F("Touchdown — disarmed"));
        }
    }

    ControlDebug debug = {};
    if (gotSample) {
        debug = attitudeController.update(setpoint, attitude, dt, motors);

        Serial.print(F("ypr\t"));
        Serial.print(attitude.yawDeg);
        Serial.print('\t');
        Serial.print(attitude.pitchDeg);
        Serial.print('\t');
        Serial.print(attitude.rollDeg);
        if (landingController.active()) {
            Serial.print(F("\tland\t"));
            Serial.print(PrecisionLandingController::phaseName(landingController.phase()));
        }
        Serial.println();

        commandLink.publishTelemetry(attitude, setpoint, debug,
                                     attitudeController.armed(), landingController);

        blinkState = !blinkState;
        digitalWrite(STATUS_LED_PIN, blinkState);
    } else if (!attitudeController.armed()) {
        motors.stop();
    }
}
