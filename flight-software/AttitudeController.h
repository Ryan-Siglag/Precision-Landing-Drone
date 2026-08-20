#ifndef ATTITUDE_CONTROLLER_H
#define ATTITUDE_CONTROLLER_H

#include "ImuSensor.h"
#include "MotorMixer.h"
#include "PidController.h"

struct FlightSetpoint {
    float throttle;     // 0..1
    float pitchTiltDeg; // forward+/back- tilt command
    float rollTiltDeg;  // right+/left- tilt command
    float yawRateDeg;   // CCW+ yaw rate command
};

struct ControlDebug {
    float rollOut;
    float pitchOut;
    float yawOut;
    MotorOutputs motors;
};

class AttitudeController {
public:
    AttitudeController();

    void reset();
    void setArmed(bool armed);
    bool armed() const { return _armed; }

    // Uses measured attitude to track tilt setpoints and mix motor outputs.
    ControlDebug update(const FlightSetpoint& setpoint,
                        const AttitudeSample& attitude,
                        float dtSeconds,
                        MotorMixer& motors);

    const FlightSetpoint& lastSetpoint() const { return _setpoint; }

private:
    static float clampf(float value, float lo, float hi);
    static float wrapDegrees(float degrees);

    PidController _rollPid;
    PidController _pitchPid;
    PidController _yawPid;

    bool _armed;
    float _yawTargetDeg;
    bool _yawTargetValid;
    FlightSetpoint _setpoint;
};

#endif
