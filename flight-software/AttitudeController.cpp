#include "AttitudeController.h"

#include "Config.h"

AttitudeController::AttitudeController()
    : _rollPid(ROLL_KP, ROLL_KI, ROLL_KD, PID_OUTPUT_LIMIT, PID_INTEGRAL_LIMIT),
      _pitchPid(PITCH_KP, PITCH_KI, PITCH_KD, PID_OUTPUT_LIMIT, PID_INTEGRAL_LIMIT),
      _yawPid(YAW_KP, YAW_KI, YAW_KD, PID_OUTPUT_LIMIT, PID_INTEGRAL_LIMIT),
      _armed(false),
      _yawTargetDeg(0.0f),
      _yawTargetValid(false) {
    _setpoint = {};
}

void AttitudeController::reset() {
    _rollPid.reset();
    _pitchPid.reset();
    _yawPid.reset();
    _yawTargetValid = false;
}

void AttitudeController::setArmed(bool armed) {
    if (_armed && !armed) {
        reset();
    }
    _armed = armed;
    if (!armed) {
        _yawTargetValid = false;
    }
}

float AttitudeController::clampf(float value, float lo, float hi) {
    if (value < lo) {
        return lo;
    }
    if (value > hi) {
        return hi;
    }
    return value;
}

float AttitudeController::wrapDegrees(float degrees) {
    while (degrees > 180.0f) {
        degrees -= 360.0f;
    }
    while (degrees < -180.0f) {
        degrees += 360.0f;
    }
    return degrees;
}

ControlDebug AttitudeController::update(const FlightSetpoint& setpoint,
                                        const AttitudeSample& attitude,
                                        float dtSeconds,
                                        MotorMixer& motors) {
    _setpoint = setpoint;
    _setpoint.throttle = clampf(setpoint.throttle, MIN_THROTTLE, MAX_THROTTLE);
    _setpoint.pitchTiltDeg = clampf(setpoint.pitchTiltDeg, -MAX_TILT_DEG, MAX_TILT_DEG);
    _setpoint.rollTiltDeg = clampf(setpoint.rollTiltDeg, -MAX_TILT_DEG, MAX_TILT_DEG);
    _setpoint.yawRateDeg =
        clampf(setpoint.yawRateDeg, -MAX_YAW_RATE_DEG, MAX_YAW_RATE_DEG);

    ControlDebug debug = {};

    if (!_armed || !attitude.valid) {
        motors.stop();
        reset();
        return debug;
    }

    if (!_yawTargetValid) {
        _yawTargetDeg = attitude.yawDeg;
        _yawTargetValid = true;
    }

    // Integrate commanded yaw rate into a heading hold target.
    _yawTargetDeg = wrapDegrees(_yawTargetDeg + _setpoint.yawRateDeg * dtSeconds);
    const float yawError =
        wrapDegrees(_yawTargetDeg - attitude.yawDeg);
    // Feed yaw PID with error as "setpoint" and 0 as measurement so wrap is honored.
    const float yawOut = _yawPid.update(yawError, 0.0f, dtSeconds);
    const float rollOut =
        _rollPid.update(_setpoint.rollTiltDeg, attitude.rollDeg, dtSeconds);
    const float pitchOut =
        _pitchPid.update(_setpoint.pitchTiltDeg, attitude.pitchDeg, dtSeconds);

    const MotorOutputs mixed =
        motors.mix(_setpoint.throttle, rollOut, pitchOut, yawOut);
    motors.writeMotors(mixed);

    debug.rollOut = rollOut;
    debug.pitchOut = pitchOut;
    debug.yawOut = yawOut;
    debug.motors = mixed;
    return debug;
}
