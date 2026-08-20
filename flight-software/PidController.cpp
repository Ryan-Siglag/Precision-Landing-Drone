#include "PidController.h"

#include <math.h>

PidController::PidController(float kp, float ki, float kd,
                             float outputLimit, float integralLimit)
    : _kp(kp),
      _ki(ki),
      _kd(kd),
      _outputLimit(outputLimit),
      _integralLimit(integralLimit),
      _integral(0.0f),
      _prevError(0.0f),
      _lastOutput(0.0f),
      _hasPrev(false) {}

void PidController::setGains(float kp, float ki, float kd) {
    _kp = kp;
    _ki = ki;
    _kd = kd;
}

void PidController::setOutputLimit(float limit) {
    _outputLimit = fabsf(limit);
}

void PidController::setIntegralLimit(float limit) {
    _integralLimit = fabsf(limit);
}

void PidController::reset() {
    _integral = 0.0f;
    _prevError = 0.0f;
    _lastOutput = 0.0f;
    _hasPrev = false;
}

float PidController::update(float setpoint, float measurement, float dtSeconds) {
    if (dtSeconds <= 0.0f) {
        return _lastOutput;
    }

    const float error = setpoint - measurement;

    _integral += error * dtSeconds;
    if (_integralLimit > 0.0f) {
        if (_integral > _integralLimit) {
            _integral = _integralLimit;
        } else if (_integral < -_integralLimit) {
            _integral = -_integralLimit;
        }
    }

    float derivative = 0.0f;
    if (_hasPrev) {
        derivative = (error - _prevError) / dtSeconds;
    }
    _prevError = error;
    _hasPrev = true;

    float output = (_kp * error) + (_ki * _integral) + (_kd * derivative);

    if (_outputLimit > 0.0f) {
        if (output > _outputLimit) {
            output = _outputLimit;
        } else if (output < -_outputLimit) {
            output = -_outputLimit;
        }
    }

    _lastOutput = output;
    return output;
}
