#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

class PidController {
public:
    PidController(float kp, float ki, float kd,
                  float outputLimit = 0.0f,
                  float integralLimit = 0.0f);

    void setGains(float kp, float ki, float kd);
    void setOutputLimit(float limit);
    void setIntegralLimit(float limit);
    void reset();

    float update(float setpoint, float measurement, float dtSeconds);

    float lastError() const { return _prevError; }
    float lastOutput() const { return _lastOutput; }

private:
    float _kp;
    float _ki;
    float _kd;
    float _outputLimit;
    float _integralLimit;
    float _integral;
    float _prevError;
    float _lastOutput;
    bool _hasPrev;
};

#endif
