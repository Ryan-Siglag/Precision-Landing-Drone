#ifndef MOTOR_MIXER_H
#define MOTOR_MIXER_H

#include <Arduino.h>

struct MotorOutputs {
    float fl;
    float fr;
    float rl;
    float rr;
};

class MotorMixer {
public:
    bool begin();

    // throttle: 0..1 base thrust
    // rollCmd / pitchCmd / yawCmd: signed mixing terms (same units, typically PID outs)
    MotorOutputs mix(float throttle, float rollCmd, float pitchCmd, float yawCmd) const;

    void writeIdle();
    void writeMotors(const MotorOutputs& outputs);
    void stop();

private:
    void configureChannel(uint8_t channel, int pin);
    void writePulseUs(uint8_t channel, uint16_t pulseUs);
    static uint16_t throttleToPulseUs(float throttle01);

    bool _started = false;
};

#endif
