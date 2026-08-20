#include "MotorMixer.h"

#include "Config.h"

namespace {
constexpr uint8_t kChannelFl = 0;
constexpr uint8_t kChannelFr = 1;
constexpr uint8_t kChannelRl = 2;
constexpr uint8_t kChannelRr = 3;

float clampf(float value, float lo, float hi) {
    if (value < lo) {
        return lo;
    }
    if (value > hi) {
        return hi;
    }
    return value;
}
}  // namespace

bool MotorMixer::begin() {
    configureChannel(kChannelFl, MOTOR_FL_PIN);
    configureChannel(kChannelFr, MOTOR_FR_PIN);
    configureChannel(kChannelRl, MOTOR_RL_PIN);
    configureChannel(kChannelRr, MOTOR_RR_PIN);
    writeIdle();
    _started = true;
    return true;
}

void MotorMixer::configureChannel(uint8_t channel, int pin) {
    ledcSetup(channel, ESC_PWM_FREQ_HZ, ESC_PWM_RESOLUTION_BITS);
    ledcAttachPin(pin, channel);
}

void MotorMixer::writePulseUs(uint8_t channel, uint16_t pulseUs) {
    const uint32_t maxDuty = (1UL << ESC_PWM_RESOLUTION_BITS) - 1UL;
    const uint32_t duty =
        (static_cast<uint32_t>(pulseUs) * ESC_PWM_FREQ_HZ * maxDuty) / 1000000UL;
    ledcWrite(channel, duty);
}

uint16_t MotorMixer::throttleToPulseUs(float throttle01) {
    const float t = clampf(throttle01, 0.0f, 1.0f);
    return static_cast<uint16_t>(ESC_MIN_US +
                                 t * static_cast<float>(ESC_MAX_US - ESC_MIN_US));
}

MotorOutputs MotorMixer::mix(float throttle, float rollCmd, float pitchCmd,
                             float yawCmd) const {
    // Scale PID outputs into roughly ±0.25 throttle mixing range.
    const float scale = 1.0f / PID_OUTPUT_LIMIT;
    const float roll = rollCmd * scale;
    const float pitch = pitchCmd * scale;
    const float yaw = yawCmd * scale;

    // X-quad mixing (nose-forward):
    //   FL rises with +pitch and -roll, yaw CCW increases FL/RR
    MotorOutputs out;
    out.fl = throttle + pitch - roll - yaw;
    out.fr = throttle + pitch + roll + yaw;
    out.rl = throttle - pitch - roll + yaw;
    out.rr = throttle - pitch + roll - yaw;

    out.fl = clampf(out.fl, 0.0f, 1.0f);
    out.fr = clampf(out.fr, 0.0f, 1.0f);
    out.rl = clampf(out.rl, 0.0f, 1.0f);
    out.rr = clampf(out.rr, 0.0f, 1.0f);
    return out;
}

void MotorMixer::writeIdle() {
    writePulseUs(kChannelFl, ESC_IDLE_US);
    writePulseUs(kChannelFr, ESC_IDLE_US);
    writePulseUs(kChannelRl, ESC_IDLE_US);
    writePulseUs(kChannelRr, ESC_IDLE_US);
}

void MotorMixer::writeMotors(const MotorOutputs& outputs) {
    writePulseUs(kChannelFl, throttleToPulseUs(outputs.fl));
    writePulseUs(kChannelFr, throttleToPulseUs(outputs.fr));
    writePulseUs(kChannelRl, throttleToPulseUs(outputs.rl));
    writePulseUs(kChannelRr, throttleToPulseUs(outputs.rr));
}

void MotorMixer::stop() {
    writeIdle();
}
