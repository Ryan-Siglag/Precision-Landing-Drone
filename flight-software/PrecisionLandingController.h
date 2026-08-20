#ifndef PRECISION_LANDING_CONTROLLER_H
#define PRECISION_LANDING_CONTROLLER_H

#include "AttitudeController.h"
#include "PidController.h"
#include "TagPose.h"

enum class LandingPhase : uint8_t {
    Idle = 0,
    SearchHold,
    Align,
    Descend,
    Touchdown
};

class PrecisionLandingController {
public:
    PrecisionLandingController();

    void reset();
    void start();
    void abort();

    bool active() const { return _active; }
    LandingPhase phase() const { return _phase; }
    const TagPose& lastPose() const { return _pose; }
    bool shouldDisarm() const { return _shouldDisarm; }

    void updateTagPose(const TagPose& pose);

    // Produces attitude setpoints while landing mode is active.
    FlightSetpoint update(float dtSeconds, const FlightSetpoint& fallback);

    static const char* phaseName(LandingPhase phase);

private:
    static float clampf(float value, float lo, float hi);
    static float wrapDegrees(float degrees);
    bool tagFresh() const;
    void enterPhase(LandingPhase phase);

    PidController _xPid;    // right error  -> roll tilt
    PidController _yPid;    // forward error -> pitch tilt
    PidController _yawPid;  // yaw error -> yaw rate

    TagPose _pose;
    LandingPhase _phase;
    bool _active;
    bool _shouldDisarm;
    float _holdThrottle;
};

#endif
