#include "PrecisionLandingController.h"

#include "Config.h"

PrecisionLandingController::PrecisionLandingController()
    : _xPid(LAND_XY_KP, LAND_XY_KI, LAND_XY_KD, LAND_PID_OUT_LIMIT, LAND_PID_I_LIMIT),
      _yPid(LAND_XY_KP, LAND_XY_KI, LAND_XY_KD, LAND_PID_OUT_LIMIT, LAND_PID_I_LIMIT),
      _yawPid(LAND_YAW_KP, LAND_YAW_KI, LAND_YAW_KD, LAND_MAX_YAW_RATE_DEG, LAND_PID_I_LIMIT),
      _phase(LandingPhase::Idle),
      _active(false),
      _shouldDisarm(false),
      _holdThrottle(LAND_HOLD_THROTTLE) {
    _pose = {};
}

void PrecisionLandingController::reset() {
    _xPid.reset();
    _yPid.reset();
    _yawPid.reset();
    _phase = _active ? LandingPhase::SearchHold : LandingPhase::Idle;
    _shouldDisarm = false;
}

void PrecisionLandingController::start() {
    _active = true;
    _shouldDisarm = false;
    _holdThrottle = LAND_HOLD_THROTTLE;
    enterPhase(LandingPhase::SearchHold);
    _xPid.reset();
    _yPid.reset();
    _yawPid.reset();
}

void PrecisionLandingController::abort() {
    _active = false;
    _shouldDisarm = false;
    enterPhase(LandingPhase::Idle);
    _xPid.reset();
    _yPid.reset();
    _yawPid.reset();
}

void PrecisionLandingController::updateTagPose(const TagPose& pose) {
    _pose = pose;
    _pose.timestampMs = millis();
}

const char* PrecisionLandingController::phaseName(LandingPhase phase) {
    switch (phase) {
        case LandingPhase::Idle:
            return "idle";
        case LandingPhase::SearchHold:
            return "search";
        case LandingPhase::Align:
            return "align";
        case LandingPhase::Descend:
            return "descend";
        case LandingPhase::Touchdown:
            return "touchdown";
        default:
            return "unknown";
    }
}

float PrecisionLandingController::clampf(float value, float lo, float hi) {
    if (value < lo) {
        return lo;
    }
    if (value > hi) {
        return hi;
    }
    return value;
}

float PrecisionLandingController::wrapDegrees(float degrees) {
    while (degrees > 180.0f) {
        degrees -= 360.0f;
    }
    while (degrees < -180.0f) {
        degrees += 360.0f;
    }
    return degrees;
}

bool PrecisionLandingController::tagFresh() const {
    return _pose.isFresh(millis(), TAG_POSE_TIMEOUT_MS);
}

void PrecisionLandingController::enterPhase(LandingPhase phase) {
    _phase = phase;
}

FlightSetpoint PrecisionLandingController::update(float dtSeconds,
                                                  const FlightSetpoint& fallback) {
    FlightSetpoint out = fallback;

    if (!_active) {
        return out;
    }

    out.pitchTiltDeg = 0.0f;
    out.rollTiltDeg = 0.0f;
    out.yawRateDeg = 0.0f;

    if (!tagFresh()) {
        enterPhase(LandingPhase::SearchHold);
        out.throttle = _holdThrottle;
        _xPid.reset();
        _yPid.reset();
        _yawPid.reset();
        return out;
    }

    // Camera frame: +x right, +y forward. Move toward the tag offset.
    // setpoint = pose, measurement = 0 => positive x commands +roll (translate right).
    const float rollCmd = _xPid.update(_pose.x, 0.0f, dtSeconds);
    const float pitchCmd = _yPid.update(_pose.y, 0.0f, dtSeconds);
    const float yawErr = wrapDegrees(_pose.yawDeg);
    const float yawCmd = _yawPid.update(0.0f, yawErr, dtSeconds);

    out.rollTiltDeg = clampf(rollCmd, -LAND_MAX_TILT_DEG, LAND_MAX_TILT_DEG);
    out.pitchTiltDeg = clampf(pitchCmd, -LAND_MAX_TILT_DEG, LAND_MAX_TILT_DEG);
    out.yawRateDeg = clampf(yawCmd, -LAND_MAX_YAW_RATE_DEG, LAND_MAX_YAW_RATE_DEG);

    const float absX = fabsf(_pose.x);
    const float absY = fabsf(_pose.y);
    const bool centered =
        (absX <= LAND_ALIGN_XY_M) && (absY <= LAND_ALIGN_XY_M);
    const bool touchdownReady =
        (absX <= LAND_TOUCHDOWN_XY_M) && (absY <= LAND_TOUCHDOWN_XY_M) &&
        (_pose.z <= LAND_TOUCHDOWN_Z_M);

    if (touchdownReady) {
        enterPhase(LandingPhase::Touchdown);
        out.pitchTiltDeg = 0.0f;
        out.rollTiltDeg = 0.0f;
        out.yawRateDeg = 0.0f;
        out.throttle = LAND_TOUCHDOWN_THROTTLE;
        _shouldDisarm = true;
        return out;
    }

    if (centered) {
        enterPhase(LandingPhase::Descend);
        out.throttle = LAND_DESCENT_THROTTLE;
        _holdThrottle = LAND_DESCENT_THROTTLE;
    } else {
        enterPhase(LandingPhase::Align);
        out.throttle = LAND_HOLD_THROTTLE;
        _holdThrottle = LAND_HOLD_THROTTLE;
    }

    return out;
}
