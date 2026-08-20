#ifndef TAG_POSE_H
#define TAG_POSE_H

#include <Arduino.h>

// Camera-relative AprilTag pose from the ground vision process.
// x: right (m), y: forward (m), z: range/down (m), yawDeg: tag heading vs camera
struct TagPose {
    int id = -1;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float yawDeg = 0.0f;
    bool visible = false;
    uint32_t timestampMs = 0;

    bool isFresh(uint32_t nowMs, uint32_t timeoutMs) const {
        if (!visible || timestampMs == 0) {
            return false;
        }
        return (nowMs - timestampMs) <= timeoutMs;
    }
};

#endif
