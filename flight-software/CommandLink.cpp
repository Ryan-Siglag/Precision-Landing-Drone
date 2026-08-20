#include "CommandLink.h"

#include "Config.h"

namespace {
String trimCopy(const String& value) {
    String out = value;
    out.trim();
    return out;
}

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

bool CommandLink::begin(const char* ssid, const char* password, uint16_t port) {
    _lineBuffer = "";
    _lastTelemetryMs = 0;
    _started = false;

    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid, password);

    Serial.print(F("Connecting WiFi"));
    uint32_t startMs = millis();
    while (WiFi.status() != WL_CONNECTED) {
        delay(400);
        Serial.print('.');
        if (millis() - startMs > 20000UL) {
            Serial.println(F("\nWiFi connection timed out"));
            return false;
        }
    }

    Serial.println();
    Serial.print(F("WiFi IP: "));
    Serial.println(WiFi.localIP());

    _server = WiFiServer(port);
    _server.begin();
    _started = true;

    Serial.print(F("Command link listening on port "));
    Serial.println(port);
    return true;
}

bool CommandLink::clientConnected() const {
    return _client && _client.connected();
}

void CommandLink::acceptClient() {
    if (_client && _client.connected()) {
        return;
    }

    WiFiClient incoming = _server.available();
    if (incoming) {
        _client.stop();
        _client = incoming;
        _lineBuffer = "";
        sendLine(F("DroneControl ready. Commands: ARM DISARM THROTTLE TILT YAW MOVE "
                   "HOVER LAND ABORT TAG STATUS"));
    }
}

void CommandLink::sendLine(const String& line) {
    if (clientConnected()) {
        _client.println(line);
    }
}

void CommandLink::handleLine(const String& line,
                             FlightSetpoint& setpoint,
                             AttitudeController& controller,
                             PrecisionLandingController& landing) {
    String work = trimCopy(line);
    if (work.length() == 0) {
        return;
    }

    // Preserve original for TAG floats; parse command token in uppercase.
    String upper = work;
    upper.toUpperCase();

    if (upper == "ARM") {
        controller.setArmed(true);
        sendLine(F("OK ARM"));
        return;
    }

    if (upper == "DISARM") {
        landing.abort();
        controller.setArmed(false);
        setpoint.throttle = 0.0f;
        setpoint.pitchTiltDeg = 0.0f;
        setpoint.rollTiltDeg = 0.0f;
        setpoint.yawRateDeg = 0.0f;
        sendLine(F("OK DISARM"));
        return;
    }

    if (upper == "LAND") {
        if (!controller.armed()) {
            sendLine(F("ERR LAND requires ARM"));
            return;
        }
        landing.start();
        sendLine(F("OK LAND"));
        return;
    }

    if (upper == "ABORT") {
        landing.abort();
        setpoint.pitchTiltDeg = 0.0f;
        setpoint.rollTiltDeg = 0.0f;
        setpoint.yawRateDeg = 0.0f;
        sendLine(F("OK ABORT"));
        return;
    }

    if (upper.startsWith("TAG ")) {
        int id = 0;
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
        float yawDeg = 0.0f;
        int visible = 0;
        if (sscanf(work.c_str() + 4, "%d %f %f %f %f %d", &id, &x, &y, &z, &yawDeg,
                   &visible) == 6) {
            TagPose pose;
            pose.id = id;
            pose.x = x;
            pose.y = y;
            pose.z = z;
            pose.yawDeg = yawDeg;
            pose.visible = (visible != 0);
            pose.timestampMs = millis();
            landing.updateTagPose(pose);
            // High-rate pose updates stay quiet to avoid flooding the link.
        } else {
            sendLine(F("ERR TAG usage: TAG <id> <x> <y> <z> <yawDeg> <visible>"));
        }
        return;
    }

    if (upper == "STATUS") {
        char buf[192];
        const TagPose& pose = landing.lastPose();
        snprintf(buf, sizeof(buf),
                 "STATUS armed=%d land=%d phase=%s thr=%.2f pitch=%.1f roll=%.1f "
                 "yawRate=%.1f tag=%d,%.3f,%.3f,%.3f,%.1f,vis=%d",
                 controller.armed() ? 1 : 0, landing.active() ? 1 : 0,
                 PrecisionLandingController::phaseName(landing.phase()),
                 setpoint.throttle, setpoint.pitchTiltDeg, setpoint.rollTiltDeg,
                 setpoint.yawRateDeg, pose.id, pose.x, pose.y, pose.z, pose.yawDeg,
                 pose.visible ? 1 : 0);
        sendLine(buf);
        return;
    }

    // Manual setpoints are ignored while precision landing is active.
    if (landing.active()) {
        sendLine(F("ERR landing active — send ABORT for manual control"));
        return;
    }

    if (upper == "HOVER") {
        setpoint.pitchTiltDeg = 0.0f;
        setpoint.rollTiltDeg = 0.0f;
        setpoint.yawRateDeg = 0.0f;
        sendLine(F("OK HOVER"));
        return;
    }

    if (upper.startsWith("THROTTLE ")) {
        const float value = upper.substring(9).toFloat();
        setpoint.throttle = clampf(value, MIN_THROTTLE, MAX_THROTTLE);
        sendLine(F("OK THROTTLE"));
        return;
    }

    if (upper.startsWith("TILT ")) {
        float pitch = 0.0f;
        float roll = 0.0f;
        if (sscanf(work.c_str() + 5, "%f %f", &pitch, &roll) == 2) {
            setpoint.pitchTiltDeg = clampf(pitch, -MAX_TILT_DEG, MAX_TILT_DEG);
            setpoint.rollTiltDeg = clampf(roll, -MAX_TILT_DEG, MAX_TILT_DEG);
            sendLine(F("OK TILT"));
        } else {
            sendLine(F("ERR TILT usage: TILT <pitchDeg> <rollDeg>"));
        }
        return;
    }

    if (upper.startsWith("YAW ")) {
        const float rate = upper.substring(4).toFloat();
        setpoint.yawRateDeg = clampf(rate, -MAX_YAW_RATE_DEG, MAX_YAW_RATE_DEG);
        sendLine(F("OK YAW"));
        return;
    }

    if (upper.startsWith("MOVE ")) {
        float pitch = 0.0f;
        float roll = 0.0f;
        float yawRate = 0.0f;
        float throttle = 0.0f;
        if (sscanf(work.c_str() + 5, "%f %f %f %f", &pitch, &roll, &yawRate,
                   &throttle) == 4) {
            setpoint.pitchTiltDeg = clampf(pitch, -MAX_TILT_DEG, MAX_TILT_DEG);
            setpoint.rollTiltDeg = clampf(roll, -MAX_TILT_DEG, MAX_TILT_DEG);
            setpoint.yawRateDeg = clampf(yawRate, -MAX_YAW_RATE_DEG, MAX_YAW_RATE_DEG);
            setpoint.throttle = clampf(throttle, MIN_THROTTLE, MAX_THROTTLE);
            sendLine(F("OK MOVE"));
        } else {
            sendLine(F("ERR MOVE usage: MOVE <pitch> <roll> <yawRate> <throttle>"));
        }
        return;
    }

    sendLine(F("ERR unknown command"));
}

void CommandLink::update(FlightSetpoint& setpoint,
                         AttitudeController& controller,
                         PrecisionLandingController& landing) {
    if (!_started) {
        return;
    }

    acceptClient();
    if (!clientConnected()) {
        return;
    }

    while (_client.available()) {
        const char c = static_cast<char>(_client.read());
        if (c == '\n' || c == '\r') {
            if (_lineBuffer.length() > 0) {
                handleLine(_lineBuffer, setpoint, controller, landing);
                _lineBuffer = "";
            }
        } else if (_lineBuffer.length() < 120) {
            _lineBuffer += c;
        }
    }
}

void CommandLink::publishTelemetry(const AttitudeSample& attitude,
                                   const FlightSetpoint& setpoint,
                                   const ControlDebug& debug,
                                   bool armed,
                                   const PrecisionLandingController& landing) {
    if (!clientConnected() || !attitude.valid) {
        return;
    }

    const uint32_t now = millis();
    if (now - _lastTelemetryMs < 200UL) {
        return;
    }
    _lastTelemetryMs = now;

    const TagPose& pose = landing.lastPose();
    char buf[256];
    snprintf(buf, sizeof(buf),
             "TELEM ypr=%.1f,%.1f,%.1f sp=%.1f,%.1f,%.1f thr=%.2f armed=%d "
             "land=%d phase=%s tag=%.3f,%.3f,%.3f,%.1f "
             "pid=%.1f,%.1f,%.1f mot=%.2f,%.2f,%.2f,%.2f",
             attitude.yawDeg, attitude.pitchDeg, attitude.rollDeg,
             setpoint.pitchTiltDeg, setpoint.rollTiltDeg, setpoint.yawRateDeg,
             setpoint.throttle, armed ? 1 : 0, landing.active() ? 1 : 0,
             PrecisionLandingController::phaseName(landing.phase()), pose.x, pose.y,
             pose.z, pose.yawDeg, debug.pitchOut, debug.rollOut, debug.yawOut,
             debug.motors.fl, debug.motors.fr, debug.motors.rl, debug.motors.rr);
    sendLine(buf);
}
