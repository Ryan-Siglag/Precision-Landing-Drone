#ifndef COMMAND_LINK_H
#define COMMAND_LINK_H

#include <WiFi.h>

#include "AttitudeController.h"
#include "PrecisionLandingController.h"
#include "TagPose.h"

// Telnet command interface (port from Config.h).
//
// Lines (case-insensitive command words):
//   ARM / DISARM
//   THROTTLE <0..1>
//   TILT <pitchDeg> <rollDeg>
//   YAW <rateDegPerSec>
//   MOVE <pitchDeg> <rollDeg> <yawRate> <throttle>
//   HOVER
//   LAND / ABORT
//   TAG <id> <x> <y> <z> <yawDeg> <visible>
//   STATUS
class CommandLink {
public:
    bool begin(const char* ssid, const char* password, uint16_t port);

    void update(FlightSetpoint& setpoint,
                AttitudeController& controller,
                PrecisionLandingController& landing);

    void publishTelemetry(const AttitudeSample& attitude,
                          const FlightSetpoint& setpoint,
                          const ControlDebug& debug,
                          bool armed,
                          const PrecisionLandingController& landing);

    bool clientConnected() const;

private:
    void acceptClient();
    void handleLine(const String& line,
                    FlightSetpoint& setpoint,
                    AttitudeController& controller,
                    PrecisionLandingController& landing);
    void sendLine(const String& line);

    WiFiServer _server;
    WiFiClient _client;
    String _lineBuffer;
    uint32_t _lastTelemetryMs;
    bool _started;
};

#endif
