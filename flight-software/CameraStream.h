#ifndef CAMERA_STREAM_H
#define CAMERA_STREAM_H

#include <Arduino.h>

// MJPEG HTTP stream for the Waveshare ESP32-S3-CAM (OV2640).
// Ground vision pulls frames from http://<ip>:<CAMERA_STREAM_PORT>/stream
class CameraStream {
public:
    bool begin(uint16_t port);
    void loop();  // accept clients / service stream
    bool ready() const { return _ready; }

private:
    bool initCamera();
    void handleClient();

    bool _ready = false;
    uint16_t _port = 81;
};

#endif
