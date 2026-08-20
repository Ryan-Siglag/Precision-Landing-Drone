#include "CameraStream.h"

#include <WiFi.h>

#include "Config.h"
#include "esp_camera.h"
#include "esp_http_server.h"

namespace {

httpd_handle_t gStreamServer = nullptr;

static esp_err_t streamHandler(httpd_req_t* req) {
    camera_fb_t* fb = nullptr;
    esp_err_t res = ESP_OK;
    char partBuf[64];

    static const char* streamContentType =
        "multipart/x-mixed-replace;boundary=frame";
    static const char* streamBoundary = "\r\n--frame\r\n";
    static const char* streamPart =
        "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

    res = httpd_resp_set_type(req, streamContentType);
    if (res != ESP_OK) {
        return res;
    }
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    while (true) {
        fb = esp_camera_fb_get();
        if (!fb) {
            Serial.println(F("Camera capture failed"));
            res = ESP_FAIL;
            break;
        }

        res = httpd_resp_send_chunk(req, streamBoundary, strlen(streamBoundary));
        if (res == ESP_OK) {
            size_t hlen = snprintf(partBuf, sizeof(partBuf), streamPart, fb->len);
            res = httpd_resp_send_chunk(req, partBuf, hlen);
        }
        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, reinterpret_cast<const char*>(fb->buf),
                                       fb->len);
        }

        esp_camera_fb_return(fb);
        fb = nullptr;

        if (res != ESP_OK) {
            break;
        }
    }

    return res;
}

static esp_err_t indexHandler(httpd_req_t* req) {
    const char* html =
        "<html><body><h1>Drone camera</h1>"
        "<img src=\"/stream\" /></body></html>";
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

}  // namespace

bool CameraStream::initCamera() {
    camera_config_t config;
    config.ledc_channel = LEDC_CHANNEL_4;
    config.ledc_timer = LEDC_TIMER_1;
    config.pin_d0 = CAM_PIN_Y2;
    config.pin_d1 = CAM_PIN_Y3;
    config.pin_d2 = CAM_PIN_Y4;
    config.pin_d3 = CAM_PIN_Y5;
    config.pin_d4 = CAM_PIN_Y6;
    config.pin_d5 = CAM_PIN_Y7;
    config.pin_d6 = CAM_PIN_Y8;
    config.pin_d7 = CAM_PIN_Y9;
    config.pin_xclk = CAM_PIN_XCLK;
    config.pin_pclk = CAM_PIN_PCLK;
    config.pin_vsync = CAM_PIN_VSYNC;
    config.pin_href = CAM_PIN_HREF;
    config.pin_sccb_sda = CAM_PIN_SIOD;
    config.pin_sccb_scl = CAM_PIN_SIOC;
    config.pin_pwdn = CAM_PIN_PWDN;
    config.pin_reset = CAM_PIN_RESET;
    config.xclk_freq_hz = CAM_XCLK_FREQ_HZ;
    config.pixel_format = PIXFORMAT_JPEG;
    config.frame_size = FRAMESIZE_VGA;
    config.jpeg_quality = 12;
    config.fb_count = 2;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode = CAMERA_GRAB_LATEST;

    const esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        Serial.printf("Camera init failed: 0x%x\n", err);
        // Retry without PSRAM assumptions for boards that lack it.
        config.frame_size = FRAMESIZE_QVGA;
        config.fb_count = 1;
        config.fb_location = CAMERA_FB_IN_DRAM;
        const esp_err_t err2 = esp_camera_init(&config);
        if (err2 != ESP_OK) {
            Serial.printf("Camera DRAM fallback failed: 0x%x\n", err2);
            return false;
        }
    }

    sensor_t* sensor = esp_camera_sensor_get();
    if (sensor) {
        sensor->set_framesize(sensor, FRAMESIZE_VGA);
        sensor->set_vflip(sensor, 1);
    }

    return true;
}

bool CameraStream::begin(uint16_t port) {
    _port = port;
    _ready = false;

    if (WiFi.status() != WL_CONNECTED) {
        Serial.println(F("Camera stream requires WiFi"));
        return false;
    }

    if (!initCamera()) {
        return false;
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = _port;
    config.ctrl_port = static_cast<uint16_t>(_port + 1);
    config.max_uri_handlers = 4;

    if (httpd_start(&gStreamServer, &config) != ESP_OK) {
        Serial.println(F("Failed to start camera HTTP server"));
        return false;
    }

    httpd_uri_t streamUri = {};
    streamUri.uri = "/stream";
    streamUri.method = HTTP_GET;
    streamUri.handler = streamHandler;
    streamUri.user_ctx = nullptr;

    httpd_uri_t indexUri = {};
    indexUri.uri = "/";
    indexUri.method = HTTP_GET;
    indexUri.handler = indexHandler;
    indexUri.user_ctx = nullptr;

    httpd_register_uri_handler(gStreamServer, &streamUri);
    httpd_register_uri_handler(gStreamServer, &indexUri);

    _ready = true;
    Serial.print(F("Camera MJPEG at http://"));
    Serial.print(WiFi.localIP());
    Serial.print(F(":"));
    Serial.print(_port);
    Serial.println(F("/stream"));
    return true;
}

void CameraStream::loop() {
    // esp_http_server services clients on its own task; nothing required here.
}

void CameraStream::handleClient() {}
