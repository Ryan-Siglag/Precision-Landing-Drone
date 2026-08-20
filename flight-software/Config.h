#ifndef DRONE_CONFIG_H
#define DRONE_CONFIG_H

// ---------------------------------------------------------------------------
// Board / bus
// ---------------------------------------------------------------------------
static const int I2C_SDA_PIN = 1;
static const int I2C_SCL_PIN = 3;
static const uint32_t I2C_CLOCK_HZ = 400000;

static const int MPU_INTERRUPT_PIN = 2;
static const int STATUS_LED_PIN = 13;

static const uint32_t SERIAL_BAUD = 115200;
static const uint16_t TELEMETRY_PORT = 23;
static const uint16_t CAMERA_STREAM_PORT = 81;

// I2C SCL moved off GPIO14 — that pin is camera D4 on Waveshare ESP32-S3-CAM.
// Update wiring if your IMU still uses the older SCL=14 hookup.

// ---------------------------------------------------------------------------
// ESC / motor outputs (X-quad, ESP32 LEDC)
// Front-left, front-right, rear-left, rear-right
// ---------------------------------------------------------------------------
static const int MOTOR_FL_PIN = 25;
static const int MOTOR_FR_PIN = 26;
static const int MOTOR_RL_PIN = 27;
static const int MOTOR_RR_PIN = 33;

static const int ESC_PWM_FREQ_HZ = 50;
static const int ESC_PWM_RESOLUTION_BITS = 16;
static const uint16_t ESC_MIN_US = 1000;
static const uint16_t ESC_MAX_US = 2000;
static const uint16_t ESC_IDLE_US = 1000;

// ---------------------------------------------------------------------------
// MPU6050 DMP gyro/accel offsets (tune per board)
// ---------------------------------------------------------------------------
static const int16_t MPU_GYRO_OFFSET_X = 220;
static const int16_t MPU_GYRO_OFFSET_Y = 76;
static const int16_t MPU_GYRO_OFFSET_Z = -85;
static const int16_t MPU_ACCEL_OFFSET_Z = 1788;

// ---------------------------------------------------------------------------
// Attitude limits and tilt-based movement
// Pitch / roll setpoints are commanded as tilt angles (degrees).
// ---------------------------------------------------------------------------
static const float MAX_TILT_DEG = 15.0f;
static const float MAX_YAW_RATE_DEG = 60.0f;
static const float MIN_THROTTLE = 0.0f;
static const float MAX_THROTTLE = 0.85f;
static const float TAKEOFF_THROTTLE_HINT = 0.35f;

// ---------------------------------------------------------------------------
// PID gains — angle loops for roll/pitch, rate loop for yaw
// Start conservative; tune on a tethered craft.
// ---------------------------------------------------------------------------
static const float ROLL_KP = 2.5f;
static const float ROLL_KI = 0.05f;
static const float ROLL_KD = 0.35f;

static const float PITCH_KP = 2.5f;
static const float PITCH_KI = 0.05f;
static const float PITCH_KD = 0.35f;

static const float YAW_KP = 1.8f;
static const float YAW_KI = 0.02f;
static const float YAW_KD = 0.10f;

static const float PID_OUTPUT_LIMIT = 200.0f;
static const float PID_INTEGRAL_LIMIT = 50.0f;

// Control loop target period (used when dt measurement is unavailable)
static const float CONTROL_DT_SEC = 0.005f;

// ---------------------------------------------------------------------------
// AprilTag precision landing (pose from offboard ground-vision over WiFi)
// ---------------------------------------------------------------------------
static const float TAG_SIZE_M = 0.16f;
static const uint32_t TAG_POSE_TIMEOUT_MS = 300;

static const float LAND_MAX_TILT_DEG = 8.0f;
static const float LAND_MAX_YAW_RATE_DEG = 30.0f;
static const float LAND_ALIGN_XY_M = 0.08f;
static const float LAND_TOUCHDOWN_Z_M = 0.12f;
static const float LAND_TOUCHDOWN_XY_M = 0.05f;
static const float LAND_HOLD_THROTTLE = 0.40f;
static const float LAND_DESCENT_THROTTLE = 0.32f;
static const float LAND_TOUCHDOWN_THROTTLE = 0.10f;

// Lateral / yaw guidance PIDs (pose error meters/deg -> tilt/yaw-rate commands)
static const float LAND_XY_KP = 25.0f;
static const float LAND_XY_KI = 1.0f;
static const float LAND_XY_KD = 8.0f;
static const float LAND_YAW_KP = 1.2f;
static const float LAND_YAW_KI = 0.0f;
static const float LAND_YAW_KD = 0.15f;
static const float LAND_PID_OUT_LIMIT = LAND_MAX_TILT_DEG;
static const float LAND_PID_I_LIMIT = 4.0f;

// ---------------------------------------------------------------------------
// Waveshare ESP32-S3-CAM (OV2640) pins
// ---------------------------------------------------------------------------
static const int CAM_PIN_PWDN = -1;
static const int CAM_PIN_RESET = -1;
static const int CAM_PIN_XCLK = 10;
static const int CAM_PIN_SIOD = 40;
static const int CAM_PIN_SIOC = 39;
static const int CAM_PIN_Y9 = 48;
static const int CAM_PIN_Y8 = 11;
static const int CAM_PIN_Y7 = 12;
static const int CAM_PIN_Y6 = 14;
static const int CAM_PIN_Y5 = 16;
static const int CAM_PIN_Y4 = 18;
static const int CAM_PIN_Y3 = 17;
static const int CAM_PIN_Y2 = 15;
static const int CAM_PIN_VSYNC = 38;
static const int CAM_PIN_HREF = 47;
static const int CAM_PIN_PCLK = 13;
static const int CAM_XCLK_FREQ_HZ = 20000000;

#endif
