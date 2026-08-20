# Precision Landing Drone

ESP32-S3 based quadcopter with PID attitude control and **AprilTag precision landing**. Tag detection runs on a laptop; the aircraft streams camera frames and flies tilt/throttle setpoints from the received pose.

![Drone chassis](resources/Drone_Chassis.png)

## Layout

| Path | Contents |
|------|----------|
| `flight-software/` | Arduino/ESP32 control suite (`DroneControl.ino`) |
| `ground-vision/` | Python AprilTag detector → WiFi pose commands |
| `resources/` | BOM, Fusion 360 model, chassis render |

## Flight software

1. Copy `flight-software/Secrets.example.h` → `Secrets.h` and set WiFi credentials.
2. Open `flight-software/DroneControl.ino` in the Arduino IDE (ESP32 board support + `esp32-camera`, I2Cdev, MPU6050).
3. Flash the Waveshare ESP32-S3-CAM board.

After boot, note the Serial IP:

- Command / telemetry telnet: port **23**
- Camera MJPEG: `http://<ip>:81/stream`

Useful commands: `ARM`, `DISARM`, `THROTTLE`, `TILT`, `MOVE`, `HOVER`, `LAND`, `ABORT`, `STATUS`.  
While `LAND` is active, pose updates arrive as `TAG <id> <x> <y> <z> <yawDeg> <visible>`.

Pins, PID gains, and landing thresholds live in `flight-software/Config.h`. IMU I2C is **SDA=1 / SCL=3** (SCL moved off GPIO14 for the camera).

## Ground vision

```bash
cd ground-vision
pip install -r requirements.txt
python apriltag_landing_vision.py --host <drone-ip> --land --show
```

Uses **tag36h11**. Calibrate `camera_intrinsics.json` for reliable range/pose. For bench tests: `--source webcam` or a video file.

## Safety

Props off until the attitude loop is tuned. `LAND` requires `ARM`. Lost tag pose → level and hold; touchdown criteria → auto-disarm.
