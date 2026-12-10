# ESP32 PCA9685 Multi-Servo Kinematics & Trajectory Controller

[![Platform: ESP32](https://img.shields.io/badge/Platform-ESP32-E7352C?style=flat-square&logo=espressif&logoColor=white)](https://github.com/ALWINTR/ESP32-PCA9685-Servo-Kinematics)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue?style=flat-square)](LICENSE)

Multi-axis servo actuation firmware built around the **PCA9685 16-channel 12-bit I2C PWM driver** for ESP32 and Arduino, implementing **C2 quintic zero-jerk trajectories**, NVS flash calibration, and a Wi-Fi motion control server.

## Included Modules

- **`esp32-3servo-controller/` (PlatformIO ESP32)**:
  - Drives MG995 / SG90 servos via `Adafruit_PWMServoDriver` (`0x40`, `GPIO 21 SDA` / `GPIO 22 SCL`, `50 Hz`).
  - Smooth quintic trajectory interpolation (`s4` and `s2` two-step forward/backward profiles) with configurable angular safety limits and home angles stored in `Preferences`.
  - Embedded WebServer + mDNS control panel on SoftAP (`ESP32-3Servo-Control`).
- **`robotic_hand_5_fingers.ino` (Arduino)**:
  - Coordinated 5-finger articulated servo hand initialization and actuation sketch.

## Build & Flash

```bash
cd esp32-3servo-controller
pio run -t upload
```
