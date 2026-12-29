# 🦇 Acoustic Bat-Drone (Zero-Visibility UAV)

An open-source, low-cost micro-drone prototype designed to navigate pitch-black, smoke-filled, and zero-visibility environments using **sound waves (Echolocation)** instead of cameras or LiDAR.

## 1. The Problem
Traditional drones rely on cameras, LiDAR, and GPS. In environments with zero visibility—such as smoke-filled burning buildings, dark mining shafts, or heavy dust storms—these drones go blind, lose control, and crash.

## 2. The Solution
An autonomous micro-drone inspired by bats (Echolocation). Instead of cameras, it uses a lightweight array of ultrasonic sensors and an AI edge-processor to map surroundings using sound waves. It can navigate, dodge obstacles, and find paths in absolute darkness or thick smoke.

## 3. Hardware & Wiring Architecture
The system uses a microcontroller to trigger ultrasonic pulses, filter out motor noise, and send obstacle-avoidance commands to the flight controller:

```text
+-------------------------------------------------------------------+

|                   RASPBERRY PI PICO (Processing Unit)             |
|  [3.3V / VBUS]     [GND]     [GPIO 2]  [GPIO 3]     [UART TX/RX]  |
+--------|-------------|----------|---------|--------------|--------+

         |             |          |         |              |
         v             v          v         v              v
+-----------------------------------------------+   +---------------+

|     ULTRASONIC SENSOR (HC-SR04 / Sonar)       |   |  CRAZYFLIE    |
|     [VCC]         [GND]      [TRIG]    [ECHO] |   |  FLIGHT CTRL  |
+-----------------------------------------------+   +---------------+
```

## 4. The $1,000 MVP Budget
* **$250** – Crazyflie 2.1 open-source development drone (ultra-lightweight framework).
* **$200** – High-sensitivity ultrasonic transducers (40kHz) & low-noise pre-amplifiers.
* **$150** – Edge processing unit (ESP32-S3 / Teensy 4.0 capable of 100kHz+ ADC sampling).
* **$400** – Real-world hardware integration, 3D-printed acoustic shielding, C++ firmware porting, and indoor smoke-chamber testing.


## 5. The Competitive Advantage
While big labs build complex, $50,000+ acoustic systems, this project focuses on **extreme cost-efficiency**. We are optimizing a lightweight Python algorithm capable of running on a micro-controller, bringing high-tech rescue tech to a $1,000 budget.

## 6. Roadmap & Next Steps
- [x] Mathematical modeling & DSP noise-filtering algorithm (`noise_filter.py`)
- [x] End-to-end acoustic simulation with Cross-Correlation (`simulation.py`)
- [ ] Order MVP hardware components ($1,000 goal)
- [ ] Port Python DSP pipeline to C++ real-time firmware on ESP32/Teensy
- [ ] Conduct physical flight tests in a zero-visibility smoke environment


---
*Follow the build journey on X: [@Algo_Architect2](https://x.com)*
