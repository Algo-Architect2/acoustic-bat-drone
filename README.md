# 🦇 Acoustic Bat-Drone (Zero-Visibility UAV)

An open-source, low-cost micro-drone prototype designed to navigate pitch-black, smoke-filled, and zero-visibility environments using **sound waves (Echolocation)** instead of cameras or LiDAR.

## 1. The Problem
Traditional drones rely on cameras, LiDAR, and GPS. In environments with zero visibility—such as smoke-filled burning buildings, dark mining shafts, or heavy dust storms—these drones go blind, lose control, and crash.

## 2. The Solution
An autonomous micro-drone inspired by bats (Echolocation). Instead of cameras, it uses a lightweight array of ultrasonic sensors and an AI edge-processor to map surroundings using sound waves. It can navigate, dodge obstacles, and find paths in absolute darkness or thick smoke.

## 3. DSP Pipeline & Signal Processing
To isolate weak ultrasonic echoes (38–42 kHz) from loud, broadband propeller and motor noise, the software (`noise_filter.py` & `simulation.py`) implements:
* **4th-Order Butterworth Bandpass Filter (37–43 kHz):** Strips away low-frequency motor rumble, harmonics, and broadband aerodynamic noise.
* **Matched Filtering & Hilbert Envelope:** Cross-correlates the received signal with the transmitted chirp pulse for sub-centimeter time-of-flight precision.
* **SNR Thresholding & Multi-Ping Median Filter:** Rejects random noise spikes and aggregates multiple pings to eliminate false-positive outliers.

## 4. Hardware & Wiring Architecture
```text
+-------------------------------------------------------------------+

|                   RASPBERRY PI PICO / ESP32-S3                    |
|  [3.3V / VBUS]     [GND]     [GPIO 2]  [GPIO 3]     [UART TX/RX]  |
+--------|-------------|----------|---------|--------------|--------+

         |             |          |         |              |
         v             v          v         v              v
+-----------------------------------------------+   +---------------+

|     ULTRASONIC SENSOR (40kHz Transceiver)     |   |  CRAZYFLIE    |
|     [VCC]         [GND]      [TRIG]    [ECHO] |   |  FLIGHT CTRL  |
+-----------------------------------------------+   +---------------+
```

## 5. The $1,000 MVP Budget
* **$250** – Crazyflie 2.1 open-source development drone (ultra-lightweight framework).
* **$200** – High-sensitivity ultrasonic transducers (40kHz) & low-noise pre-amplifiers.
* **$150** – Edge processing unit (ESP32-S3 / Teensy 4.0 capable of 100kHz+ ADC sampling).
* **$400** – Real-world hardware integration, 3D-printed acoustic shielding, C++ firmware porting, and indoor smoke-chamber testing.

## 6. Roadmap & Next Steps
- [x] DSP noise-filtering pipeline (`noise_filter.py`)
- [x] End-to-end broadband acoustic simulation (`simulation.py`)
- [ ] Order MVP hardware components ($1,000 goal)
- [ ] Port Python DSP pipeline to C++ real-time firmware on ESP32/Teensy
- [ ] Conduct physical flight tests in a zero-visibility smoke environment

---
*Follow the build journey on X: [@Algo_Architect2](https://x.com)*
