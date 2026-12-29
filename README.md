# 🦇 Acoustic Bat-Drone (Zero-Visibility UAV)

An open-source, low-cost micro-drone prototype designed to navigate pitch-black, smoke-filled, and zero-visibility environments using **sound waves (Echolocation)** instead of cameras or LiDAR.

## 🎯 The Mission
Traditional drones go blind in heavy smoke or complete darkness. By combining lightweight ultrasonic sensors with Python Digital Signal Processing (DSP) to filter out propeller noise, this project aims to build a functional rescue & inspection drone for under **$1,000**.

## 🛠️ Hardware Architecture (MVP)
* **Frame:** Crazyflie 2.1 Open-Source Development Drone
* **Processing Unit:** Raspberry Pi Pico / ESP32
* **Sensors:** High-frequency Ultrasonic Transceiver Array (HC-SR04 / Micro-Sonar)

## 💻 Software & Signal Processing
* **Language:** Python (`scipy`, `numpy`)
* **Core Challenge:** Isolating environmental echoes from continuous motor/propeller hum using real-time Notch Filters.

## 🚀 Roadmap
- [x] Mathematical modeling & DSP noise-filtering algorithm
- [x] Hardware wiring & architecture design
- [ ] Order MVP hardware components ($1,000 goal)
- [ ] Indoor zero-visibility flight testing

---
*Follow the journey on X: [@Algo_Architect2](https://x.com)*

