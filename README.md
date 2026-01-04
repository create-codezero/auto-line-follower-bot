# 🤖 Auto Line Follower Bot

[![Arduino](https://img.shields.io/badge/-Arduino-00979D?style=flat&logo=Arduino&logoColor=white)](https://www.arduino.cc/)
[![C++](https://img.shields.io/badge/C++-%2300599C.svg?style=flat&logo=c%2B%2B&logoColor=white)](https://isocpp.org/)
[![Hardware](https://img.shields.io/badge/Hardware-Robotics-orange.svg)](#)

An advanced autonomous robotics project featuring a high-speed line follower. This repository tracks the evolution of the bot's logic, from basic pathfinding to high-precision sensor calibration and PID-influenced movement.

---

## 📌 Project Overview

This project focuses on building a responsive autonomous vehicle capable of following complex paths using IR sensor arrays. The software evolved through several iterations (`v1`, `selfMain`, `linePathDetection`) to arrive at the final optimized version: **`final_afterSensorUp_v3.ino`**.

### 🛠 Tech Stack & Components
* **Microcontroller**: Arduino (Atmega328P based)
* **Sensors**: 5-Channel IR Sensor Array for line detection
* **Actuators**: High-RPM DC Motors with Motor Driver (L298N/L293D)
* **Language**: C++ (Arduino Sketch)

---

## ✨ Key Features

* **Dynamic Calibration**: The final version includes logic for sensor thresholding to adapt to different lighting conditions and floor textures.
* **Modular Architecture**: 
    * `lineDetector.ino`: Dedicated logic for isolating sensor input.
    * `linePathDetection.ino`: Advanced algorithms for handling intersections and sharp turns.
* **Optimized Performance**: The `v3` final code implements refined motor PWM control for smoother cornering and reduced oscillation.
* **Safety Safeguards**: Built-in conditional checks to stop or search for the line if the path is lost.

---

## 📁 Repository Structure

```text
├── final_afterSensorUp_v3.ino   # ⭐ Best performing version (Optimized)
├── v1Main.ino                   # Initial prototype logic
├── selfMain.ino                 # Independent testing module
├── linePathDetection.ino        # Intersection and curve logic
├── lineDetector.ino             # Sensor testing & debugging script
└── config.txt                   # Pin mapping and parameter documentation
