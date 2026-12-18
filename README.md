# Autonomous RC Car

An autonomous 1/14th-scale RC vehicle capable of real-time perception, path planning, and closed-loop control. Developed and validated in the **F1TENTH Gym** simulator (visualized via **RViz**), the control stack was then deployed to physical hardware for autonomous navigation in an indoor hallway environment. The current approach uses a PD wall-following approach, however, this can later be improved with methods like follow-the-gap, pure pursuit or trajectory rollout.

---

## Purpose & Motivation
Autonomous navigation requires strict timing guarantees. Delayed sensor readings or jittery actuation commands could quickly lead to collisions. The goal of this project was to use a **Real-Time Operating System (RTOS)** to solve a problem under resource constraints.

By integrating control and sensor pipelines onto an RTOS, this project demonstrates how **priority-based preemptive scheduling**, **deterministic task execution**, and **inter-task communication** (queues/semaphores) enable reliable high-frequency perception and actuation.

---

## System Architecture

### Software Stack
* **Language:** `C++`
* **RTOS:** `FreeRTOS`
* **Simulation:** `F1TENTH Gym, ROS 2, RViz`

### Hardware Platform
* **Chassis:** `JIUSI PT14R 1/14th-scale AWD`
* **Compute:** `Arduino Nano ESP32`
* **Sensor:** `LDRobot LD19 2D LiDAR Sensor`

---

## RTOS

To maintain deterministic control, the firmware is split into independent RTOS tasks prioritized by timing needs:

| Task | Priority | Frequency | Responsibility |
| :--- | :--- | :--- | :--- |
| **Control** | High | `50 Hz` | Computes and sends steering & throttle PWM signals to ESC and steering servo |
| **Sensor** | Medium | `10 Hz` | Reads LiDAR sensor data and pushes to thread-safe queue |
| **Telemetry** | Low | `5 Hz` | Streams control & sensor data for debugging to serial output |

---

## Testing (Sim-to-Real)

1. **Simulation (F1TENTH Gym + RViz):** Tuned PD controller and validated obstacle avoidance on a variety of virtual tracks.
2. **Wheels-off Testing:** Tested wheels off the floor for safety reasons, confirming obstacle based steering worked before hallway deployment.
3. **Hallway Testing:** Successfully traversed indoor hallway tracks, maintaining wall clearance and executing smooth turns.

## Final Results
So, what went well? The car successfully traversed an indoor hallway, avoiding obstacles, and then performed smooth turns on corners. It actually accomplished the initial scope of the project. What didn't go too well though? Reactive steering using a PD controller is not the best. Though this method was chosen because of time & possibly compute constraints and the vehicle chassis may play a role, the PD controller introduced a lot of jitter along a straight path. The algorithm would attempt to overcorrect its error and end up causing the jitter. A future implementation can look to replacing this wall following algorithm with trajectory rollout or possibly using SLAM localization to plan trajectory on a defined track.