# app-controlled Self-Balancing Robot (eYRC KrishiBalancer)

![Status](https://img.shields.io/badge/Status-Completed-success)
![Platform](https://img.shields.io/badge/Platform-Arduino-blue)
![Control](https://img.shields.io/badge/Control-Dual_Cascaded_PID-orange)
![App](https://img.shields.io/badge/App-MIT_App_Inventor-green)

## Overview
This repository contains the firmware for an app-controlled, two-wheeled self-balancing robot developed for the **e-Yantra Robotics Competition (eYRC 2025-2026) - Theme: KrishiBalancer**. 

The system operates on the principles of an inverted pendulum, maintaining vertical equilibrium while executing external Bluetooth commands for movement, steering, and robotic arm manipulation (picking and placing objects).

**Team ID:** 2183
**Authors:** Krishna Gorai(Lead), Rahul Mahato(Helped)

**🎥 [Click here to watch the Video Demo of the robot balancing](https://www.youtube.com/watch?v=VVW-HuKgiSw)**

**🎥 [Click here to watch the Final implementation of the robot balancing](https://youtu.be/3Z3nIQWW60Y?si=QJvgUfsLYJI2SBg8)**

## System Architecture & Control Logic
The core stabilizing engine utilizes a **Cascaded Dual-PID Control System** to ensure smooth movement without compromising balance:

1. **Inner Loop (Pitch/Balance PID):** - Runs at a high frequency utilizing data from the MPU6050 (6-axis IMU).
   - Computes the required motor output to maintain the robot's target tilt angle. 
   - *Tuned Constants:* `Kp = 45.50`, `Ki = 0.040`, `Kd = 1.3400`
2. **Outer Loop (Speed/Position PID):**
   - Runs every 40ms utilizing wheel odometry from left and right optical encoders.
   - Computes the necessary shift in the robot's "target tilt" to achieve a commanded forward/backward speed.
   - *Tuned Constants:* `Kp = 0.045`, `Ki = 0.008`, `Kd = 0.001`
3. **Sequence Manager:** Non-blocking timers (`millis()`) handle multi-step servo operations for the arm and gripper, ensuring the control loops are never interrupted by `delay()` calls.

### The Command Interface (Bluetooth & MIT App Inventor)
Navigation and task execution are handled by a custom Android app. The app sends character-based commands over a HC-05/HC-06 Bluetooth module to the Arduino.

**Bluetooth Command Protocol:**
* `F` / `B` - Move Forward / Backward (Adjusts outer PID speed setpoint)
* `L` / `R` - Turn Left / Right (Applies differential PWM to motors)
* `O` - Stop Movement (Resets speed and turn variables)
* `K` - Execute "Keep" Sequence (Arm down -> Open Grip -> Arm Up)
* `G` - Execute "Grab" Sequence (Arm down -> Close Grip -> Arm Up)
* `U` / `D` - Manual Arm Elevation (Up/Down by 5 degrees)
* `H` / `E` - Manual Gripper Control (Close/Open)
* `V` / `v` - Buzzer On/Off

## Hardware Stack
* **Microcontroller:** Arduino (Nano)
* **IMU:** MPU6050 (I2C)
* **Motor Driver:** Dual H-Bridge (L298N)
* **Motors & Sensors:** DC Gear Motors (N20) with Encoders
* **Actuators:** 2x Servos (Arm Elevation & Gripper Actuation)

## Pin Mapping
| Component | Pin | Function |
| :--- | :--- | :--- |
| **MPU6050** | SDA/SCL | I2C Telemetry |
| **Left Motor** | `6 (ENA)`, `A2 (IN1)`, `A3 (IN2)` | PWM Speed & Direction Control |
| **Right Motor** | `5 (ENB)`, `9 (IN3)`, `4 (IN4)` | PWM Speed & Direction Control |
| **Left Encoder** | `7`, `8` | Odometry / Speed Feedback |
| **Right Encoder** | `2`, `3` | Odometry / Speed Feedback |
| **Arm Servo** | `11` | Elevates the mechanical arm |
| **Gripper Servo**| `10` | Opens/Closes end effector |
| **Buzzer** | `A1` | Acoustic signaling / Fall alarm |

## Dependencies
This project requires the following Arduino libraries:
* `Wire.h` (Native)
* `MPU6050_light.h` (For IMU telemetry and angle calculation)
* `PID_v1.h` (For the dual control loops)
* `Encoder.h` (For fast, interrupt-driven encoder reading)
* `Servo.h` (Native)

## Safety Protocols
* **Deadband Compensation:** Hardcoded minimum PWM (`MOTOR_DEADBAND = 8`) to overcome static motor friction.
* **Non-Blocking Sequences:** Servo sequences use `millis()` instead of `delay()` to ensure the PID balance loops are never interrupted during arm movement.
* **Emergency Cutoff:** If the tilt exceeds `FALL_ANGLE` (35 degrees), motors are immediately killed and PIDs are briefly reset to prevent integral windup.
* **Safe Initialization:** Upon boot, the arm is forced `UP` and the gripper `CLOSED` to prevent hardware collision before the IMU is fully calibrated.