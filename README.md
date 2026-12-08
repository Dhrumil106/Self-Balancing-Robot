# Self-Balancing Robot

A two-wheeled self-balancing robot developed using an STM32 microcontroller, custom PCB, and embedded C firmware. The project combines sensor fusion, motor control, and real-time feedback to maintain an upright position.

## Project Overview

The robot operates as an inverted pendulum. It continuously measures its orientation and adjusts motor speed and direction to correct its balance.

### Key Features
- Real-time orientation estimation using an MPU-6050 IMU.
- Kalman filtering for accelerometer and gyroscope sensor fusion.
- PID-based balance control.
- PWM motor control and quadrature encoder feedback.
- Wireless control and parameter tuning over Bluetooth.
- Custom PCB integrating the microcontroller, sensors, motor circuitry, and power regulation.

## Hardware

| Component | Description |
|---|---|
| Microcontroller | STM32F411CEU6 (Black Pill) |
| IMU | MPU-6050 |
| Motor Driver | TB6612FNG |
| Motors | 2 × JGA25 DC gear motors with encoders |
| Wireless Module | HM-10 Bluetooth |
| Power Regulation | LM2596 buck converter |
| Chassis | Custom 3D-printed frame |
| PCB | Custom-designed PCB |

## Firmware & Control

Firmware was developed in embedded C using STM32CubeIDE.

### 1. IMU Communication & Sensor Fusion
- Developed custom I²C drivers to interface with the MPU-6050.
- Retrieved accelerometer and gyroscope measurements.
- Implemented a discrete Kalman filter for sensor fusion.
- Estimated robot pitch for the balance control system.

### 2. Motor Control
- Configured STM32 timers for PWM generation.
- Implemented quadrature encoder feedback for motor speed measurement.
- Interfaced with the TB6612FNG dual H-bridge motor driver.

### 3. Wireless Communication
- Implemented UART communication with the HM-10 Bluetooth module.
- Enabled wireless control and real-time parameter tuning.

## PCB Design

Designed a custom PCB in KiCad to integrate the robot's electronics.

- Integrated STM32, IMU, motor driver, and voltage regulation circuitry.
- Optimized IC placement and decoupling capacitor positioning.
- Designed power distribution and signal routing.
- Incorporated programming and debugging interfaces.

## PCB Design Evolution

The PCB underwent multiple design iterations to refine component placement, routing, and board integration.

### Final Iteration

**3D PCB View**

![Final PCB 3D View](https://github.com/user-attachments/assets/c9aca0c5-ed77-425b-a3c2-27c65d3e53ac)

**PCB Layout – Top View**

![Final PCB Layout](https://github.com/user-attachments/assets/f313180f-4a2e-4ada-9e0d-9fc7569af349)

**PCB Routing and Copper Layout**

![Final PCB Routing](https://github.com/user-attachments/assets/5a194ba7-b583-4609-bbe7-17c26bce9014)

### Iteration 1

**Initial 3D PCB Design**

![PCB Iteration 1 - 3D View](https://github.com/user-attachments/assets/10916785-66f2-4d5e-acaa-770316dbd78a)

**Initial PCB Layout**

![PCB Iteration 1 - Layout](https://github.com/user-attachments/assets/3a78c05f-6da0-4aa9-b791-2e540e041633)

## Repository Structure

```text
Self-Balancing-Robot/
│
├── selfBalancingRobot/
│   └── Core/
│       └── Src/
│           ├── MPU6050.c              # IMU communication and sensor data
│           ├── PID.c                  # PID control algorithm
│           ├── main.c                 # Main application
│           ├── motor.c                # Motor control
│
├── SelfBalancingRobot(PCB)/
│                                      # KiCad PCB design files
│
└── README.md
```

## Tools & Technologies

- **Programming:** C
- **Microcontroller:** STM32F411CEU6
- **IDE:** STM32CubeIDE
- **PCB Design:** KiCad
- **Communication:** I²C, UART
- **Control Systems:** PID, Kalman Filter
- **Hardware:** ST-LINK, Oscilloscope, Multimeter



