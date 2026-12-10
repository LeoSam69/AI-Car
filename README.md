# AI Car — Intelligent 4WD Mecanum Robot

An autonomous robotics project integrating LiDAR-based obstacle detection, inertial navigation, embedded systems, and AI-assisted interaction.

The project is being developed around an **ESP32-P4 main controller** and an **Arduino-based motor controller**, with the goal of creating a modular robot capable of understanding its surroundings and navigating intelligently.

## Project Overview

The AI Car combines multiple embedded systems and sensors to improve robotic navigation and interaction.

### Key Features

- **Mecanum wheel movement:** Omnidirectional movement using a 4WD mecanum platform.
- **LiDAR integration:** 360° distance scanning using the RPLIDAR C1.
- **Inertial navigation:** Motion and orientation data using an IMU and magnetometer.
- **Obstacle avoidance:** Combining sensor information to detect obstacles and support navigation decisions.
- **AI camera:** ESP32-S3-based camera and audio experiments for future intelligent interaction.
- **Modular architecture:** Separate firmware for sensing, navigation, and AI-related functionality.

> Development status: Features are being integrated and tested incrementally. Not every planned capability is complete.

## System Architecture

The planned architecture separates high-level processing from motor control.

| Component | Responsibility |
|---|---|
| ESP32-P4 | Main controller and LiDAR processing |
| Arduino / Keyestudio board | Motor control and existing robot functions |
| RPLIDAR C1 | 360° distance measurements |
| IMU and magnetometer | Motion and orientation measurements |
| ESP32-S3 AI Camera | Camera and audio processing experiments |
| 4WD Mecanum chassis | Omnidirectional movement |

### Data Flow

1. The LiDAR collects distance measurements.
2. The ESP32-P4 processes the LiDAR information.
3. Processed sensor information is intended to be communicated to the motor controller.
4. The motor controller operates the mecanum motors.
5. Navigation logic uses available sensor information to support obstacle avoidance.

## Repository Structure

```text
AI-Car/
│
├── firmware/
│   ├── ai_camera/
│   │   ├── ESP32_S3_code.ino
│   │   ├── camera.h
│   │   └── wav_header.h
│   │
│   ├── lidar/
│   │   ├── lidar.ino
│   │   └── lidar_copy_final.ino
│   │
│   └── navigation/
│       ├── RobotCar_Inertial_navigation_LIDAR.ino
│       └── RobotCar_Inertial_navigation_UltraSonic_V2.ino
│
├── hardware/
│
├── docs/
│   └── PROJECT_PLAN.md
│
├── images/
│   └── RobotCar_Inertial_navigationV2_FlowChart.drawio.png
│
├── README.md
├── README.ja.md
└── sketch.yaml
```

## Firmware

### AI Camera

Location: `firmware/ai_camera/`

Contains the ESP32-S3 camera and audio-related firmware.

### LiDAR

Location: `firmware/lidar/`

Contains the standalone LiDAR firmware experiments.

### Navigation

Location: `firmware/navigation/`

Contains the robot navigation sketches, including LiDAR-assisted and ultrasonic-based navigation.

## Navigation Flowchart

The following diagram illustrates the robot's navigation concept.

![Robot Car Navigation Flowchart](images/RobotCar_Inertial_navigationV2_FlowChart.drawio.png)

## Development Environment

The project uses:

- Arduino IDE
- Arduino-ESP32 core
- ESP32-P4 development board
- ESP32-S3 development board
- Arduino / Keyestudio motor controller
- Git and GitHub

The Arduino board configuration and build profiles are documented in `sketch.yaml`.

### Dependencies

The navigation firmware uses libraries including:

- `MecanumCar_v2`
- `ICM20600`
- `AK09918`
- Arduino `Wire`
- Arduino `Servo` (ultrasonic navigation sketch)

Install the required libraries and select the appropriate board before compiling each sketch.

## Project Roadmap

See [PROJECT_PLAN.md](docs/PROJECT_PLAN.md) for the development plan.

Planned development areas include:

- Improving inertial navigation.
- Integrating LiDAR measurements into navigation.
- Improving obstacle detection and avoidance.
- Integrating camera-based perception.
- Developing AI-assisted voice interaction.
- Improving communication between the ESP32-P4 and motor controller.

## Contributing

This is an ongoing robotics development project. Suggestions, testing, and improvements are welcome.

## License

A license has not yet been specified. Please check back for licensing information.
