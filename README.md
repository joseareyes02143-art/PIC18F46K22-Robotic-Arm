# PIC18F46K22 Robotic Arm

**Embedded Systems | Robotics | Digital Signal Processing**

## Overview

This project focuses on the development of a robotic arm controlled by a PIC18F46K22 microcontroller. The system integrates inertial sensors, servo motors and embedded firmware to control the movement of the robotic structure.

The project combines mechanical design, electronic integration and embedded software development.

## Main Features

- PIC18F46K22 microcontroller-based control system.
- MPU6050 inertial measurement sensors.
- Servo motor position control.
- I2C communication for sensor integration.
- UART communication for serial data transmission.
- Push-button-based gripper control.
- Software limits for servo positioning.

## Hardware Components

| Component | Description |
|---|---|
| PIC18F46K22 | Main microcontroller |
| MPU6050 (GY-521) | Inertial measurement sensors |
| Servo motors | Robotic arm movement |
| Push button | Gripper control |
| 3D-printed structure | Mechanical assembly |

## Software and Development Tools

- MPLAB X IDE
- MPLAB Code Configurator (MCC Classic)
- XC8 Compiler
- Embedded C
- Proteus (circuit simulation and testing)
- KiCad

## System Architecture

The PIC18F46K22 acts as the central controller of the robotic arm.

The MPU6050 sensors provide inertial measurements used to estimate the orientation of the robotic structure. The microcontroller processes these measurements and generates the corresponding servo control signals.

The gripper is controlled independently through a push button.

## Communication Protocols

- **I2C:** Communication with MPU6050 sensors and compatible peripherals.
- **UART:** Serial communication and data monitoring.

## Electrical Design

The electrical design of the robotic arm includes the circuit schematic, PCB implementation, and electronic system integration.
The circuit was developed and documented using Proteus and KiCad.

### Proteus Schematic

The Proteus schematic represents the circuit configuration used during the simulation and testing stage of the project.

![Proteus Schematic](../Images/proteus_schematic.png)

The PCB integrates the electronic connections required by the robotic arm control system. Its purpose is to organize the hardware connections and provide a structured interface between the microcontroller and the peripheral components.

### PCB Views

![PCB Implementation1](../Images/PCB.png)

![PCB Implementation2](../Images/PCB_Front.png)

### KiCad Schematic

The KiCad schematic provides an additional representation of the electronic design, allowing the circuit connections and component organization.

![KiCad Schematic](../Images/kicad_schematic.png)

## Mechanical Design

The robotic arm structure was designed and manufactured using 3D printing.

![Robotic Arm Prototype](Images/robotic_arm_3d_model.png)

The assembly integrates the mechanical structure, electronic components and servo actuators.

## Repository Structure

```text
PIC18F46K22-Robotic-Arm/
├── Firmware/
├── Hardware/
├── Documentation/
├── Images/
└── README.md
```

## Project Status

Prototype development and firmware integration.

### Front View
![Front View](Images/robotic_arm_front.jpg)

### Side View
![Side View](Images/robotic_arm_side.jpg)

### Development Setup
![development setup](Images/robotic_arm_development_setup.png)

Additional documentation, hardware diagrams and experimental results will be added as the project evolves.

## Author

Jose Reyes

Mechatronics Engineering Student

## License

License not yet assigned.
