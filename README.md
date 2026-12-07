# PIC18F46K22 Robotic Arm

**Mechatronics Engineering | Embedded Systems | Robotics**

## Overview

This project involves the design and development of a robotic arm controlled by a PIC18F46K22 microcontroller. It integrates inertial measurement sensors, servo motors, electronic hardware, and embedded firmware to achieve controlled movement of the robotic structure.

The development combines mechanical design, electronic circuit design, PCB implementation, and embedded software programming. The main objective is to integrate these disciplines into a functional robotic prototype.

## Main Features

- PIC18F46K22-based embedded control system.
- MPU6050 inertial measurement sensors for orientation monitoring.
- Servo motor control for robotic arm articulation.
- I2C communication for sensor integration.
- UART communication for serial data transmission and monitoring.
- Push-button-based gripper operation.
- Software-defined servo positioning limits.
- Custom-designed and 3D-printed mechanical structure.
- Custom electronic circuit and PCB design.

## Hardware Components

| Component | Function |
|---|---|
| PIC18F46K22 | Main processing and control unit |
| MPU6050 (GY-521) | Inertial measurement and orientation sensing |
| Servo motors | Robotic arm joint actuation |
| Push button | Gripper opening and closing control |
| Custom PCB | Electronic interconnection and hardware integration |
| 3D-printed components | Mechanical structure and assembly |

## Software and Development Tools

The project was developed using the following software and engineering tools:

- **MPLAB X IDE:** Embedded software development environment.
- **MPLAB Code Configurator (MCC Classic):** Peripheral configuration and code generation.
- **MPLAB XC8 Compiler:** C compiler for PIC microcontrollers.
- **Embedded C:** Firmware development.
- **Proteus:** Electronic circuit simulation and testing.
- **KiCad:** Electronic schematic and PCB design.
- **SolidWorks:** Mechanical modeling and 3D design.

## System Architecture

The PIC18F46K22 operates as the central processing unit of the robotic arm, coordinating sensor measurements, actuator commands, and user interaction.

The MPU6050 sensors provide acceleration and angular velocity measurements. These signals are processed by the microcontroller to estimate the orientation of the robotic structure and determine the corresponding servo motor positions.

The servo motors act as the mechanical actuators responsible for positioning the different sections of the arm. The gripper operates independently through a push button, allowing the user to control its opening and closing.

The system also incorporates serial communication for peripheral integration and monitoring.

## Communication Protocols

The system uses the following communication interfaces:

- **I2C:** Communication with the MPU6050 sensors.
- **UART:** Serial data transmission for system monitoring and debugging.

## Electrical Design

The electronic system was designed to provide the necessary connections between the microcontroller, sensors, actuators, and peripheral devices.

The circuit design process included schematic development, simulation, and PCB implementation using Proteus and KiCad.

### Proteus Schematic

The Proteus schematic represents the electronic circuit configuration used during the simulation and verification stage of the project. It provides a reference for the connections between the microcontroller and the main electronic components.

![Proteus Schematic](Images/proteus_schematic.png)

### PCB Implementation

A custom PCB was designed to organize the electronic connections and provide a structured hardware interface for the robotic arm control system.

The following images show different views of the developed PCB.

![PCB](Images/PCB.png)

![PCB Front](Images/PCB_Front.png)

### KiCad Schematic

The KiCad schematic provides an additional representation of the electronic design. It allows the circuit connections, component organization, and hardware configuration to be reviewed and modified.

![KiCad Schematic](Images/kicad_schematic.jpg)

## Mechanical Design

The mechanical structure of the robotic arm was modeled using SolidWorks and manufactured through 3D printing.

The design incorporates the structural components required for the assembly and integration of the servo actuators, allowing the different sections of the robotic arm to move.

The original CAD files and STEP models are included in the repository to facilitate design review, modification, and reuse.

![Robotic Arm 3D Model](Images/robotic_arm_3d_model.png)

## Project Gallery

The following images show the physical prototype and different stages of its development.

### Front View

![Front View](Images/robotic_arm_front.jpg)

### Side View

![Side View](Images/robotic_arm_side.jpg)

### Development Setup

![Development Setup](Images/robotic_arm_development_setup.png)

## Repository Structure

```text
PIC18F46K22-Robotic-Arm/
├── Firmware/
│   └── PIC18F46K22-Robotic-Arm.X/
├── Hardware/
│   ├── CAD/
│   │   ├── Native_SolidWorks/
│   │   └── Step/
│   └── Electronics/
│   │   └── KiCad_Files/
├── Documentation/
├── Images/
└── README.md
```

## Project Status

**Current stage: Prototype development and system integration.**

The robotic arm has been mechanically assembled, and the embedded control system was development and testing.

Current work focuses on sensor integration, servo positioning, electronic hardware verification, and overall system operation.

Additional technical documentation, experimental results, and implementation details will be included as the project progresses.

## Author

**Jose Reyes**

Mechatronics Engineering Student

## License

License not yet assigned.
