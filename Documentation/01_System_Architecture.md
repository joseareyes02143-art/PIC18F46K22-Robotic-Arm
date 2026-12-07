# 01 - System Architecture

## 1. Introduction

The robotic arm is an embedded mechatronic system designed to control the movement of a mechanical structure using a PIC18F46K22 microcontroller.

The system integrates inertial sensors, servo actuators, electronic hardware, and embedded software. These elements work together to acquire motion-related measurements and generate the corresponding actuator control signals.

## 2. General Architecture

The PIC18F46K22 operates as the central control unit. It manages communication with the sensors, processes the acquired measurements, and generates the signals required to control the servo motors.

The system can be divided into the following functional blocks:

- **Processing unit:** PIC18F46K22 microcontroller.
- **Sensing subsystem:** MPU6050 inertial measurement sensors.
- **Actuation subsystem:** Servo motors responsible for mechanical movement.
- **User input:** Push button for gripper operation.
- **Communication interfaces:** I2C and UART.
- **Mechanical subsystem:** 3D-printed robotic arm structure.

## 3. System Operation

### 3.1 Sensor Acquisition

The MPU6050 modules provide acceleration and angular velocity measurements through the I2C communication interface.

These measurements are used by the microcontroller to estimate the orientation of the corresponding sections of the robotic structure.

### 3.2 Data Processing

The PIC18F46K22 receives and processes the sensor measurements. The resulting orientation information is used to determine the desired positions of the servo actuators.

### 3.3 Actuator Control

Servo motors provide the movement required by the robotic arm joints.

Software-defined positioning limits are incorporated to restrict the commanded servo positions and reduce the possibility of mechanical interference.

### 3.4 Gripper Operation

The gripper is controlled independently through a push button.

- Button pressed: the gripper closes.
- Button released: the gripper opens.

## 4. Communication Interfaces

The system uses the following communication protocols:

| Interface | Purpose |
|---|---|
| I2C | Communication with MPU6050 sensors |
| UART | Serial communication and system monitoring |

## 5. Functional Diagram

The following diagram represents the general relationship between the main system components.

```text
       MPU6050 Sensors
              |
             I2C
              |
              v
       PIC18F46K22
              |
       Data Processing
              |
       Servo Control
              |
              v
        Servo Motors
              |
              v
       Robotic Arm

      Push Button
           |
           v
     Gripper Control

       PIC18F46K22
              |
             UART
              |
              v
      Serial Monitoring
```

## 6. System Integration

The mechanical, electronic, and software subsystems are integrated into a single robotic prototype.

The microcontroller coordinates the sensing and actuation processes, while the mechanical structure provides the physical degrees of movement.

## 7. Development Considerations

The system design considers the following aspects:

- Reliable communication with inertial sensors.
- Stable servo control signals.
- Software positioning limits.
- Proper electrical power distribution.
- Mechanical movement without interference.
- Modular firmware organization.

Further implementation details are presented in the hardware and firmware documentation.