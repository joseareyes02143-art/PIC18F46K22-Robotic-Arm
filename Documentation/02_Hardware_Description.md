# 02 - Hardware Description

## 1. Introduction

The hardware subsystem provides the electrical and electronic infrastructure required for the operation of the robotic arm.

It includes the main microcontroller, inertial measurement sensors, servo motors, user input devices, and the custom electronic circuit.

## 2. Main Electronic Components

| Component | Function |
|---|---|
| PIC18F46K22 | Main processing and control unit |
| MPU6050 (GY-521) | Acceleration and angular velocity measurement |
| Servo motors | Mechanical actuation |
| Push button | Gripper control input |
| Custom PCB | Electronic interconnection and hardware integration |

## 3. Microcontroller

The PIC18F46K22 is responsible for coordinating the system operation.

Its main tasks include:

- Acquiring sensor measurements.
- Processing inertial data.
- Generating servo control signals.
- Reading the gripper push button.
- Managing serial communication.

## 4. Inertial Measurement Sensors

The MPU6050 is a six-axis inertial measurement unit that integrates a three-axis accelerometer and a three-axis gyroscope.

The sensors communicate with the microcontroller through the I2C interface.

The acquired measurements are used to estimate the orientation of the robotic structure.

## 5. Servo Motors

Servo motors are used as actuators for the robotic arm joints.

The microcontroller generates control signals to command the desired servo positions.

Software-defined positioning limits are used to restrict the operating range.

The final servo pin assignments and mechanical operating ranges should be documented according to the implemented hardware revision.

## 6. User Input

A push button provides direct control of the gripper.

The implemented behavior is:

- Pressed: close the gripper.
- Released: open the gripper.

## 7. Electronic Design

The electronic circuit was developed using Proteus and KiCad.

### 7.1 Proteus Design

Proteus was used to represent and simulate the electronic circuit configuration.

The schematic provides a reference for the connections between the microcontroller and the associated electronic components.

### 7.2 KiCad Design

KiCad was used for electronic design documentation and PCB development.

The project files are stored in:

`Hardware/Electronics/KiCad_Files/`

The original KiCad project should include the schematic, PCB layout, and project configuration files.

### 7.3 PCB Implementation

The custom PCB organizes the electrical connections required by the control system.

The physical board should be inspected to verify component placement, soldering quality, connector orientation, and electrical continuity.

## 8. Hardware Connections

Complete the following table with the final connections used in the physical prototype.

| Peripheral | PIC18F46K22 Connection | Interface |
|---|---|---|
| MPU6050 SDA | To be specified | I2C |
| MPU6050 SCL | To be specified | I2C |
| Servo motors | To be specified | PWM/control signal |
| Push button | To be specified | Digital input |
| UART TX | To be specified | UART |
| UART RX | To be specified | UART |

The connection table must match the final PCB and firmware configuration.

## 9. Power Supply Considerations

The power distribution system must provide suitable voltage and current levels for the microcontroller, sensors, and servo motors.

Servo motors can draw significant current during movement or mechanical loading. Their power requirements must therefore be considered separately from the microcontroller supply.

A common ground reference must be maintained between the control electronics and the actuator supply when required by the circuit configuration.

The final supply voltages and current ratings should be documented after measuring and verifying the implemented system.

## 10. Hardware Verification

The following checks are recommended before operating the complete robotic arm:

- Verify supply voltage levels.
- Inspect PCB solder joints and connections.
- Check I2C communication with the MPU6050 modules.
- Verify servo signal connections.
- Test the push-button input.
- Confirm common ground connections.

Detailed test observations are presented in `05_Testing_and_Results.md`.