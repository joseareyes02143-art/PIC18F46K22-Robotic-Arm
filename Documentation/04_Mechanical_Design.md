# 04 - Mechanical Design

## 1. Introduction

The mechanical subsystem consists of the structural components that form the robotic arm.

The structure was designed using SolidWorks and manufactured through 3D printing. Its geometry provides the mechanical support required for the installation of the servo motors and the movement of the different sections of the arm.

## 2. CAD Design

The mechanical components were modeled in SolidWorks.

The original SolidWorks files are included in the repository to preserve the editable design, while STEP files are provided as a neutral format for compatibility with other CAD applications.

### 2.1 CAD Resources

The mechanical design files are organized as follows:

```text
Hardware/
└── CAD/
    ├── Native_SolidWorks/
    └── Step/
```

- **Native SolidWorks:** Original editable part and assembly files.
- **STEP:** Neutral CAD models for visualization, exchange, and further engineering work.

## 3. Mechanical Structure

The robotic arm consists of interconnected structural components that support the actuators and provide the required movement.

The mechanical assembly includes:

- Base structure.
- Arm links and connecting elements.
- Servo motor mounting sections.
- Gripper mechanism.
- Mechanical fasteners and assembly components.

The final component names and their individual functions can be added as the mechanical documentation is expanded.

## 4. 3D Printing and Manufacturing

The structural components were manufactured using 3D printing.

This manufacturing method allowed the physical parts to be produced directly from the CAD models and assembled into the robotic prototype.

The manufacturing process should consider:

- Part dimensions and tolerances.
- Material selection.
- Printing orientation.
- Layer adhesion.
- Mechanical strength.
- Mounting and fastening requirements.

The specific printing material, layer height, infill percentage, and other manufacturing parameters should be included once confirmed.

## 5. Mechanical Assembly

The mechanical assembly integrates the printed components with the servo actuators and the electronic control system.

The servo motors provide the actuation required for the movement of the robotic arm joints.

The gripper mechanism provides the functionality required to grasp and release objects.

## 6. Mechanical Design Considerations

The design and assembly process considers the following aspects:

- Structural stability.
- Servo motor mounting.
- Joint alignment.
- Mechanical range of motion.
- Cable routing.
- Interference between moving components.
- Accessibility for maintenance.

Software-defined servo positioning limits also help reduce the possibility of commanding movements beyond the intended mechanical range.

## 7. Mechanical Design Resources

The CAD models are available in the repository under:

`Hardware/CAD/`

The SolidWorks files preserve the original editable designs, while STEP files allow the geometry to be opened in other CAD applications.

## 8. Prototype

The assembled robotic arm represents the physical implementation of the mechanical design.

Photographs and additional assembly details are available in the main project README and the `Images/` directory.