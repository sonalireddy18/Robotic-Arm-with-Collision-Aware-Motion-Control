# Robotic Arm with Collision-Aware Motion Control

An Arduino-based robotic arm with a Python dashboard for controlling joint movements, visualizing the arm in 3D, and preventing unsafe movements using software-based collision detection.

## Overview

This project implements a 3-DOF robotic arm using an Arduino Uno and three SG90 servo motors. A Python-based GUI allows users to control the arm, monitor its position, and define restricted regions in a virtual 3D workspace.

Before executing a movement, the system checks whether the proposed trajectory intersects an obstacle. If the direct path is unsafe, it attempts an alternative Lift–Rotate–Lower trajectory.

## Features

- Manual and keyboard-based robotic arm control.
- Real-time 3D visualization of the robotic arm.
- Forward kinematics for calculating the arm-tip position.
- User-defined virtual 3D obstacles.
- Collision detection and unsafe movement rejection.
- Alternative waypoint-based trajectory planning.
- Serial communication between Arduino and Python.
- Smooth servo movement.

## Technologies Used

**Hardware**
- Arduino Uno
- 3 × SG90 Servo Motors
- Breadboard and Jumper Wires
- Cardboard Robotic Arm Structure

**Software**
- Embedded C++
- Python
- Tkinter
- PySerial
- Arduino Framework
- PlatformIO

## System Architecture

The system consists of three main components:

1. **Mechanical Unit:** Robotic arm structure and servo motors.
2. **Embedded Control Unit:** Arduino Uno handles motor control, command processing, and collision validation.
3. **Software Unit:** Python dashboard provides user controls, serial communication, and 3D visualization.

## How It Works

1. Connect the Arduino Uno to the computer.
2. Launch the Python dashboard.
3. Select the appropriate serial port and connect.
4. Adjust joint angles using the dashboard or keyboard.
5. Configure a restricted 3D obstacle region.
6. The Arduino validates the requested movement.
7. Safe movements are executed smoothly.
8. If the direct path is unsafe, the system attempts a Lift–Rotate–Lower alternative trajectory.
9. The dashboard displays the updated position and movement status.

## Installation and Setup

### 1. Clone the Repository

```bash
git clone <YOUR_REPOSITORY_URL>
cd <YOUR_PROJECT_FOLDER>
```

### 2. Install Python Dependencies

```bash
pip install pyserial
```

Tkinter is generally included with standard Python installations.

### 3. Upload Arduino Firmware

- Open the Arduino firmware project in VS Code with PlatformIO.
- Connect the Arduino Uno.
- Build and upload the firmware.

### 4. Run the Python Dashboard

```bash
python <dashboard_filename>.py
```

Select the Arduino serial port and connect to start controlling the robotic arm.

## Limitations

- Limited movement due to the three-servo configuration.
- SG90 motors have limited torque and payload capacity.
- Collision detection is software-based and does not use physical obstacle sensors.
- Alternative trajectory planning uses predefined waypoints.
- Dynamic obstacle detection is not implemented.

## Future Improvements

- Integration of ultrasonic or infrared obstacle sensors.
- Advanced path-planning algorithms such as A* and RRT.
- Inverse kinematics.
- Stronger mechanical structure and higher-torque motors.
- Automated pick-and-place functionality.
- Wireless robotic arm control.

## Team Members

- **Maddi Sonali Reddy**
- **Sanjana M**

---

**Developed as part of the Digital Systems and Microprocessors (EC4101) course.**
