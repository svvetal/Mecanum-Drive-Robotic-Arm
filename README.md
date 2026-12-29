# Mecanum-drive mobile manipulator

A custom-built robot that drives in any direction on mecanum wheels and carries a servo-driven arm. It runs ROS 2 on a Raspberry Pi, with an ESP32 for the drive motors.

**First Prize, Instructables "All Things Pi" contest.** [Full build guide](https://www.instructables.com/Mecanum-Drive-Robotic-Arm-Manipulator/)

![The robot on turf with ArUco-tagged boxes in front of it](Images/cover_image.jpeg)

## What it does

- **Omnidirectional driving** from a joystick, with commands sent from the Raspberry Pi to the ESP32 over serial.
- **Arm control** by joystick or by inverse kinematics to an x, y, z target.
- **Marker detection** with OpenCV ArUco, with detected IDs shown on a web page.
- **Sensing** from an RPLIDAR A1, a USB camera, an MPU6050 gyro and an optical mouse used to measure displacement.

## Code

| File in `Code Files/` | Purpose |
|---|---|
| `ESP_Raspberry_Interface.py` | ROS 2 node that sends joystick commands to the ESP32 |
| `servo_control.py` | Joystick control of the arm |
| `inverse_kinematics.py` | Moves the arm to a target position |
| `aruco_detect.py` | ArUco detection and web page |
| `mpu_6050.py`, `mouse.py` | Yaw and displacement measurement |
| `camera.launch.py`, `camera_config.py`, `rplidar_a1_launch.py` | Sensor launch files, based on the `usb_cam` and RPLIDAR ROS packages |

Wiring diagrams are in [`Images/`](Images) and the Fritzing sources are in [`fritzing/`](fritzing).
