# Hybrid Robot Project (MCE321 Mechatronics Design & Robotics)

## Project Overview

This project, developed for the MCE321 Mechatronics Design and Robotics course, showcases a hybrid robotic platform capable of both manual control and basic autonomous navigation. The robot integrates various sensors and actuators, controlled by an ESP32 microcontroller, to demonstrate fundamental concepts in robotics, including motor control, inverse kinematics for a robotic arm, IMU-based attitude estimation, and reactive obstacle avoidance.

## Key Features

*   **Differential Drive Mobility**: The robot moves using two DC motors, providing agile navigation.
*   **3-DOF Robotic Arm with Gripper**: Equipped with a 3-degree-of-freedom robotic arm and a claw gripper, allowing for manipulation tasks.
*   **PS3 Controller Interface**: Intuitive remote control via a PlayStation 3 controller for both robot mobility and arm manipulation.
*   **Inertial Measurement Unit (IMU)**: Utilizes an MPU6050 sensor for precise orientation tracking (yaw, pitch, roll).
*   **PID Control for Stability**: Implements Proportional-Integral-Derivative (PID) controllers to maintain straight-line movement and achieve accurate rotational turns.
*   **Proximity Sensing**: Integrates an ultrasonic sensor to detect obstacles in its path.
*   **Autonomous Obstacle Avoidance**: In autonomous mode, the robot can detect obstacles, scan its surroundings using a stepper motor and ultrasonic sensor, and find a clear path to navigate around impediments.
*   **Manual and Autonomous Modes**: Seamless switching between direct PS3 control and an autonomous navigation mode.

## Hardware Components

*   **Microcontroller**: ESP32 Development Board
*   **Motor Drivers**: H-bridge drivers (implied by `ledcWrite` and `pinMode` for motor control pins).
*   **DC Motors**: For robot locomotion.
*   **Servomotors**: Three for the robotic arm joints (Alpha, Beta, Gamma) and one for the claw.
*   **Stepper Motor (28BYJ-48)**: Used for scanning the environment with the proximity sensor.
*   **MPU6050 IMU**: For attitude and heading reference.
*   **Ultrasonic Proximity Sensor**: Likely an HC-SR04 or similar, for obstacle detection.
*   **PS3 Controller**: For wireless control input.

## Software Libraries

The project leverages several open-source libraries within the Arduino IDE environment:

*   **`Ps3Controller.h`**: For interfacing with the PS3 controller via Bluetooth.
*   **`ESP32Servo.h`**: Manages servo motor control on the ESP32.
*   **`Stepper_28BYJ_48.h`**: Provides control for the 28BYJ-48 stepper motor.
*   **`Simple_MPU6050.h`**: Facilitates communication and data retrieval from the MPU6050 IMU, including DMP (Digital Motion Processor) capabilities.
*   **`ArduPID.h`**: A flexible PID controller library used for motion stabilization.

## Functionality Details

### Motor Control
The robot employs a differential drive system. `ledcAttach` and `ledcWrite` functions are used to control the speed and direction of the DC motors, enabling fine-grained movement.

### Robotic Arm Control
A 3-DOF arm is controlled by three servos, with an additional servo for the gripper claw. While manual joint control (alpha, beta, gamma angles) is implemented via PS3 buttons, the `armIK` (Inverse Kinematics) function for target-based arm positioning.

### IMU and PID Stabilization
The MPU6050 IMU provides real-time orientation data. This data is fed into two PID controllers:
*   `straight_throttle_pid`: Corrects for deviations from a straight path when moving forward or backward.
*   `target_rotation_pid`: Controls the robot's rotation to achieve and maintain a specific target angle.

### Autonomous Navigation
In autonomous mode, the robot:
1.  Continuously monitors its surroundings using an ultrasonic proximity sensor.
2.  If an obstacle is detected within a threshold, the robot stops.
3.  It then uses the stepper motor to sweep the ultrasonic sensor, mapping nearby distances (`getClearPath`).
4.  Based on the scan, it identifies the clearest path and calculates a target rotation angle.
5.  The `target_rotation_pid` then rotates the robot to face the clear path.
6.  Once oriented, the robot proceeds to move forward.

### Control Modes
*   **Manual Mode (Mode 0)**: PS3 analog sticks control throttle and rotation. PS3 buttons control individual arm joint angles and the gripper.
*   **Autonomous Mode (Mode 1)**: The robot navigates autonomously using its proximity sensor and IMU for obstacle avoidance.

## Setup and Usage

1.  **Libraries**: Ensure all required libraries (`Ps3Controller`, `ESP32Servo`, `Stepper_28BYJ_48`, `Simple_MPU6050`, `ArduPID`) are installed in your Arduino IDE.
2.  **Hardware Connections**: Connect the motors, servos, stepper motor, MPU6050, and ultrasonic sensor to the specified ESP32 pins as defined in the code.
3.  **PS3 Controller Pairing**: Pair your PS3 controller with the ESP32.
4.  **Upload Code**: Compile and upload the `HybridRobot.ino` sketch to your ESP32 board.
5.  **Serial Monitor**: Use the Serial Monitor (9600 baud) for debugging output and to potentially tune PID parameters.

## Future Enhancements

*   Use the `armIK` function for more advanced arm control (e.g., picking up objects at specific coordinates).
*   Develop more sophisticated path planning algorithms beyond simple obstacle avoidance.
*   Integrate visual sensing for object recognition or more complex environmental understanding.
*   Auto-tuning mechanisms for PID parameters.