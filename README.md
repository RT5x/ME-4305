## ME 4305 Term Project | Fall 2026

Team: mecha13

Members: Adam Ghatta and Alvey Jardines 

System firmware, drivers, and calibration files for a small differential drive line-sensing robot utilizing the STM-32 Nucleo MCU and external sensors for obstacle avoidance and autonomous navigation. 

Link to project portfolio website: https://rt5x.github.io/ME4305_TermProject.github.io/

Last Update: December 18, 2026

## Project Overview

This project focuses on the development and programming of a small differential-drive robot used to perform autonomous navigation through a pre-defined track. The robot is capable of line following, obstacle avoidance, advanced maneuvers, in-place pivoting, lane changing, and distance tracking. The project strategy implementation, hardware & sensors used, and firmware overview are described in further detail below.

## Hardware and MCU Wiring

The Romi robot includes an STM32 Nucleo development board, which features an ARM-based microprocessor, multiple general-purpose digital I/O pins, timers, PWM control, and supports both I2C & SPI communication protocols for interfacing with peripheral devices. Two DC gearmotors with Texas Instruments DRV8838 motor drivers were used with PWM control for chassis motion. Two magnetic encoders with 3-pole-pair magnetic discs and Hall effect sensors provide 12 counts per revolution (CPR) resolution for the rotation of the motor before the gear reduction. Analog outputs from a 13-Channel, 4mm Pitch QTR-HD-13A Reflectance Sensor Array [Pololu robotics] were connected to STM32 Nucleo ADC input pins for sensing reflectance changes between black and white lines. The Bosch BNO055 IMU is used to collect data for 3D angular velocity, orientation, and acceleration. The HC-SR04 ultrasonic sensor was implemented to detect distance to the wall for obstacle avoidance in the parking garage.
The most recent wiring for MCU GPIO pins and peripheral devices can be found here:
https://cpslo-my.sharepoint.com/:x:/g/personal/aghatta_calpoly_edu/IQDVM8GvdNa3Rbg65H17sf7KAY-dcKs4VrpVhZdf6ycKp9g?e=gZIc0P

## Checkpoint Identifier
The latest checkpoint for the working code can be found under the following Git commit:
- Commit: `721536d` as of 12/12/26

## Tasks and Drivers
To enable cooperative multitasking, the program is divided into five distinct tasks, each with a specified priority and period. The first two tasks are for the left and right motors, respectively, which have ownership of the motors and encoders and are responsible for reading from the encoders and establishing the conversion from requested velocity to duty cycle for the motors. The next task is the line following task controller, which interfaces with the IR sensor array and IMU and updates wheel velocity setpoints for the motor tasks for closed-loop line following. The wall detection task has ownership of the Ultrasonic sensor and is used to measure distance to the wall while in the parking garage. The final task is the garbage collector task, which has the lowest priority and performs periodic garbage collection according to its scheduled period. Between these tasks, data is shared in the form of a shared dictionary object [`shared`]. 

## Python Source Code
Table 1 includes a list of the Python source code used on the board for the final project implementation.

Table 1. List of Required Python Source Files and their Purpose
| Source File Name | Purpose | 
| --- | --- | 
|`motor.py`| Low-level DC motor driver. Used to control motor driver input pins and enable abstraction of motor control in the motor control tasks.  |
|`encoder.py`| Low-level magnetic encoder driver. Used to read quadrature encoder output and calculate velocity and position from encoder counts.|
|`taskmotor.py`| Motor interface task. Used to disable, enable, set PWM duty cycles for both DC motors, and read from the encoders using the low-level drivers. Responsible for course navigation logic and motor state transitions.  |
|`main.py`|Main program. Responsible for initializing motor, sensor, IMU, and encoder objects used in each task, loading the IMU & line calibration files, profiling tasks upon program completion, and running a cooperative priority scheduler to schedule tasks according to their periods and priorities. |
|`taskline.py`|Line following task. Responsible for using / processing data from the IR sensor array and implementing a proportional controller to update motor velocity setpoints based on computed centroids for the lateral position.|
|`linesensor.py`|Line sensor driver which interfaces with the IR sensor to read analog outputs and calibrate the array. Uses the calibration tools from `line_calibration.py` to save and load calibration data. |
|`line_calibration.py`|Line calibration helper script. Includes methods for computing the centroid of the lateral position based on IR sensor measurements and loading, validating, and saving calibration data. Used in linesensor.|
|`closedloop.py`|Closed-loop proportional-integral (PI) motor controller. Responsible for providing motor voltage actuation control signals based on the current angular velocity and setpoint.  Implements anti-windup for integral action and enforces voltage saturation limits. Used in taskmotor for inner-loop motor speed control. |
|`imu.py`|IMU driver. Responsible for initializing I2C communication with the BNO055 IMU, reading registers, reporting euler angles, angular velocity vectors, and 3-axis acceleration vectors from the IMU. Also used to initiate the IMU calibration sequence.|
|`UltraSonic.py`| Low-level driver for the HC-SR04 Ultrasonic sensor. Used to periodically sample the Ultrasonic sensor and return computed distances to the motor task for obstacle avoidance.  |
|`observer.py`| Tuned augmented disturbance observer used for estimating motor velocity for closed-loop motor control. |

## Setup and Startup Instructions
Begin by activating the power "ON" switch on the power distribution board. To connect to the MCU, use a USB Type-B cable on the Shoe of Brian PCB USB input. The MCU uses the COM4 serial port at 115200 baud. To upload files to the board, locate the `PYBFLASH` drive once connected via USB and drop required files in the folder. Connect to the VCP through PuTTY, with Serial COM port selected. Perform a soft reset of the board (CTRL+D) to run the loaded `main.py` on the board. 

## Required Firmware & Libraries

A local Python installation is required for use of PC-side scripts. Use 64-bit Python 3.14 on Windows. 
Common Python libraries such as `math` and `time` are required as imports for several tasks. 
The frozen firmware used on the Nucleo STM32-L476RG MCU is derived from the ME 4305 course firmware, which includes `cotask.py` and `taskgarbage.py`. The latest course firmware can be found here: https://github.com/charlierefvem/micropython/tree/0fb3ace4b8f3e4f44ae91eea271393f8688171d3/ports/stm32/boards/NUCLEO_L476RG

## Required Calibration and Settings
The following calibration files are required for operation of the line following program:

1. `line_calibration.json`
2. `imu_calibration.json`

If these files are not present on the board, the program in `main.py` will prompt the user to complete the calibration sequences defined in `line_calibration.py` and `imu.py`. 

## Task and Driver Interfaces (Shared Variables)
The tasks use a shared dictionary for shared data. The data stored in `shared` and their default values upon initialization are listed in Table 2:

| Share Variable | Default Value | Description |
| --- | --- | --- |
| `motor_voltage` | `0.0` | Applied motor voltage [V] |
| `steady_state_velocity` | `0.0` | Wheel velocity [rad/s] |
| `interrupt_request` | `False` | Boolean indicating an interrupt request |
| `requested_setpoint` | `9.0` | Wheel angular velocity reference value [rad/s] |
| `requested_setpoint_lc` | `10.0` | Lane change setpoint [rad/s] |
| `requested_setpoint_lf` | `10` | Line following setpoint [rad/s] |
| `Kp` | `0.6` | Proportional gain [V/(rad/s)] |
| `Ki` | `6.0` | Integral gain [V/rad] |
| `test_status` | `"idle"` | Indicator for test status |
| `Kp_line` | `0.25` | Line following gain [(rad/s)/mm] |
| `Ki_line` | `1.0` | Line following integral gain [(rad/s)/(mm*s)] |
| `white` | `[0]*13` | Line sensor white channels |
| `black` | `[0]*13` | Line sensor black channels |
| `setpoint_delta` | `0.0` | Wheel angular velocity delta [rad/s] |
| `request_line_follow` | `False` | Boolean indicating a request for line following |
| `stop_line_follow` | `False` | Boolean indicating a request to stop line following |
| `setpoint_delta` | `0.0` | Wheel angular velocity setpoint delta [rad/s] |
| `imu_calibration_offsets` | `imu_calibration_offsets` | Stored offsets for the accelerometer axes after calibrating the IMU. |
| `Kp_omega` | `0.6` | Yaw-rate feedback controller gain [(rad/s)/(rad/s)] |
| `forward_speed_request` | `0.0` | Requested longitudinal velocity [m/s] |
| `lane_change_yaw_rate` | `-4.0` | Yaw rate setpoint for turn request [rad/s] |
| `request_lane_change` | `False` | Boolean indicating a request to lane change |
| `lane_change_complete` | `False` | Boolean indicating lane change is complete |
| `lane_change_midpoint_reached` | `False` | Boolean indicating the lane-change midpoint was reached |
| `lane_change_in_progress` | `False` | Boolean indicating lane change is in progress |
| `omega_L` | `0.0` | Left wheel measured angular velocity [rad/s] |
| `omega_R` | `0.0` | Right wheel measured angular velocity [rad/s] |
| `d_perp` | `0.0` | IMU estimate of perpendicular distance traveled [m] |
| `v_hat` | `0.0` | Computed forward speed estimate [m/s] |
| `meas_yaw` | `0.0` | Measured IMU yaw rate [rad/s] |
| `heading_start` | `0.0` | Measured initial heading [radians] |
| `delta_psi` | `0.0` | Measured change in heading [radians] |
| `meas_heading` | `0.0` | Measured current heading [radians] |
| `pivot_angle` | `0.0` | Requested pivot angle [rad] |
| `pivot_requested` | `False` | Boolean indicating a pivot request |
| `pivot_complete` | `False` | Boolean indicating pivot completion |
| `detect_wall` | `False` | Boolean indicating a request to detect a wall |
| `wall_detected` | `False` | Boolean indicating a wall was detected |
| `half_bar_detected` | `False` | Boolean indicating a half bar was detected |
| `black_bar_detected` | `False` | Boolean indicating a black bar was detected |
| `white_detected` | `False` | Boolean indicating white was detected |
| `pivot_in_progress` | `False` | Boolean indicating a pivot is in progress |
| `Kp_pivot` | `15` | Pivot speed control gain [(rad/s)/rad] |
| `Ki_pivot` | `1` | Pivot integral gain [(rad/s)/(rad*s)] |
| `requested_pivot_angle` | `0.0` | Requested pivot angle [rad] |
| `loop_entered` | `False` | Boolean indicating the loop has been entered |
| `pivot_done_left` | `True` | Boolean indicating the left pivot is complete |
| `pivot_done_right` | `True` | Boolean indicating the right pivot is complete |
| `loop_initial_heading` | `0.0` | Initial heading for entering the loop [rad] |
| `course_initial_heading` | `0.0` | Initial heading establishing the course horizontal axis [rad] |
| `t_white` | `0.0` | Elapsed time for detected white background during line following [ms] |
| `omega_L_est` | `0.0` | Estimated left wheel angular velocity [rad/s] |
| `omega_R_est` | `0.0` | Estimated right wheel angular velocity [rad/s] |
| `loop_angle` | `0.0` | Accumulated heading through the loop [radians] |
| `loop_complete` | `False` | Boolean indicating loop traversal is complete |

## Tested Behaviors and Known Limitations
Line following, lane changing (constant turn radius, 200mm lateral distance), in-place pivoting, and complete course traversal (CP#0 - CP#8) have been verified as fully functional as of the latest commit checkpoint. At this point, the black bar can be detected at wheel speeds up to 11 rad/s, with a maximum overshoot distance of ~70mm at this speed once the bar is detected by the line sensors. Additional timing optimization may help reduce the overshoot or stopping distance at higher speeds.

## Demonstration Videos
Recorded videos for several complete trial runs using the published source code can be found in the following Drive folder: https://drive.google.com/drive/folders/1YEgXSyf1Bh8eXgcmAbCSQ2Z4_ichedns?usp=sharing


