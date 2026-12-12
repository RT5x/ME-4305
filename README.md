# ME 4305 Term Project | Fall 2026
Author: Adam Ghatta

Link to project portfolio website: <INSERT LINK TO GITHUB PAGES SITE>

System firmware, drivers, and calibration files for a small differential drive line-sensing robot utilizing the STM-32 Nucleo MCU. 

Last Update: December 11, 2026

## Hardware and MCU Wiring

The Romi robot includes an STM32 Nucleo development board, which features an ARM-based microprocessor, multiple general-purpose digital I/O pins, timers, PWM control, and supports both I2C & SPI communication protocols for interfacing with peripheral devices. Two DC gearmotors were used with Texas Instruments DRV8838 motor drivers for motor PWM control. Two magnetic encoders with 3-pole-pair magnetic discs and Hall effect sensors provide 12 counts per revolution (CPR) resolution for the rotation of the motor before the gear reduction. Analog outputs from a 13-Channel, 4mm Pitch QTR-HD-13A Reflectance Sensor Array [Pololu robotics] were connected to STM32 Nucleo ADC input pins for sensing reflectance changes between black and white lines. The Bosch BNO055 IMU is used to collect data for 3D angular velocity, orientation, and acceleration. 
The most recent wiring for MCU GPIO pins and peripheral devices can be found here:
https://cpslo-my.sharepoint.com/:x:/g/personal/aghatta_calpoly_edu/IQDVM8GvdNa3Rbg65H17sf7KAY-dcKs4VrpVhZdf6ycKp9g?e=gZIc0P

## Checkpoint Identifier
The latest checkpoint for the working code can be found under the following Git commit:
- Commit: `6bd7923` as of 12/11/26

## Tasks and Drivers
The source code includes five scheduled tasks. To enable cooperative multitasking, the program is divided into four distinct tasks, each with a specified priority and period. The first two tasks are for the left and right motors, respectively, which have ownership of the motors and encoders and are responsible for reading from the encoders and establishing the conversion from requested velocity to duty cycle for the motors. The next task is the line following task controller, which interfaces with the IR sensor array and IMU and updates wheel velocity setpoints for the motor tasks for closed-loop line following. The user interface task, which has sole ownership of the Virtual COM Port (VCP), and is responsible for processing user input and writing program output to the VCP. The final task is the garbage collector task, which has the lowest priority and performs periodic garbage collection according to its scheduled period. Between these tasks, data is shared in the form of a shared dictionary object [`shared`]. 

## File Purpose List
Table 1 includes a list of the Python source files used in the current implementation. Note that the PC-side automation script `PC_auto_plotter_closed_loop.py` is not required for the system to run on the MCU.

Table 1. List of Required Python Source Files and their Purpose
| Source File Name | Purpose | 
| --- | --- | 
|`motor.py`| Low-level DC motor driver. Used to control motor driver input pins and enable abstraction of motor control in the motor control tasks.  |
|`encoder.py`| Low-level magnetic encoder driver. Used to read quadrature encoder output and calculate velocity and position from encoder counts.|
|`taskuser.py`|User interface task. Used to process user inputs to start motor tests, coordinate logic, and provide output to the VCP following successful test execution. |
|`taskmotor.py`|Motor interface task. Used to disable, enable, set PWM duty cycles for both DC motors, and read from the encoders using the low-level drivers. Generates lists of time, position, voltage, and velocity data for each run. |
|`main.py`|Main program. Responsible for initializing motor, sensor, IMU, and encoder objects used in each task, loading the IMU & line calibration files, profiling tasks upon program completion, and running a cooperative priority scheduler to schedule tasks according to their periods and priorities. |
|`taskline.py`|Line following task. Responsible for using / processing data from the IR sensor array and implementing a proportional controller to update motor velocity setpoints based on computed centroids for the lateral position.|
|`linesensor.py`|Line sensor driver which interfaces with the IR sensor to read analog outputs and calibrate the array. Uses the calibration tools from line_calibration.py to save and load calibration data. |
|`line_calibration.py`|Line calibration helper script. Includes methods for computing the centroid of the lateral position based on IR sensor measurements and loading, validating, and saving calibration data. Used in linesensor.|
|`closedloop.py`|Closed-loop proportional-integral (PI) motor controller. Responsible for providing motor voltage actuation control signals based on the current angular velocity and setpoint.  Implements anti-windup for integral action and enforces voltage saturation limits. Used in taskmotor for inner-loop motor speed control. |
|`imu.py`|IMU driver. Responsible for initializing I2C communication with the BNO055 IMU, reading registers, reporting euler angles, angular velocity vectors, and 3-axis accelerations vector from the IMU. Also used to initiate the IMU calibration sequence.|
|`charcheck.py`|Python file for input validation for PWM duty cycle, proportional gain, integral gain, line-following gain, and desired velocity setpoint. |

## Setup and Startup Instructions
Begin by activating the power "ON" switch on the power distribution board. To connect to the MCU, use a USB Type-B cable on the Shoe of Brian PCB USB input. The MCU uses COM4 at 115200 baud. To upload files to the board, locate the `PYBFLASH` drive once connected via USB and drop required files in the folder. Connect to the VCP through PuTTY, with Serial COM port selected. Perform a soft reset of the board (CTRL+D) to run the loaded `main.py` on the board. 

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
The tasks use a shared dictionary for shared data. The data stored in `shared` and their default values are listed below:

`"requested_effort": 0.0 # Open-loop duty cycle [%]`

`"request_right": False # Request step response from right motor`

`"request_left": False # Request step response from left motor`

`"test_complete": False # Boolean indicating a test has completed`

`"reset_test": None # Boolean indicating request to reset the test`

`"motor_voltage": 0.0 # Applied motor voltage [V]`

`"steady_state_velocity": 0.0 # Wheel velocity [rad/s]`

`"interrupt_request": False # Boolean indicating interrupt request`

`"velocity_values": [0] * n_samples # Recorded wheel velocities during step response [rad/s]`

`"position_values": [0] * n_samples # Recorded wheel positions during step response [rad]`

`"time_values": [0] * n_samples # Recorded elapsed time during step response [ms]`

`"pause_test": False # Boolean indicating a request to pause the current test`

`"exit": False # Boolean indicating request to exit current test`

`"requested_setpoint": 0.0 # Wheel angular velocity reference value [rad/s]`

`"setpoint_left": 0.0 # Left wheel velocity setpoint [rad/s]`

`"sepoint_right": 0.0 # Right wheel velocity setpoint [rad/s]`

`"Kp": 0.0 # Proportional gain for motor control [V/(rad/s)]`

`"Ki": 0.0, # Integral gain for motor control [V/rad]`

`"voltage_values": [0.0] * n_samples # Requested motor voltages [V]`

`"setpoint_values": [0.0] * n_samples # Requested wheel angular velocity setpoints [rad/s]`

`"test_status": "idle" # Indicator for test status`

`"open_loop": None # Boolean indicating whether to run motors in open-loop mode`

`"closed_loop": None # Booleam indicating whether to run motors in closed-loop mode`

`"error_values": [0.0] * n_samples, # Closed-loop angular velocity errors [rad/s]`

`"Kp_line": 0.0 # Line following gain [(rad/s)/mm]`

`"white": [0]*13 # Line sensor white channels`

`"black": [0]*13 # Line sensor black channels`

`"setpoint_delta": 0.0 # Wheel angular velocity setpoint delta [rad/s]`

`"request_line_follow": False # Boolean indicating a request for line following`

`"stop_line_follow": False # Boolean indicating a request to stop line following`

`"line_time_values": [0] * n_samples_line_following # Elapsed time for line following [ms]`

`"line_centroid_values": [0] * n_samples_line_following # Computed centroids for line following [mm]`

`"n_max_line": n_samples_line_following # Maximum number of samples to collect during line following test`

`"setpoint_delta": 0.0 # Wheel angular velocity setpoint delta [rad/s]`

`"n_collected_line": 0, # Number of centroids logged for line following`

`"imu_calibration_offsets": imu_calibration_offsets`

`"Kp_omega": 0.5 # Yaw-rate closed-loop controller gain [(rad/s)/(rad/s)]`

 `"forward_speed_request": 0.0 # Requested longitudinal velocity [m/s]`

`"lane_change_yaw_rate": 0.0 # Yaw rate setpoint for turn request [rad/s]`

`"request_lane_change": False # Boolean indicating a request to lane change`

`"lane_change_complete": False # Boolean indicating lane change complete`

`"lane_change_midpoint_reached": False # Boolean indicating halfway through lane change`

`"lane_change_in_progress": False # Boolean indicating lane change in progress`

`"omega_L": 0.0, # Left wheel measured angular velocity [rad/s]`

`"omega_R": 0.0, # Right wheel measured angular velocity [rad/s]`

`"d_perp": 0.0, # IMU estimate of perpendicular distance traveled [m]`

`"v_hat":0.0, # Computed forward speed estimate [m/s]`

`"meas_yaw": 0.0, # Measured IMU yaw rate [rad/s]`

`"meas_heading": 0.0 # Measured IMU heading [rad]`

## Tested Behaviors and Known Failures
The line following, lane changing (constant turn radius, 200mm distance), in-place pivot, and course traversal have been verified as fully functional as of the latest commit checkpoint. At this point, the black bar can be detected at wheel speeds up to 10 rad/s, with a maximum overshoot distance of ~70mm at this speed once the bar is detected by the line sensors. Additional timing optimization may help reduce the overshoot or stopping distance. 

