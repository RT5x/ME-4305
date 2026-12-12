# ME 4305 Term Project
# main.py 
# Authors: Adam Ghatta and Alvey Jardines

# Imports
import pyb
from motor import Motor
import taskwall
from pyb import Pin, Timer, I2C
import encoder
import taskmotor
import cotask
from linesensor import LineSensor
import taskline
from imu import BNO055
import struct
from gc import enable
from struct import calcsize, unpack_from
from time import sleep
import os
import taskgarbage
import sys


def main(): 
    imu_calibrated = False
    
    # Create the driver and task objects
    pwm_tim = Timer(2, freq=20_000)
    left_motor = Motor(Pin.cpu.A15, Pin.cpu.C10, Pin.cpu.C12, pwm_tim, 1)
    right_motor = Motor(Pin.cpu.B3, Pin.cpu.B2, Pin.cpu.B12, pwm_tim, 2)
    left_motor.disable()
    right_motor.disable()
    # Create encoder objects
    tim_1 = pyb.Timer(1, period=0xFFFF, prescaler = 0)
    tim_3 = pyb.Timer(3, period=0xFFFF, prescaler = 0)
    Encoder_Left = encoder.Encoder(tim_1, pyb.Pin.cpu.A8, pyb.Pin.cpu.A9)
    Encoder_Right = encoder.Encoder(tim_3, pyb.Pin.cpu.B4, pyb.Pin.cpu.B5)
    # Initialize I2C communication with IMU
    i2c = pyb.I2C(1, I2C.CONTROLLER)
    imu = BNO055(i2c, "IMU", "Sensor_+X_left|sensor_+Z_up|sensor_+Y_rear") # Initialize I2C communication in IMU mode (acc + gyr)
   
    try:
        cal_data = imu.load_calibration("imu_calibration.json")
        imu_calibrated = True
    except OSError:
        imu_calibrated = False # Check if a valid calibration file is present
        print("Calibration file does not exist \n")
    # Calibrate the IMU
    while True:
        if imu_calibrated:
            # Load IMU Calibration 
            print("Loading calibration file: \n")
            cal_data = imu.load_calibration("imu_calibration.json")
            imu_calibration_block = cal_data["full_calibration_block"]
            acc_y_offset = imu_calibration_block[0]
            acc_x_offset = imu_calibration_block[1]
            acc_z_offset = imu_calibration_block[2]
            gyr_x_offset = imu_calibration_block[6]
            gyr_y_offset = imu_calibration_block[7]
            gyr_z_offset = imu_calibration_block[8]
            accel_rad = imu_calibration_block[9]
            imu_calibration_offsets = (-acc_y_offset,acc_x_offset,acc_z_offset,-gyr_x_offset,gyr_y_offset,gyr_z_offset,accel_rad)
            break
        else:
            # Calibrate the IMU
            imu.calibrate("imu_calibration.json")
            #imu.save_calibration("imu_calibration.json", imu_calibration)
            imu_calibrated = True
    # calibrate sensors
    line_sensor = LineSensor()
    min_span = 10
    # Disable line sensor IR LEDs by default
    line_sensor.even_ctrl.low()
    line_sensor.odd_ctrl.low()
    line_sensor_calibrated = False
    channels = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13]
    while True:
        try:
            # At a later startup, reuse the file only if sensing conditions are unchanged:
            calibration = line_sensor.load_calibration("line_calibration.json", min_span, adc_max = 4095)
            white = calibration["white"]  # white[i] belongs to channels[i].
            black = calibration["black"]  # black[i] belongs to that same channels[i].
            line_sensor_calibrated = True
            break
        except OSError:
            # Start line sensor calibration
            if line_sensor_calibrated == False:
                calibration = line_sensor.calibrate("line_calibration.json", min_span)
    # Enable motors
    left_motor.enable()
    right_motor.enable()   

    # Create shared data 
    shared = {"motor_voltage": 0.0, # Applied motor voltage [V]
              "steady_state_velocity": 0.0, # Wheel velocity [rad/s]
              "interrupt_request": False,
              "requested_setpoint": 9.0, # Wheel angular velocity reference value [rad/s]
              "requested_setpoint_lc": 10.0, # Lane change setpoint [rad/s]
              "requested_setpoint_lf": 10, # Line following setpoint [rad/s]
              "Kp": 0.6, # Proportional gain [V/(rad/s)]
              "Ki": 6.0, # Integral gain [V/rad]
              "test_status": "idle",
              "Kp_line": 0.25, # Line following gain [(rad/s)/mm]
              "Ki_line": 1.0, # Line following integral gain [(rad/s)/(mm*s)]
              "white": [0]*13, # Line sensor white channels
              "black": [0]*13, # Line sensor black channels
              "setpoint_delta": 0.0, # Wheel angular velocity delta [rad/s]
              "request_line_follow": False,
              "stop_line_follow": False,
              "setpoint_delta": 0.0, # Wheel angular velocity setpoint delta [rad/s]
              "imu_calibration_offsets": imu_calibration_offsets,
              "Kp_omega": 0.6, # Yaw-rate feedback controller gain [(rad/s)/(rad/s)]
              "forward_speed_request": 0.0, # Requested longitudinal velocity [m/s]
              "lane_change_yaw_rate": -4.0, # Yaw rate setpoint for turn request [rad/s]
              "request_lane_change": False,
              "lane_change_complete": False,
              "lane_change_midpoint_reached": False,
              "lane_change_in_progress": False,
              "omega_L": 0.0, # Left wheel measured angular velocity [rad/s]
              "omega_R": 0.0, # Right wheel measured angular velocity [rad/s]
              "d_perp": 0.0, # IMU estimate of perpendicular distance traveled [m]
              "v_hat":0.0,
              "meas_yaw": 0.0,
              "heading_start": 0.0, # Measured initial heading [radians]
              "delta_psi": 0.0, # Measured change in heading [radians]
              "meas_heading": 0.0, # Measured current heading [radians]
              "pivot_angle": 0.0, # Requested pivot angle (radians)
              "pivot_requested": False, # Boolean indicating pivot_request
              "pivot_complete": False, # Boolean indicating completion of pivot
              "detect_wall": False,
              "wall_detected": False,
              "half_bar_detected": False,
              "black_bar_detected": False,
              "white_detected": False,
              "pivot_in_progress": False,
              "Kp_pivot": 15, # Pivot speed control gain [(rad/s)/rad]
              "Ki_pivot": 1, # Pivot integral gain [(rad/s)/(rad*s)]
              "requested_pivot_angle": 0.0, # Requested pivot angle [rad]
              "loop_entered": False, # Boolean indicating loop has been entered
              "pivot_done_left": True,
              "pivot_done_right": True,
              "loop_initial_heading": 0.0, # Initial heading for entering the loop [rad]
              "course_initial_heading": 0.0, # Initial heading establishing the horizontal axis of course [rad]
              "t_white": 0.0, # Elapsed time for detected white background during line following [ms]
               "omega_L_est": 0.0,
              "omega_R_est": 0.0,
              "loop_angle": 0.0, # Accumulated heading through the loop [radians]
              "loop_complete": False # Boolean indicating loop traversal
              }
    
    # Average readings over black and white
    shared["white"] = white
    shared["black"] = black
    #shared["Kp_line"] = 0.3 # Closed-loop line following controller gain [(rad/s)/mm]

    motor_task_period = 10
    # Create VCP for Serial I/O
    ser = pyb.USB_VCP()
    ser.write("sUSB Connection Established - Program Start. \r\n")
    print("Place Romi on Checkpoint # 0: ")
    sleep(5) # Wait to place Romi on the track before running the scheduler 
    # Create motor task objects from TaskMotor class
    L_motor_task = taskmotor.Motor(Encoder_Left,left_motor,shared,"left") 
    R_motor_task = taskmotor.Motor(Encoder_Right,right_motor,shared,"right")

    # Garbage collection generator task
    garbage_task_generator = taskgarbage.run()
    # Execute its initial disable() and first collect().
    next(garbage_task_generator)

    # Restore automatic collection after
    enable()

    # Create user task object from TaskUser class
    taskline_task = taskline.Taskline(shared, imu)

    # Create wall detector task
    wall_task = taskwall.Ultrasonic(shared)

    Rmotor_task = cotask.Task(R_motor_task.run(), name="Right Motor Task", priority = 2, period = motor_task_period, profile = True)
    Lmotor_task = cotask.Task(L_motor_task.run(), name="Left Motor Task", priority = 2, period = motor_task_period, profile = True)
    linetask = cotask.Task(taskline_task.run_test(), name = "Line Task", priority = 1, period = 15, profile = True)
    garbagetask = cotask.Task(garbage_task_generator, name = "Garbage Collector Task", priority = 0, period = 50, profile = True)
    walltask = cotask.Task(wall_task.read_distance(), name = "Wall Detector Task", priority = 3, period = 20, profile = True)
    # Add the tasks to the scheduler task list so they can be iterated
    task_list = cotask.TaskList() # Create the task list
    task_list.append(Rmotor_task)
    task_list.append(Lmotor_task)
    task_list.append(linetask)
    task_list.append(walltask)
    task_list.append(garbagetask)

    while True:
            try: # Run scheduler to schedule tasks based on priority
                task_list.pri_sched()
            # Handle keyboard interrupt (Ctrl + C) shortcut
            except (KeyboardInterrupt, StopIteration):
            # Stop both motors if interrupted
                left_motor.set_effort(0)
                right_motor.set_effort(0)
                Encoder_Left.zero()
                Encoder_Right.zero()
                left_motor.disable()
                right_motor.disable()
                # Terminate program if reset or exit
                shared["pause_test"] = True
                shared["interrupt_request"] = True

                try: # Exit the program
                    # Output task profile if program is exited 
                    # Delete references to large sets of data before outputting task list profile
                    del shared['white'][:]
                    del shared["black"][:]
                    Rmotor_task._run_gen = None
                    Lmotor_task._run_gen = None
                    linetask._run_gen = None
                    walltask._run_gen = None
                # Use a compact header and omit the footer and explanatory notes.
                    cotask._PROF_HEADER = (
                    "Task        |Pri| Period|  Runs|"
                    "Dur avg|Dur max|Dur std|Lat avg|Lat max|Lat std\n")
                    cotask._PROF_FOOTER = ""
                    cotask._PROF_NOTES = ""

                    next(garbage_task_generator)
                    print(task_list.profile())
                    shared["exit"] = False
                except MemoryError as error:
                    ser.write('Memory error while printing task profile. \r\n')
                    sys.print_exception(error)
                return

if __name__ == "__main__":
    main()