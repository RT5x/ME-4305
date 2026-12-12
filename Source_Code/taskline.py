# ME 4305 Term Project
# Line Task
# Authors: Alvey Jardines and Adam Ghatta

# taskline.py

import pyb
from linesensor import LineSensor
from time import ticks_us, ticks_diff
import imu
from math import sin, pi
from closedloop import ClosedLoop

class Taskline:

    def __init__(self, shared, imu):
        self.name = None
        self.priority = None
        self.period = None
        self.profile = None
        self.shared = shared
        self._state = 0
        self.imu = imu
    def run_test(self):
        state = self._state
        S0_INIT = 0
        pivot_angle_tol = 0.03 # Pivot angle tolerance [radians]
        S1_COMPUTE_CENTROID = 1
        S2_UPDATE_SETPOINT = 2
        S3_EXIT = 3
        sensor = LineSensor()
        q = [0] * 13
        w = [0] * 13 # Create arrays for weights
        y = [24 - i * 4 for i in range(13)]
        while True:
            try:
                if (state == S0_INIT): # State 0: Init
                    # Init code
                    avg_white_val =sum(self.shared["white"])/len(self.shared["white"])
                    elapsed_time = 0
                    white_background = False
                    delta_omega = 0.0 # Delta in wheel speed for line following [rad/s]
                    r = 0.035 # Wheel radius [m]
                    # Perpendicular distance traveled during lane change [m]
                    d_perp = 0.0
                    self.shared["d_perp"] = d_perp
                    d = 0.20 # Perpendicular distance between lanes [m]
                    R_lane = d/2 # Turn radius between lanes [m]
                    loop_heading_start_collected = False
                    v_hat = 0.0 # Forward velocity [rad/s]
                    t_white_start = 0.0
                    t_white_elapsed = 0.0
                    prev_heading = 0.0 # Heading [rad]
                    lane_change_time_elapsed = 0.0 # Time elapsed [us]
                    self.shared["lane_change_complete"] = False
                    self.shared["loop_angle"] = 0.0
                    self.shared["loop_complete"] = False
                    heading_start_collected = False
                    B = self.shared["black"] # Get array for calibrated white + black values after calibration
                    W = self.shared["white"]
                    y_hat = 0 # Initialize y_hat to be zero
                    gains = [self.shared["Kp_line"], self.shared["Ki_line"]]
                    dt_lf = 0.015 # Controller update [s]
                    pivot_gains = [self.shared["Kp_pivot"],self.shared["Ki_pivot"]]
                    setpoint_y_hat = 0.0 # Setpoint for measured centroid [mm]
                    setpoint_pivot = 0.0 # Setpoint for pivot angular error [rad]
                    omega_max = 6.0 # Maximum wheel speed delta for line following [rad/s]
                    omega_min = - omega_max # Minimum wheel speed delta for line following [rad/s]
                    controller_centroid = ClosedLoop(gains, setpoint_y_hat, omega_min, omega_max, dt_lf)
                    controller_pivot = ClosedLoop(pivot_gains, setpoint_pivot, omega_min,omega_max,dt_lf)
                    controller_pivot.reset()
                    controller_centroid.reset()
                    y_w = 0
                    if self.shared["request_line_follow"]:
                        self.shared["course_initial_heading"] = self.imu.euler()[0] # Start heading [radians]
                        state = S1_COMPUTE_CENTROID
                        start_time = ticks_us()
                elif (state == S1_COMPUTE_CENTROID): # Compute centroid for lateral position
                    adc_array_vals = sensor.read_values()
                    avg_adc_value = sum(adc_array_vals)/len(adc_array_vals)
                    left_edge_vals = sum(adc_array_vals[0:2])/len(adc_array_vals[0:2]) 
                    right_edge_vals = sum(adc_array_vals[11:13])/len(adc_array_vals[11:13]) 
                    if self.shared["stop_line_follow"]:
                        self.shared["request_line_follow"] = False
                        state = S3_EXIT
                    # Line sensor detects a fully black bar
                    if (avg_adc_value >= 1600) and (left_edge_vals >= 1600) and (right_edge_vals >= 1600):
                        self.shared["black_bar_detected"] = True
                        white_background = False
                        self.shared["white_detected"] = False
                        self.shared["half_bar_detected"] = False
                        t_white_elapsed = 0.0
                    # Line sensor detects a half bar
                    elif(avg_adc_value >= 1000) and ((left_edge_vals >= 1600) or (right_edge_vals >= 1600)):
                        self.shared["half_bar_detected"] = True
                        white_background = False
                        self.shared["white_detected"] = False
                        self.shared["black_bar_detected"] = False
                        t_white_elapsed = 0.0
                    # No line detected (white background)
                    elif(avg_adc_value <= (avg_white_val + sensor.min_span)):
                        white_background = True
                        self.shared["white_detected"] = white_background
                        self.shared["half_bar_detected"] = False
                        self.shared["black_bar_detected"] = False
                        if self.shared["lane_change_complete"] and t_white_elapsed == 0:
                            t_white_start = ticks_us()
                        t_white_elapsed += ticks_diff(ticks_us(),t_white_start)
                        t_white_start = ticks_us()
                        self.shared["t_white"] = t_white_elapsed/1000
                    else:
                        white_background = False
                        t_white_elapsed = 0.0
                        self.shared["white_detected"] = False
                        self.shared["half_bar_detected"] = False
                        self.shared["black_bar_detected"] = False
                    y_w = 0
                    for i,ai in enumerate(adc_array_vals):
                        q[i] = (ai - W[i])/(B[i]-W[i])
                        w[i] = min(max(q[i],0),1) # Compute weights
                        y_w += y[i]*w[i]
                    if sum(w) == 0: # Check if weights sum to zero
                        centroid_computed = False
                        y_hat = 0
                    else: # Compute centroid
                        y_hat = y_w/sum(w)
                        centroid_computed = True
                        
                    current_time = ticks_us()
                    elapsed_time = ticks_diff(current_time, start_time)
                    if self.shared["request_lane_change"]:
                        # Count elapsed time before lane change
                        if elapsed_time >= 1e6 and not self.shared["lane_change_complete"]:
                            self.shared["lane_change_in_progress"] = True
                            if not heading_start_collected:
                                heading_start = self.imu.euler()[0] # Start heading [radians]
                                d_perp = 0.0
                                self.shared["setpoint_delta"] = 0.0
                                t_start = ticks_us() # Log start time for turning
                                t_now = ticks_us()
                                heading_start_collected = True # Collect start heading once
                                state = S2_UPDATE_SETPOINT
                    if (self.shared["pivot_requested"] and not self.shared["pivot_in_progress"] and self.shared["pivot_done_left"] and self.shared["pivot_done_right"]):
                        self.shared["pivot_in_progress"] = True
                        heading_start = self.imu.euler()[0] # Start heading [radians]
                        self.shared["pivot_complete"] = False
                        self.shared["heading_start"] = heading_start
                        prev_heading = heading_start
                        self.shared["delta_psi"] = 0.0
                        self.shared["setpoint_delta"] = 0.0
                        self.shared["pivot_done_left"] = False
                        self.shared["pivot_done_right"] = False
                        t_start = ticks_us() # Log start time for turning
                        t_now = ticks_us()
                        state = S2_UPDATE_SETPOINT
                    if self.shared["stop_line_follow"]:
                        self.shared["request_line_follow"] = False
                        state = S3_EXIT
                    else:
                        state = S2_UPDATE_SETPOINT
                elif (state == S2_UPDATE_SETPOINT):
                    if self.shared["stop_line_follow"]:
                        self.shared["request_line_follow"] = False
                        state = S3_EXIT
                    else:
                        if self.shared["request_line_follow"] and ((self.shared["lane_change_in_progress"]==False) and (self.shared["pivot_in_progress"]==False)): # Line following
                            #delta_omega = y_hat * self.shared["Kp_line"]
                            delta_omega = controller_centroid.actuation_signal(-y_hat) 
                            if self.shared["white_detected"]: # White detected, keep track of elapsed time
                                #t_now = ticks_us()
                                #t_white_elapsed = ticks_diff(t_now,t_white_start)
                                #self.shared["t_white"] = t_white_elapsed/1000
                                self.shared["setpoint_delta"] = 0.0 # Do not control wheel speeds if white is detected
                                controller_centroid.reset()
                            else:
                                t_white_elapsed = 0.0
                                if centroid_computed:
                                    self.shared["setpoint_delta"] = delta_omega
                                self.shared["t_white"] = 0.0

                            if self.shared["loop_entered"]: # Update heading periodically if in the loop
                                #heading = self.imu.euler()[0] # Current heading [rad]
                                #self.shared["meas_heading"] = heading
                                #self.shared["loop_angle"] += (heading - prev_heading + pi) % (2*pi) - pi
                                #prev_heading = heading
                                if not loop_heading_start_collected:
                                    controller_centroid.Kp = 0.25 # change Kp for loop
                                    self.shared["loop_initial_heading"] = self.imu.euler()[0] # Capture initial heading once
                                    prev_heading_loop = self.shared["loop_initial_heading"]
                                    loop_heading_start_collected = True
                                else:
                                    heading_loop = self.imu.euler()[0] # Current heading [rad]
                                    self.shared["meas_heading"] = heading_loop
                                    self.shared["loop_angle"] += (heading_loop - prev_heading_loop + pi) % (2*pi) - pi
                                    prev_heading_loop = heading_loop
                                    if self.shared["loop_angle"] <= ((-2*pi)):
                                        self.shared["loop_complete"] = True
                                        self.shared["loop_entered"] = False
                            else:
                                controller_centroid.Kp = self.shared["Kp_line"]

                        if (self.shared["pivot_in_progress"] and not self.shared["pivot_complete"]): # In-place pivoting request
                            heading = self.imu.euler()[0] # Current heading [rad]
                            self.shared["meas_heading"] = heading
                            step = (heading - prev_heading + pi) % (2 * pi) - pi # Delta in heading [radians]
                            self.shared["delta_psi"] += step # Accumulate angular heading deviation
                            prev_heading = heading
                            e_psi = (self.shared["requested_pivot_angle"] - self.shared["meas_heading"] + pi) % (2*pi)-pi
                            if abs(e_psi) <= pivot_angle_tol: # Pivot complete
                                self.shared["setpoint_delta"] = 0.0
                                self.shared["pivot_complete"] = True
                                self.shared["pivot_requested"] = False
                                controller_centroid.reset()
                                controller_pivot.reset()
                            else: # Pivot incomplete, update setpoint
                                #max_wheel_speed = 5.0 # maximum wheel speed for pivoting [rad/s]
                                #self.shared["setpoint_delta"] = max(-max_wheel_speed, min(max_wheel_speed, e_psi * self.shared["Kp_pivot"]))
                                self.shared["setpoint_delta"] = controller_pivot.actuation_signal(-e_psi)
                        elif (self.shared["pivot_complete"] and self.shared["pivot_done_left"] and self.shared["pivot_done_right"]):
                            self.shared["pivot_in_progress"] = False
                            self.shared["delta_psi"] = 0.0
                           
                           
                        elif self.shared["lane_change_in_progress"]: # Lane change
                            self.shared["forward_speed_request"] = r*self.shared["requested_setpoint_lc"] # Forward speed [m/s]
                            self.shared["lane_change_yaw_rate"] = -self.shared["forward_speed_request"]/R_lane # Lane change turning rate [rad/s]
                            # Compute setpoint deltas based on IMU heading
                            omega_hat = self.imu.gyr()[2] # Current yaw rate [rad/s]
                            self.shared["meas_yaw"] = omega_hat
                            heading = self.imu.euler()[0] # Current heading [rad]
                            self.shared["meas_heading"] = heading
                            # Estimate forward velocity [m/s]
                            v_hat = (r/2)*(self.shared["omega_L"] + self.shared["omega_R"])
                            self.shared["v_hat"] = v_hat
                            psi = (heading - heading_start + pi) % (2 * pi) - pi # Delta in heading [radians]
                            t_f = ticks_us()
                            lane_change_time_elapsed = ticks_diff(t_f,t_start)
                            delta_t = ticks_diff(t_f,t_now) # Delta t [us]
                            t_now = t_f
                            d_perp += v_hat*sin(psi)*(delta_t/1e6)
                            progress = -d_perp # Right turn
                            self.shared["d_perp"] = d_perp
                            
                            if not white_background: # Lane detected
                                t_white_start = ticks_us()
                            elif white_background: # Log time between lanes
                                t_white_elapsed = ticks_diff(t_now,t_white_start)
                            if progress >= d/2 and white_background: # Midpoint reached
                                self.shared["lane_change_midpoint_reached"] = True
                            if progress >= d or ((white_background == False) and (t_white_elapsed >= 1.5e6)): # Next lane reached or detected
                                self.shared["lane_change_complete"] = True
                                self.shared["lane_change_in_progress"] = False
                                self.shared["request_lane_change"] = False
                            if progress >= (d + 0.05) or lane_change_time_elapsed >= 8e6:# Stop the test if overshoot or timeout occurs
                                self.shared["lane_change_in_progress"] = False
                                self.shared["request_lane_change"] = False
                                self.shared["lane_change_complete"] = True
                                controller_centroid.reset()
                                controller_pivot.reset()
                            
                            if self.shared["lane_change_complete"]:
                                self.shared["lane_change_in_progress"] = False
                                delta_omega_yaw = 0.0
                                controller_centroid.reset()
                                controller_pivot.reset()
                                self.shared["setpoint_delta"] = 0.0
                            elif not self.shared["lane_change_midpoint_reached"]:
                                # Turn away from the current line
                                e_omega = self.shared["lane_change_yaw_rate"] - omega_hat
                                delta_omega_yaw = e_omega * self.shared["Kp_omega"]
                                self.shared["setpoint_delta"] = delta_omega_yaw
                            elif self.shared["lane_change_midpoint_reached"]:
                                # Begin turning in the opposite direction
                                e_omega = -self.shared["lane_change_yaw_rate"] - omega_hat
                                delta_omega_yaw = e_omega * self.shared["Kp_omega"]
                                self.shared["setpoint_delta"] = delta_omega_yaw
                        elif self.shared["lane_change_complete"]:
                            # Lane change completed
                            self.shared["lane_change_in_progress"] = False
                            heading_start_collected = False
                            delta_omega_yaw = 0.0
                            
                        # Update setpoint based on proportional control law
                        state = S1_COMPUTE_CENTROID
                elif (state == S3_EXIT):
                    self.shared["test_status"] = "line_following_complete"
                    self.shared["request_line_follow"] = False
                    self.shared["request_lane_change"] = False
                    self.shared["lane_change_in_progress"] = False
                    self.shared["setpoint_delta"] = 0.0
                    self.shared["d_perp"] = 0.0
                    self.shared["stop_line_follow"] = True
                    self.shared["lane_change_midpoint_reached"] = False
                    controller_centroid.reset()
                    controller_pivot.reset()
                    # Reset and wait for valid test request
                    state = S0_INIT
                yield
            except KeyboardInterrupt:
                self.shared["test_status"] = "aborted"
                state = S0_INIT
                yield
        