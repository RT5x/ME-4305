# ME 4305 Term Project 
# Motor Task
# Authors: Adam Ghatta and Alvey Jardines

# Imports
import time
from time import ticks_us
from math import pi
from closedloop import ClosedLoop
from observer import Observer

class Motor:
    # Initialization
    def __init__(self, enc, mot, shared, motor_indicator):
        self._encoder = enc # Encoder
        self._motor = mot # Motor
        self._state = 0 # State
        self.shared = shared # Shared data
        self._mot_ind = motor_indicator
    # Run FSM for track
    def run(self):
        S0_INIT = 0
        S1_LINE_FOLLOW = 1
        S2_LANE_CHANGE = 2
        S3_MOVE_FORWARD = 3
        S4_PIVOT_90_CW = 4
        S5_PIVOT_90_CCW = 5
        S6_PIVOT_180 = 6
        S7_PIVOT_45_CW = 7
        S8_REVERSE = 8
        S9_STOP = 9
        observer = Observer()
        observer.reset()
        self._state = 0
        state = self._state
        motor_indicator = self._mot_ind
        # Create keys for pivot completion
        if motor_indicator == "left":
            pivot_done_key = "pivot_done_left"
        else:
            pivot_done_key = "pivot_done_right"
        s7_ready_key = "s7_ready_left" if motor_indicator == "left" else "s7_ready_right"
        # Define motor and encoder objects
        encoder = self._encoder
        motor = self._motor
        CPR = 12 # Encoder ticks per revolution
        encoder_angle_conversion = (2*pi / CPR)/119.76 # Convert from encoder ticks to wheel angle (radians)
        V_supply = 6.0 # Motor maximum voltage supply [V]
        # Get average PWM motor voltage 
        t_sample = 10000 # Encoder sample time (microseconds)
        dt = t_sample / 1e6  # Convert microseconds to seconds
        t_sample_lf = 10000 # Encoder sample time [us]
        theta = 0.0
        black_detected = False # Black bar detected
        dt_lf = 0.015 # Controller update period for line following [s]
        dt_lc = dt_lf
        r_wheel = 36 # Wheel radius [mm]
        Kp = self.shared["Kp"] # Motor proportional gain [V/rad/s]
        Ki = self.shared["Ki"] # Motor controller integral gain [V/rad]
        Vmin= -V_supply
        Vmax= V_supply
        gains = [Kp, Ki]
        setpoint = self.shared["requested_setpoint"] # Wheel velocity setpoint [rad/s]
        setpoint_lf = self.shared["requested_setpoint_lf"] # Line following wheel velocity setpoint [rad/s]
        setpoint_lf = 7.5
        setpoint_rev = 9.0
        #accumulated_heading = 0.0 # Accumulated heading in the loop [radians]
        setpoint_lc = self.shared["requested_setpoint_lc"] # Lane change wheel velocity setpoint [rad/s]
        slalom_entered = False
        angle_180 = -pi # 180-degree pivot angle (clockwise) [radians]
        angle_90_cw = -pi/2 # 90-degree pivot angle (clockwise) [radians]
        angle_45_cw = -pi/4 # 45-degree pivot angle [radians]
        #pivot_angle_tol = 0.070 # Pivot angle tolerance [radians]
        #loop_angle_tol = 0.07 # Loop angle tolerance [radians]
        while True:
            try:
                if state == S0_INIT:
                    self.shared[s7_ready_key] = False
                    if motor_indicator == "left":
                        self.shared["cp7_reached"] = False
                    s7_request_sent = False
                    motor.enable()
                    garage_entered = False
                    garage_exited = False
                    CP_5 = False
                    delta_t = 0.0
                    theta = 0.0
                    approach_cup = False
                    loop_complete = False
                    cup_placed = False
                    delta_t_lf = 0.0 # Elapsed time [ms]
                    delta_x_rev = 0.0 # Reversed distance [mm]
                    delta_x_lf = 0.0 # Line following distance [mm]
                    CP_3 = False
                    CP_6 = False
                    delta_x = 0.0
                    theta_prev = 0.0
                    encoder.zero()
                    approach_wall = False
                    loop_entered = False
                    #heading_error = 0.0 # Heading difference [rad]
                    motor.set_effort(0)
                    controller = ClosedLoop(gains, setpoint, Vmin, Vmax, dt)
                    controller_rev = ClosedLoop(gains, -setpoint_rev, Vmin, Vmax, dt)
                    controller_lf = ClosedLoop(gains, setpoint_lf, Vmin, Vmax, dt_lf)
                    controller_lc = ClosedLoop(gains, setpoint_lc, Vmin, Vmax, dt_lc)
                    controller_pivot = ClosedLoop(gains, setpoint_lc, Vmin, Vmax, dt_lc)
                    controller.reset()
                    observer.reset()
                    controller_lc.reset()
                    controller_pivot.reset()
                    controller_lf.reset()
                    start_time = ticks_us()
                    deadline = start_time
                    prev_time = ticks_us()
                    theta_prev = encoder.get_position()*encoder_angle_conversion
                    state = S1_LINE_FOLLOW

                elif state == S1_LINE_FOLLOW and (
                    self.shared.get("cp7_reached", False)
                    or (motor_indicator == "left" and CP_6 and delta_x_lf >= 605)
                ):
                    self.shared["cp7_reached"] = True
                    self.shared["request_line_follow"] = False
                    motor.set_effort(0)
                    delta_x_lf = 0.0
                    delta_t_lf = 0.0
                    state = S7_PIVOT_45_CW
                    self.shared[s7_ready_key] = True

                elif state == S1_LINE_FOLLOW:
                    self.shared["request_line_follow"] = True
                    self.shared["status"] = "line_following"
                    current_time = time.ticks_us()
                    delta_t_lf = time.ticks_diff(current_time, start_time) / 1000 # Elapsed line following time [ms]
                    if(time.ticks_diff(deadline,current_time)<=0):
                        encoder.update()
                        #omega_measured = encoder.get_velocity()*encoder_angle_conversion # Measured angular velocity [rad/s]
                        # Add the wheel velocity delta to compensate for change in setpoint
                        if motor_indicator=="left":
                                    # Get left wheel speed [rad/s]
                            self.shared["omega_L"] = encoder.get_velocity()*encoder_angle_conversion
                            omega_sp_l = setpoint_lf - self.shared["setpoint_delta"]
                            controller_lf.setpoint = omega_sp_l
                        elif motor_indicator=="right":
                            # Get right wheel speed [rad/s]
                            self.shared["omega_R"] = encoder.get_velocity()*encoder_angle_conversion
                            omega_sp_r = setpoint_lf + self.shared["setpoint_delta"]
                            controller_lf.setpoint = omega_sp_r
                        omega_estimated = observer.get_velocity() # Estimated angular velocity [rad/s]
                        if motor_indicator == "left":
                            self.shared["omega_L_est"] = omega_estimated
                        elif motor_indicator == "right":
                              self.shared["omega_R_est"] = omega_estimated
                        voltage_lf = controller_lf.actuation_signal(omega_estimated) # Get voltage from closed-loop controller
                        effort_lf = (voltage_lf/V_supply)*100 # Convert voltage to PWM effort percentage
                        theta = encoder.get_position()*encoder_angle_conversion
                        motor.set_effort(effort_lf) # Set motor effort based on closed-loop controller output
                        observer.update(voltage_lf, theta) # Update observer with measured voltage and encoder position
                        finish_time = time.ticks_us() # Finish time (microseconds)
                        # Convert elapsed time to milliseconds (ms)
                        delta_t = time.ticks_diff(finish_time, prev_time)
                        delta_x_lf += r_wheel*(0.5*(self.shared["omega_L"]+self.shared["omega_R"]))*(delta_t/1e6)
                        #delta_x_lf += r_wheel*(theta - theta_prev)
                        #theta_prev = theta
                        deadline = time.ticks_add(deadline, t_sample_lf)
                        prev_time = finish_time

                    if loop_entered and not loop_complete:
                        #heading_error = (self.shared["meas_heading"] - self.shared["loop_initial_heading"] + pi) % (2*pi) - pi
                        #heading_error = (self.shared["meas_heading"]-(self.shared["course_initial_heading"] + angle_180) + pi) % (2*pi) - pi
                        #accumulated_heading += (self.shared["meas_heading"]-(self.shared["course_initial_heading"] + angle_180) + pi) % (2*pi) - pi
                        #if ((abs(heading_error) <= loop_angle_tol)) and (delta_x_lf >= 1600):
                        if (self.shared["loop_complete"]) and (delta_x_lf >= 1600): # Check for loop completion based on heading
                            loop_complete = True
                            #controller.setpoint = 3.3
                            # Perform slight left turn to account for lateral sensor offset
                            self.shared["loop_entered"] = False
                            if motor_indicator == "left":
                                controller.setpoint = 3.3
                            elif motor_indicator == "right":
                                controller.setpoint = 3.5*1.25
                            # Loop completely traversed
                        else:
                            loop_complete = False
                    # Only pivot 75mm after the black line
                    if cup_placed and (not CP_3) and delta_x_lf >= 125:
                        # Back on track
                        CP_3 = True
                        # Pivot CW to align with the track
                        self.shared["pivot_requested"] = True
                        self.shared["request_line_follow"] = False
                        delta_t_lf = 0.0
                        delta_x_lf = 0.0
                        setpoint_lf = 6.0
                        self.shared["requested_pivot_angle"] = self.shared["course_initial_heading"] + angle_180
                        state = S4_PIVOT_90_CW
                    elif (self.shared["lane_change_complete"] == False) and (delta_t_lf >= 2000):
                        # Lane change
                        self.shared["request_lane_change"] = True
                        deadline = time.ticks_us()
                        self.shared["request_line_follow"] = False
                        delta_t_lf = 0.0
                        delta_x_lf = 0.0
                        state = S2_LANE_CHANGE
                    elif garage_exited and self.shared["black_bar_detected"] and (not approach_cup) and (not cup_placed) and (not loop_complete):
                        black_detected = True
                        delta_x_lf = 0.0
                        # Only pivot after traveling 75mm past the black bar
                    elif black_detected and (delta_x_lf >= 75) and (approach_cup == False) and (cup_placed == False):
                        approach_cup = True # Approach the cup
                        self.shared["pivot_requested"] = True
                        self.shared["request_line_follow"] = False
                        delta_t_lf = 0.0
                        delta_x_lf = 0.0
                        black_detected = False
                        self.shared["requested_pivot_angle"] = self.shared["course_initial_heading"]
                        state = S5_PIVOT_90_CCW
                    elif (loop_entered and loop_complete and not CP_5) or (self.shared["lane_change_complete"] and self.shared["white_detected"] and not garage_entered and (delta_t_lf >= 6000) and (self.shared["t_white"] >= 780)):
                        deadline = time.ticks_us()
                        initial_position_forward = encoder.get_position()
                        self.shared["request_line_follow"] = False
                        delta_x_lf = 0.0
                        delta_t_lf = 0.0
                        delta_x = 0.0
                        state = S3_MOVE_FORWARD
                    elif slalom_entered and delta_x_lf >= 1250:
                        setpoint_lf = 6.0 # Speed up after slalom completion
                        slalom_entered = False
                        delta_x_lf = 0.0
                        CP_6 = True

                elif state == S2_LANE_CHANGE:
                    current_time = time.ticks_us()
                    if(time.ticks_diff(deadline,current_time)<=0):
                        encoder.update()
                        #omega_measured = encoder.get_velocity()*encoder_angle_conversion # Measured angular velocity [rad/s]
                        # Add the wheel velocity delta to compensate for change in setpoint
                        if motor_indicator=="left":
                                    # Get left wheel speed [rad/s]
                            self.shared["omega_L"] = encoder.get_velocity()*encoder_angle_conversion
                            omega_sp_l = setpoint_lc - self.shared["setpoint_delta"]
                            controller_lc.setpoint = omega_sp_l
                        elif motor_indicator=="right":
                            # Get right wheel speed [rad/s]
                            self.shared["omega_R"] = encoder.get_velocity()*encoder_angle_conversion
                            omega_sp_r = setpoint_lc + self.shared["setpoint_delta"]
                            controller_lc.setpoint = omega_sp_r
                        else:
                            omega_sp_l = setpoint_lc
                            omega_sp_r = omega_sp_l
                        omega_estimated = observer.get_velocity()
                        if motor_indicator == "left":
                             self.shared["omega_L_est"] = omega_estimated
                        elif motor_indicator == "right":
                             self.shared["omega_R_est"] = omega_estimated
                        voltage_lc = controller_lc.actuation_signal(omega_estimated) # Get voltage from closed-loop controller
                        theta = encoder.get_position()*encoder_angle_conversion
                        observer.update(voltage_lc, theta) # Update observer with measured voltage and encoder position
                        effort_lc = (voltage_lc/V_supply)*100 # Convert voltage to PWM effort percentage
                        motor.set_effort(effort_lc) # Set motor effort based on closed-loop controller output
                        finish_time = time.ticks_us() # Finish time (microseconds)
                        # Convert elapsed time to milliseconds (ms)
                        deadline = time.ticks_add(deadline, t_sample_lf)
                    if self.shared["lane_change_complete"]:
                        setpoint_lf = 5.0 # Resume line following speed
                        self.shared["request_lane_change"] = False
                        delta_t_lf = 0.0
                        delta_x_lf = 0.0
                        theta = 0.0
                        start_time = ticks_us()
                        deadline = start_time
                        prev_time = start_time
                        theta_prev = encoder.get_position()*encoder_angle_conversion
                        state = S1_LINE_FOLLOW
                elif state == S3_MOVE_FORWARD:
                    # Move forward and track distance traveled
                    current_time = time.ticks_us()
                    if(time.ticks_diff(deadline,current_time)<=0):
                        encoder.update()
                        final_position_forward = encoder.get_position()
                        delta_x += (final_position_forward - initial_position_forward)*encoder_angle_conversion*r_wheel # Wheel longitudinal displacement [mm]
                        initial_position_forward = final_position_forward
                        #omega_measured = encoder.get_velocity()*encoder_angle_conversion # Measured angular velocity [rad/s]
                        # Closed-loop control
                        omega_estimated = observer.get_velocity()
                        voltage = controller.actuation_signal(omega_estimated) # Get voltage from closed-loop controller
                        theta = encoder.get_position()*encoder_angle_conversion
                        observer.update(voltage, theta)
                        effort = (voltage/V_supply)*100 # Convert voltage to PWM effort percentage
                        motor.set_effort(effort) # Set motor effort based on closed-loop controller output
                        finish_time = time.ticks_us() # Finish time (microseconds)
                        # Convert elapsed time to milliseconds (ms)
                        time_elapsed = time.ticks_diff(finish_time,start_time)/1000
                        deadline = time.ticks_add(deadline, t_sample)
                        
                    if (garage_entered == False) and (delta_x >= 85) and (approach_cup == False) :
                        # Garage entered
                        setpoint_lf = 4.0 # Setpoint for line following [rad/s]
                        setpoint = 4.75
                        garage_entered = True
                        delta_x = 0.0
                        theta = 0.0
                        garage_exited = False
                        self.shared["pivot_requested"] = True
                        self.shared["requested_pivot_angle"] = self.shared["course_initial_heading"] + angle_180
                        motor.set_effort(0)
                        state = S4_PIVOT_90_CW
                    elif (delta_x >= 370) and approach_cup: # Move in a straight line toward the cup
                        setpoint = 6.0 # Setpoint for straight line [rad/s]
                        delta_x = 0.0
                        theta = 0.0
                        cup_placed = True
                        self.shared["pivot_requested"] = True
                        self.shared["requested_pivot_angle"] = self.shared["course_initial_heading"] + angle_180
                        motor.set_effort(0)
                        state = S6_PIVOT_180
                    elif loop_complete and (delta_x >= 130):
                        # Back on track (slalom) 
                        CP_5 = True
                        delta_x = 0.0
                        setpoint_lf = 6.0 # Slow down for slalom
                        theta = 0.0
                        delta_t_lf = 0.0
                        delta_x_lf = 0.0
                        slalom_entered = True
                        start_time = ticks_us()
                        deadline = start_time
                        controller.setpoint = 8.0
                        prev_time = start_time
                        theta_prev = encoder.get_position()*encoder_angle_conversion
                        state = S1_LINE_FOLLOW
                    elif (approach_wall and self.shared["wall_detected"]):
                        self.shared["detect_wall"] = False
                        approach_wall = False
                        self.shared["pivot_requested"] = True
                        exit_garage = True
                        delta_x = 0.0
                        self.shared["requested_pivot_angle"] = self.shared["course_initial_heading"] + angle_90_cw
                        motor.set_effort(0)
                        state = S5_PIVOT_90_CCW
                    elif (cup_placed and delta_x >= 295 and not loop_complete): #(cup_placed and self.shared["black_bar_detected"] and not loop_complete):
                        black_detected  = True # Latch black bar detection flag
                        delta_x = 0.0 
                        # Move forward until 75mm is reached
                    elif cup_placed and black_detected and delta_x >= 75 and not loop_complete: # Move 75mm past the black line before pivoting
                        self.shared["pivot_requested"] = True
                        exit_garage = True
                        self.shared["requested_pivot_angle"] = self.shared["course_initial_heading"] + angle_90_cw
                        motor.set_effort(0)
                        black_detected = False # Unlatch black bar detection flag
                        state = S5_PIVOT_90_CCW
                elif state == S4_PIVOT_90_CW:
                    # Perform 90 degree pivot (clockwise)
                    #self.shared["requested_pivot_angle"] = angle_90_cw
                    if(self.shared["pivot_in_progress"] and not self.shared["pivot_complete"] and not self.shared[pivot_done_key]):
                        current_time = time.ticks_us()
                        if(time.ticks_diff(deadline,current_time)<=0):
                            encoder.update()
                            #omega_measured = encoder.get_velocity()*encoder_angle_conversion # Measured angular velocity [rad/s]
                            # Add the wheel velocity delta to compensate for change in setpoint
                            if motor_indicator=="left":
                                        # Get left wheel speed [rad/s]
                                self.shared["omega_L"] = encoder.get_velocity()*encoder_angle_conversion
                                omega_sp_l = -self.shared["setpoint_delta"]
                                controller_pivot.setpoint = omega_sp_l
                            elif motor_indicator=="right":
                                # Get right wheel speed [rad/s]
                                self.shared["omega_R"] = encoder.get_velocity()*encoder_angle_conversion
                                omega_sp_r = self.shared["setpoint_delta"]
                                controller_pivot.setpoint = omega_sp_r
                            omega_estimated = observer.get_velocity()
                            voltage_lc = controller_pivot.actuation_signal(omega_estimated) # Get voltage from closed-loop controller
                            theta = encoder.get_position()*encoder_angle_conversion
                            effort_lc = (voltage_lc/V_supply)*100 # Convert voltage to PWM effort percentage
                            motor.set_effort(effort_lc) # Set motor effort based on closed-loop controller output
                            observer.update(voltage_lc, theta)
                            finish_time = time.ticks_us() # Finish time (microseconds)
                            # Convert elapsed time to milliseconds (ms)
                            deadline = time.ticks_add(deadline, t_sample_lf)
                    # Pivot completion:
                    elif (self.shared["pivot_complete"] and not self.shared[pivot_done_key]): # State transitions to occur once pivot is complete
                        motor.set_effort(0)
                        controller_pivot.reset()
                        controller_lc.reset()
                        self.shared[pivot_done_key] = True
                        if garage_entered and not garage_exited: # Begin wall detection if garage is entered
                            approach_wall = True
                            self.shared["detect_wall"] = True
                            deadline = time.ticks_us()
                            initial_position_forward = encoder.get_position()
                            delta_x = 0.0
                            theta = 0.0
                            controller.setpoint = 4.5 # Slow down for the garage
                            state = S3_MOVE_FORWARD
                        elif CP_3 and garage_exited: # Enter the circular loop
                            loop_entered = True
                            self.shared["loop_entered"] = True
                            # Reduce the line following gain for the loop
                            delta_t_lf = 0.0
                            delta_x_lf = 0.0
                            setpoint_lf = 7.0
                            start_time = ticks_us()
                            deadline = start_time
                            prev_time = start_time
                            theta_prev = encoder.get_position()*encoder_angle_conversion
                            state = S1_LINE_FOLLOW
                    else:
                        motor.set_effort(0) # Stop motor if invalid key
                elif state == S5_PIVOT_90_CCW:
                    # Perform 90 degree pivot (CCW)
                    #self.shared["requested_pivot_angle"] = angle_90_ccw
                    if(self.shared["pivot_in_progress"] and not self.shared["pivot_complete"] and not self.shared[pivot_done_key]):
                        # Pivot not yet complete:
                        current_time = time.ticks_us()
                        if(time.ticks_diff(deadline,current_time)<=0):
                            encoder.update()
                            #omega_measured = encoder.get_velocity()*encoder_angle_conversion # Measured angular velocity [rad/s]
                            # Add the wheel velocity delta to compensate for change in setpoint
                            if motor_indicator=="left":
                                        # Get left wheel speed [rad/s]
                                self.shared["omega_L"] = encoder.get_velocity()*encoder_angle_conversion
                                omega_sp_l = -self.shared["setpoint_delta"]
                                controller_pivot.setpoint = omega_sp_l
                            elif motor_indicator=="right":
                                # Get right wheel speed [rad/s]
                                self.shared["omega_R"] = encoder.get_velocity()*encoder_angle_conversion
                                omega_sp_r = self.shared["setpoint_delta"]
                                controller_pivot.setpoint = omega_sp_r
                            omega_estimated = observer.get_velocity()
                            voltage_lc = controller_pivot.actuation_signal(omega_estimated) # Get voltage from closed-loop controller
                            theta = encoder.get_position()*encoder_angle_conversion
                            effort_lc = (voltage_lc/V_supply)*100 # Convert voltage to PWM effort percentage
                            motor.set_effort(effort_lc) # Set motor effort based on closed-loop controller output
                            observer.update(voltage_lc, theta)
                            finish_time = time.ticks_us() # Finish time (microseconds)
                            # Convert elapsed time to milliseconds (ms)
                            deadline = time.ticks_add(deadline, t_sample_lf)
                    # Pivot completion: 
                    elif (self.shared["pivot_complete"] and not self.shared[pivot_done_key]): # State transitions to occur once pivot is complete
                        self.shared[pivot_done_key] = True
                        motor.set_effort(0)
                        controller_lc.reset()
                        controller_pivot.reset()
                        if approach_cup:
                            # Go to the cup
                            deadline = time.ticks_us()
                            initial_position_forward = encoder.get_position()
                            delta_x = 0.0
                            theta = 0.0
                            controller.setpoint = 7.0
                            state = S3_MOVE_FORWARD
                        elif (garage_exited == False) and (cup_placed == False) and exit_garage:
                            # Exit the garage
                            garage_exited = True 
                            start_time = ticks_us()
                            delta_t_lf = 0.0
                            delta_x_lf = 0.0
                            setpoint_lf = 4.0
                            deadline = start_time
                            prev_time = start_time
                            theta_prev = encoder.get_position()*encoder_angle_conversion
                            state = S1_LINE_FOLLOW
                        elif cup_placed and not CP_3:
                            delta_t_lf = 0.0
                            delta_x_lf = 0.0
                            start_time = ticks_us()
                            deadline = start_time
                            prev_time = start_time
                            theta_prev = encoder.get_position()*encoder_angle_conversion
                            state = S1_LINE_FOLLOW    
                    else:
                        motor.set_effort(0)      
                elif state == S6_PIVOT_180:
                    #self.shared["requested_pivot_angle"] = angle_180
                    if(self.shared["pivot_in_progress"] and not self.shared["pivot_complete"] and not self.shared[pivot_done_key]):
                    # Perform 180-degree pivot (clockwise)
                        current_time = time.ticks_us()
                        if(time.ticks_diff(deadline,current_time)<=0):
                            encoder.update()
                            #omega_measured = encoder.get_velocity()*encoder_angle_conversion # Measured angular velocity [rad/s]
                            # Add the wheel velocity delta to compensate for change in setpoint
                            if motor_indicator=="left":
                                        # Get left wheel speed [rad/s]
                                self.shared["omega_L"] = encoder.get_velocity()*encoder_angle_conversion
                                omega_sp_l = -self.shared["setpoint_delta"]
                                controller_pivot.setpoint = omega_sp_l
                            elif motor_indicator=="right":
                                # Get right wheel speed [rad/s]
                                self.shared["omega_R"] = encoder.get_velocity()*encoder_angle_conversion
                                omega_sp_r = self.shared["setpoint_delta"]
                                controller_pivot.setpoint = omega_sp_r
                            omega_estimated = observer.get_velocity()
                            voltage_lc = controller_pivot.actuation_signal(omega_estimated) # Get voltage from closed-loop controller
                            theta = encoder.get_position()*encoder_angle_conversion
                            effort_lc = (voltage_lc/V_supply)*100 # Convert voltage to PWM effort percentage
                            motor.set_effort(effort_lc) # Set motor effort based on closed-loop controller output
                            observer.update(voltage_lc, theta)
                            finish_time = time.ticks_us() # Finish time (microseconds)
                            # Convert elapsed time to milliseconds (ms)
                            deadline = time.ticks_add(deadline, t_sample_lf)
                    # Pivot complete:
                    # State transitions to occur once pivot is completed
                    elif (self.shared["pivot_complete"] and not self.shared[pivot_done_key]):
                        self.shared[pivot_done_key] = True
                        motor.set_effort(0)
                        controller_pivot.reset()
                        controller_lc.reset()
                        approach_cup = False
                        controller.setpoint = 5.0
                        deadline = time.ticks_us()
                        initial_position_forward = encoder.get_position()
                        delta_x = 0.0
                        theta = 0.0
                        state = S3_MOVE_FORWARD
                    else:
                        motor.set_effort(0)
                elif state == S7_PIVOT_45_CW:
                    if (
                        motor_indicator == "left"
                        and not s7_request_sent
                        and self.shared.get("s7_ready_right", False)
                    ):
                        self.shared["requested_pivot_angle"] = (
                            self.shared["course_initial_heading"] + angle_45_cw
                        )
                        self.shared["pivot_requested"] = True
                        s7_request_sent = True

                    if(self.shared["pivot_in_progress"] and not self.shared["pivot_complete"] and not self.shared[pivot_done_key]):
                        # Pivot in progress
                        current_time = time.ticks_us()
                        if(time.ticks_diff(deadline,current_time)<=0):
                            encoder.update()
                            #omega_measured = encoder.get_velocity()*encoder_angle_conversion # Measured angular velocity [rad/s]
                            # Add the wheel velocity delta to compensate for change in setpoint
                            if motor_indicator=="left":
                                        # Get left wheel speed [rad/s]
                                self.shared["omega_L"] = encoder.get_velocity()*encoder_angle_conversion
                                omega_sp_l = -self.shared["setpoint_delta"]
                                controller_pivot.setpoint = omega_sp_l
                            elif motor_indicator=="right":
                                # Get right wheel speed [rad/s]
                                self.shared["omega_R"] = encoder.get_velocity()*encoder_angle_conversion
                                omega_sp_r = self.shared["setpoint_delta"]
                                controller_pivot.setpoint = omega_sp_r
                            omega_estimated = observer.get_velocity()
                            voltage_lc = controller_pivot.actuation_signal(omega_estimated) # Get voltage from closed-loop controller
                            theta = encoder.get_position()*encoder_angle_conversion
                            effort_lc = (voltage_lc/V_supply)*100 # Convert voltage to PWM effort percentage
                            motor.set_effort(effort_lc) # Set motor effort based on closed-loop controller output
                            observer.update(voltage_lc, theta)
                            finish_time = time.ticks_us() # Finish time (microseconds)
                            # Convert elapsed time to milliseconds (ms)
                            deadline = time.ticks_add(deadline, t_sample_lf)
                    # State transitions to occur once pivot is complete
                    elif (self.shared["pivot_complete"] and not self.shared[pivot_done_key]):
                        self.shared[pivot_done_key] = True
                        controller_lc.reset()
                        controller_pivot.reset()
                        motor.set_effort(0)
                        start_time = time.ticks_us() # Set startup time
                        #deadline = time.ticks_add(start_time, 80_000)  # 80 ms settle time
                        deadline = start_time
                        initial_position_rev = encoder.get_position() # Log initial positon for reversal
                        state = S8_REVERSE
                    else:
                        motor.set_effort(0)
                elif state == S8_REVERSE:
                    current_time = time.ticks_us()
                    if(time.ticks_diff(deadline,current_time)<=0):
                        # Move in a straight line in the reverse direction with closed-loop control
                        encoder.update()
                        #omega_measured = encoder.get_velocity()*encoder_angle_conversion
                        final_position_rev = encoder.get_position()
                        delta_x_rev = (final_position_rev - initial_position_rev)*encoder_angle_conversion*r_wheel
                        omega_estimated = observer.get_velocity()
                        voltage_rev = controller_rev.actuation_signal(omega_estimated) # Get voltage from closed-loop controller
                        theta = encoder.get_position()*encoder_angle_conversion
                        effort_rev = (voltage_rev/V_supply)*100 # Convert voltage to PWM effort percentage
                        motor.set_effort(effort_rev) # Set motor effort based on closed-loop controller output
                        observer.update(voltage_rev, theta)
                        if delta_x_rev <= -420: # Check if maximum reversal distance has been achieved
                            state = S9_STOP
                        else:
                            deadline = time.ticks_add(deadline,t_sample)
                            state = S8_REVERSE
                elif state == S9_STOP:
                    # Stop the motor
                    motor.set_effort(0)
                    motor.disable()
                else:
                    raise ValueError('Invalid State')
                yield
            except (KeyboardInterrupt, MemoryError):
                motor.set_effort(0)
                motor.disable()
                self.shared["test_status"] = "aborted"
                yield