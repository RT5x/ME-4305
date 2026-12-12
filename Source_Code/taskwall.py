# ME 4305 Term Project
# Wall detector task (Ultrasonic Sensor)
# Authors: Adam Ghatta and Alvey Jardines

# Imports
from pyb import Pin, ExtInt
from time import sleep_us, sleep_ms, ticks_us, ticks_diff

class Ultrasonic:
    # Initialization
    def __init__(self, shared):
        self.trig = Pin(Pin.cpu.C11, Pin.OUT_PP)
        self.echo = Pin(Pin.cpu.D2, Pin.IN)
        self.trig.low()
        self.shared = shared
        self.interval = 100_000 # 100ms interval
        self.status = "idle"
        self._state = 0
        self.last_trigger = ticks_us()
        self.pulse_end = 0.0
        self.pulse_start = 0.0
        self.interrupt = ExtInt(self.echo, ExtInt.IRQ_RISING_FALLING, Pin.PULL_NONE, self.callback_fcn)
    # FSM to compute distance to wall
    def callback_fcn(self, line): # Callback function triggered for interrupts
        if self.status == "wait_for_rising_edge":
            if self.echo.value() == 1:
                self.pulse_start = ticks_us()
                self.status = "wait_for_falling_edge"
        elif self.status == "wait_for_falling_edge":
            if self.echo.value() == 0:
                self.pulse_end = ticks_us()   
                self.status = "compute_time" 

    def read_distance(self):
        S0_INIT = 0
        S1_COMPUTE_DISTANCE = 1
        S2_EXIT = 2
        self._state = 0
        t_now = 0.0 # Time [us]
        state = self._state
        self.shared["wall_detected"] = False
        while True:
            try:
                if state == S0_INIT:
                    self.status = "idle"
                    if self.shared["detect_wall"]:
                        self.trig.low()
                        self.shared["wall_detected"] = False
                        state = S1_COMPUTE_DISTANCE
                    else:
                        state = S0_INIT # Remain in State 0 until wall detection is requested
                elif state == S1_COMPUTE_DISTANCE:
                    if not self.shared["detect_wall"]:
                        self.status = "idle"
                        state = S0_INIT
                    else:
                        # Read from the sensor
                        t_now = ticks_us()
                        if self.status == "compute_time": # Both end and start pulse available
                            duration = ticks_diff(self.pulse_end, self.pulse_start)
                            # Calculate distance in centimeters
                            distance = (duration * 0.0343) / 2 # Distance [cm]
                            self.status = "idle"
                            if distance > 4.0: # Minimum distance threshold for wall detection [cm]
                                self.shared["wall_detected"] = False
                                state = S1_COMPUTE_DISTANCE
                            else: # Wall detected
                                self.shared["wall_detected"] = True
                                self.trig.low()
                                self.status = "idle"
                                state = S2_EXIT
                        elif ticks_diff(t_now, self.last_trigger) >= self.interval:
                            self.last_trigger = t_now
                        # Send a 10 microsecond trigger pulse
                            self.status = "wait_for_rising_edge"
                            self.trig.low()
                            sleep_us(5)
                            self.trig.high()
                            sleep_us(10)
                            self.trig.low()
                elif state == S2_EXIT:
                    self.shared["detect_wall"] = False
                    self.status = "idle"
                    state = S0_INIT
                else:
                    raise ValueError('Invalid State')
                yield
            except (ValueError, MemoryError):
                yield

