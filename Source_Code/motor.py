# ME 4305 Lab0x03 - Motor Driver Class
# Authors: Adam Ghatta, Alvey Jardines

from pyb import Pin, Timer
import pyb

class Motor:
        # A motor driver interface encapsulated in a Python class. Works with
        # motor drivers using separate PWM and direction inputs such as the DRV8838
        # drivers present on the Romi chassis from Pololu.
        def __init__(self, pwm_pin: Pin, dir_pin: Pin,
                     nslp_Pin: Pin, tim: Timer, chan: int):

            # Stores a copy of each input parameter as an attribute
            self._dir_pin = Pin(dir_pin, mode=Pin.OUT_PP)
            self._nslp_pin = Pin(nslp_Pin, mode=Pin.OUT_PP)
            self._pwm_chan = tim.channel(chan,
                                         pin=pwm_pin,
                                         mode=Timer.PWM
                                         ,pulse_width_percent=0)
                                          
        def enable(self):
            # Enables the motor driver by taking it out of sleep mode into brake mode
            self._nslp_pin.high()
            self._pwm_chan.pulse_width_percent(0) # Set motor effort to zero (brake mode) on startup
            
        def disable(self):
            # Disables the motor driver by taking it into sleep mode
            self._nslp_pin.low()
            
        def set_effort(self, effort: float): 
            # Sets the present effort requested from the motor based on an input value
            # between -100 and 100
            if effort > 100: # Handle saturation case if input exceeds 100
                 effort = 100 # Set effort to 100% in the forward direction if input > 100%
                 print("Warning: Input effort value must be between -100 and 100. Effort set to 100.")
            elif effort < -100:
                 effort = -100 # Set effort to 100% in reverse direction if input < -100%
                 print("Warning: Input effort value must be between -100 and 100. Effort set to -100.")

            if effort < 0:
                self._dir_pin.high() # Sets the motor direction to reverse
                self._pwm_chan.pulse_width_percent(abs(effort))
            else: # Effort > 0 (positive)
                 self._dir_pin.low() # Sets the motor direction to forward
                 self._pwm_chan.pulse_width_percent(abs(effort))

# Code in this block will run when this file is run as a script, but not when used as a module in other files.
if __name__ == "__main__":
        # Both motors can use the same timer but different channels
        pwm_tim = Timer(4, freq=20_000)
        left_motor = Motor(Pin.cpu.A0, Pin.cpu.C10, Pin.cpu.C12, pwm_tim, 1)
        right_motor = Motor(Pin.cpu.A1, Pin.cpu.C5, Pin.cpu.C4, pwm_tim, 2)
        
        left_motor.enable()
        right_motor.enable()
        
        left_motor.set_effort(42)
        right_motor.set_effort(-42)