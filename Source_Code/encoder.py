# ME 4305 Lab0x03 - Encoder Driver Class
# Authors: Adam Ghatta, Alvey Jardines

import time
from time import ticks_us, ticks_diff   # Use to get dt value in update()
import pyb
from pyb import Pin, Timer


class Encoder:
    # A quadrature encoder decoding interface encapsulated in a Python class

    def __init__(self, tim: Timer, chA_pin: Pin, chB_pin: Pin):
        # Initializes an Encoder object
        self.chA_out = tim.channel(1,pin=chA_pin,mode=pyb.Timer.ENC_AB) # channel A output
        self.chB_out = tim.channel(2,pin=chB_pin,mode=pyb.Timer.ENC_AB) # channel B output
        self.position   = 0     # Total accumulated position of the encoder
        self.prev_count = 0     # Counter value from the most recent update
        self.delta      = 0     # Change in count between last two updates
        self.dt         = 0     # Amount of time between last two updates
        self.AR = 65535         # Autoreload value for 16-Bit timer (65,535)
        self.prev_time = time.ticks_us()
        self.tim = tim      # Access timer object used to create timer

    def update(self):
        # Runs one update step on the encoder's timer counter
        # Keep track of the change in count and check for counter reload
        current_count = self.tim.counter()
        self.delta = current_count - self.prev_count
        if self.delta > 0.5*(self.AR+1):  # Check for timer underflow
            self.delta -= self.AR+1
        elif self.delta < -0.5*(self.AR+1): # Check for timer overflow
            self.delta += self.AR+1
        else:
            self.delta += 0     # If no reload, simply use the computed delta

        self.position += self.delta  # Increment position counter using delta
        current_time = time.ticks_us() # Get the current time in microseconds
        self.dt = time.ticks_diff(current_time, self.prev_time)/1e6 # time delta in seconds
        self.prev_time = current_time # Update the count for the next update
        self.prev_count=current_count # Update the previous count
        pass
            
    def get_position(self):
        # Returns the most recently updated value of position as determined
        # within the update() method
        return self.position #
               
    def get_velocity(self):
        # Returns a measure of velocity using the the most recently updated
        # value of delta as determined within the update() method
        if self.dt > 0:
            return self.delta / self.dt

        else:
            return 0
    
    def zero(self):
        # Sets the present encoder position to zero and causes future updates
        # to measure with respect to the new zero position
        self.tim.counter(0)
        self.delta = 0
        self.position = 0

        # Make the current hardware counter the new reference point
        self.prev_count = self.tim.counter()

        # Reset timing reference
        self.prev_time = ticks_us()
        pass

  
