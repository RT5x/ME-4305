
from pyb import Pin
from time import sleep_us, sleep_ms, ticks_us, ticks_diff

class Ultrasonic:

    def __init__(self):
        self.trig = Pin(Pin.cpu.C11, Pin.OUT_PP)
        self.echo = Pin(Pin.cpu.D2, Pin.IN)
        self.trig.low()

    def read_distance(self):

        # Send a 10 microsecond trigger pulse
        self.trig.low()
        sleep_us(5)
        self.trig.high()
        sleep_us(10)
        self.trig.low()

        # Wait for Echo to go HIGH
        start = ticks_us()

        while self.echo.value() == 0:
            if ticks_diff(ticks_us(), start) > 30000:
                return None

        # Record beginning of Echo pulse
        pulse_start = ticks_us()

        # Wait for Echo to go LOW
        while self.echo.value() == 1:
            if ticks_diff(ticks_us(), pulse_start) > 30000:
                return None

        # Calculate pulse duration
        pulse_end = ticks_us()
        duration = ticks_diff(pulse_end, pulse_start)

        # Calculate distance in centimeters
        distance = (duration * 0.0343) / 2

        return distance


# Test the ultrasonic sensor
sensor = Ultrasonic()

while True:
    distance = sensor.read_distance()

    if distance is not None:
        print("Distance:", distance, "cm")
    else:
        print("No echo detected")

    sleep_ms(250)
