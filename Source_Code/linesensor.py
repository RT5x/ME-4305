from pyb import ADC, Timer, Pin
from array import array
from line_calibration import save_calibration, load_calibration, validate_calibration
import json
from time import sleep_us

class LineSensor:

    def __init__(self):

        #13 pins for the line sensor array change them
        pins= [
            "PA0", "PA1", "PA4", "PB0", "PC1", "PC0", "PC2",
            "PC3", "PC5", "PB1", "PC4", "PA6", "PA7"
        ]
        led_pins = ["PH0","PH1"]
        self.adcs = [ADC(pin) for pin in pins]
        self.even_ctrl = Pin(Pin.cpu.H0, mode = Pin.OUT_PP)
        self.odd_ctrl = Pin(Pin.cpu.H1, mode = Pin.OUT_PP)
        self.timer = Timer(6, freq=5000)  # 1 kHz timer for ADC sampling
        self.values = array('H', [0] * len(pins))  # Store ADC readings
        self.buffers = tuple(array('H', [0] * 10) for _ in pins)

        #calibration values
        self.black = None
        self.white = None

        #minimun acceptable contrast value for the line sensor to detect a line
        self.min_span = 50     
        # Sensor channel numbers in ADC reading order
        self.channels = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13]


    def read_values(self):
            # Read 10 samples from each ADC channel
            self.even_ctrl.high()
            self.odd_ctrl.high()
            Good = ADC.read_timed_multi(self.adcs, self.buffers, self.timer)

            if not Good:  
                 raise RuntimeError("ADC acquisition failed")
            # Turn off IR LEDs once data is collected to conserve battery
            self.even_ctrl.low()
            self.odd_ctrl.low()
            
            #calculate the average of the 10 samples for each channel
            for i in range(len(self.adcs)):
                self.values[i] = (sum(self.buffers[i]) // len(self.buffers[i]))
                #print(self.values[i])
            return self.values

    def calibrate(self,filename,min_span,adc_max=4095):

        #ask the user to place the sensor over a black surface and press Enter to continue

        input("place sensor over black surface and press Enter to continue")

        #store the black calibration values
        self.black= list(self.read_values())

        #ask the user to place the sensor over a white surface and press Enter to continue

        input("place sensor over white surface and press Enter to continue")

        #store the white calibration values
        self.white= list(self.read_values())

        #store calibration values into a dictionary
        calibration = {
            "channels": self.channels,
            "black": self.black,
            "white": self.white
        }

        #check and save file to json

        save_calibration(filename, calibration, calibration["channels"], min_span, adc_max)

        print("Calibration complete")

        return calibration

    def load_calibration(self,filename,min_span,adc_max=4095):
        channels = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13]
        #load calibration values from json file
        calibration = load_calibration(filename,channels, min_span,adc_max)

        self.black = calibration["black"]
        self.white = calibration["white"]

        print("Calibration loaded from file: " + filename)

        return calibration

    



    

