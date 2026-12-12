# Lab 0x07
# BNO055 Driver and IMU calibration helper

from micropython import const
from struct import calcsize, unpack_from
from time import sleep, time
import json
from math import pi 

class BNO055:
    DEV_ADDR = const(0x28)
    
    class reg:
        EUL_HEADING_MSB = (const(0x1F), b"<B")
        EUL_HEADING_LSB = (const(0x1E), b"<B")
        EUL_HEADING = (const(0x1E),b"<h")
        EUL_DATA_ALL = (const(0x1A), b"<hhh")
        GYR_DATA_ALL = (const(0x14), b'<hhh')
        ACCEL_DATA_ALL = (const(0x08), b"<hhh")
        ACCEL_X = (const(0x08), b"<h")
        ACCEL_Y = (const(0x0A), b"<h")
        ACCEL_Z =(const(0x0C), b"<h")
        CALIB_STAT = (const(0x35), b"<B")
        ACC_OFFSET_X_LSB = (const(0x55), b"<h")
        ACC_XYZ_OFFSETS_ALL = (const(0x55), b"<hhh")
        GYR_OFFSET_X_LSB = (const(0x61), b"<h")
        GYR_XYZ_OFFSETS_ALL = (const(0x61), b"<hhh")
        ACC_RADIUS_LSB = (const(0x67), b"<H")
        ACC_RADII_ALL = (const(0x67), b"<HH")
        CALIB_BLOCK = (const(0x55), b"<hhhhhhhhhHH")
       

    def __init__(self, i2c, input_mode, config):
        self._i2c = i2c
        self._buf = bytearray((0 for n in range(22)))
        self.calibrated = False
        self.mount_config = config 
        self.selected_mode = input_mode
        self._calib_data = bytearray((0 for n in range(22)))
        self.mode_LUT = {"CONFIGMODE": 0x00, "ACCONLY": 0x01, "MAGONLY": 0x02, 
                         "GYROONLY": 0x03, "ACCMAG": 0x04, "ACCGYRO": 0x05,"MAGGYRO": 0x06,
                         "AMG": 0x07, "IMU": 0x08, "COMPASS": 0x09, 
                         "M4G": 0x0A, "NDOF_FMC_OFF": 0x0B, "NDOF": 0x0C}
        self.modes = {"CONFIGMODE", "ACCONLY", "MAGONLY", 
                         "GYROONLY", "ACCMAG", "ACCGYRO","MAGGYRO",
                         "AMG", "IMU", "COMPASS", 
                         "M4G", "NDOF_FMC_OFF", "NDOF"}
        self.mode = self.mode_LUT[input_mode] # Select operating mode [Default = IMU Mode]
        i2c.mem_write(self.mode,self.DEV_ADDR,0x3D)


    def mode_select(self,mode_selection):
        mode = self.mode_LUT[mode_selection]
        return mode
    def validate_calibration(self,calibration):
        mode, config, calib_data = calibration["mode"], calibration["mounting_config"], calibration["full_calibration_block"]
        if len(calib_data) != 11: #MSB and LSB combined for 11 values = 22 bytes
            raise ValueError("Calibration block must be of the correct length [11 Bytes]")
        if self.selected_mode not in self.modes:
            raise ValueError("Input mode invalid")
        return calibration
        
    def save_calibration(self, filename, calibration):
        # Write the JSON file if calibrated
        if self.calibrated == True:
            with open(filename, "w") as file:
                json.dump(calibration, file)
            print("Calibration file saved to: " + filename)
        else:
            print("Error: Calibrate before saving.\n")

    def load_calibration(self, filename):
        # Read and validate; startup code reports errors or repeats calibration.
        with open(filename, "r") as file:
            calibration = json.load(file)
        self.validate_calibration(calibration)
        return calibration

    def _read_reg(self, reg):
        # Determine number of bytes to read
        length = calcsize(reg[1])

        # Create a memoryview object of the right size
        buf = memoryview(self._buf)[:length]

        # Read from the I2C bus into the memoryview
        self._i2c.mem_read(buf, self.DEV_ADDR, reg[0])

        # Unpack the bytes into a tuple
        return unpack_from(reg[1], buf)

    def euler(self): # Read angular orientation from IMU
        head, roll, pitch = self._read_reg(BNO055.reg.EUL_DATA_ALL) # Counts
        return ((-head/16)*(pi/180), (roll / 16)*(pi/180), (pitch / 16)*(pi/180)) # radians
    
    def gyr(self): # Read values from gyroscope
        yaw_rate, roll_rate, pitch_rate = self._read_reg(BNO055.reg.GYR_DATA_ALL) # Counts/sec
        return ((-yaw_rate/16)*(pi/180), (roll_rate / 16)*(pi/180), (pitch_rate / 16)*(pi/180)) # rad/s
    def accel(self): # Read data from the accelerometer (Default units are 1 LSB = 1 mg)
        ax = self._read_reg(BNO055.reg.ACCEL_X)[0] #extract the first element from the tuple
        ay = self._read_reg(BNO055.reg.ACCEL_Y)[0]#extract the first element from the tuple
        az = self._read_reg(BNO055.reg.ACCEL_Z)[0]#extract the first element from the tuple
        return (-ay/100, ax/100, az/100) # Return acceleration in m/s^2 (1 m/s^2 = 100 LSB)
    def calibrate(self, filename): # Calibration sequence for the IMU
        self.calibrated = False
        try:
                # Calibrate the Gyroscope
                input("Ensure the IMU is stationary before calibrating the gyroscope. \n")
                while True:
                    # Read Gyroscope
                    calib_status = self._read_reg(BNO055.reg.CALIB_STAT)[0] #extract the first element from the tuple
                    gyr_stat = (calib_status >> 4) & 3
                    acc_stat = (calib_status >> 2) & 3
                    print(f"Accel status: {acc_stat}, Gyro status: {gyr_stat}\n")
                    if gyr_stat == 3:
                        print("Correct gyrometer calibration status reached.\n")
                        gyr_calib = True
                        break
                sleep(1) # Wait a second before starting accelerometer calibration imported sleep dir
                # Calibrate the accelerometer
                test_axes = {0: "+X",1: "+Y",2: "+Z",3:"-X",4:"-Y",5:"-Z"}
                print("Accelerometer Calibration sequence: \n")
                for i in range(6): # Calibrate accelerometer on each face
                    input("Position " + str(i+1) + ": Place Romi with the IMU " + test_axes[i] + "axis facing up. \n")
                    while True:
                        # Read from accelerometer
                        calib_status = self._read_reg(BNO055.reg.CALIB_STAT)[0] #extract the first element from the tuple
                        gyr_stat = (calib_status >> 4) & 3
                        acc_stat = (calib_status >> 2) & 3
                        print(f"Accel status: {acc_stat}, Gyro status: {gyr_stat}\n")
                        if acc_stat == 3:
                            print("Correct accelerometer calibration status reached.\n")
                            acc_calib = True
                            break
                # Read calibration data
                self._calib_data = self._read_reg(BNO055.reg.CALIB_BLOCK)
                calibration = {
                "mode": self.mode,
                "mounting_config": self.mount_config,
                "full_calibration_block": self._calib_data
                }
                print("IMU calibration complete. \n")
                self.calibrated = True
                self.save_calibration(filename,calibration)
        except KeyboardInterrupt:
            print("Calibration interrupted. Restart the program. \n")
            self.calibrated = False
        return
    

