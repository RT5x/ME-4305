from pyb import I2C
from imu import BNO055
from time import sleep

i2c = I2C(1, I2C.CONTROLLER)
print("I2C addresses:", i2c.scan())

imu = BNO055(
    i2c,
    "IMU",
    "Sensor_+X_left|sensor_+Z_up|sensor_+Y_rear"
)
sleep(0.1)

for i in range(2000):
    print("Orientation [rad]:", imu.euler())
    print("Angular velocity [rad/s]:", imu.gyr())
    print(imu.euler()[0])
    print(imu.gyr()[0])
    sleep(0.1)

print("IMU test finished.")