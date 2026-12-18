from pyb import I2C
from IMU_driver import BNO055
from IMU_calibration import load_calibration as load_imu_calibration
from time import sleep_ms

# IMU Initialization
# This whole block is used to initialize the IMU and make sure the imu_profile is stored on Romi
# //-------------------------------------------//

# Initialize the I2C
i2c = I2C(2, I2C.CONTROLLER, baudrate=100000)
# Create the IMU driver class object (an instance of the IMU driver class)
imu = BNO055(i2c)

# Configure the IMU's axes to align with Romi's and output units to be radians
imu.config_mode()
imu.configure_axes()
imu.set_units_rad()

# Load the calibration profile from the saved json file
imu_calibration_profile = load_imu_calibration("imu_calibration.json")

# Write the calibration profile to the memory of the IMU
# calibration_writing() automatically puts the IMU in IMU_MODE at the end of its call
imu.calibration_writing(imu_calibration_profile["profile"])

# //-------------------------------------------//
def main():

    while True:
        print(f"Heading: {imu.euler()[0]} rad")
        print(f"Yaw Rate: {imu.yaw_rate()} rad/s")

        sleep_ms(500)

if __name__ == "__main__":

    main()