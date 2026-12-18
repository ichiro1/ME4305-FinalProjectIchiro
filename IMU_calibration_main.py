# imports to get the calibration started

from pyb import I2C
from time import sleep_ms

from IMU_driver import BNO055
from IMU_calibration import save_calibration
from IMU_calibration import load_calibration



# --------------------------------------------------
# Initialize I2C and the IMU
# --------------------------------------------------

i2c = I2C(2, I2C.CONTROLLER, baudrate=100000) 
imu = BNO055(i2c)


# --------------------------------------------------
# Configure the IMU
# --------------------------------------------------

imu.config_mode()
imu.configure_axes()
imu.set_units_rad()
imu.imu_mode()


# --------------------------------------------------
# Wait for calibration
# --------------------------------------------------

while True:
    acc_stat, gyr_stat = imu.calibration_status()

    print("Accelerometer:", acc_stat,
          "Gyroscope:", gyr_stat)

    if acc_stat == 3 and gyr_stat == 3:
        print("Both sensors report full calibration.")
        
        break

    sleep_ms(500)

input("Complete the six orientations, then press Enter to save: ")


# --------------------------------------------------
# Read the 22-byte calibration profile
# --------------------------------------------------

calibration_profile = imu.calibration_reading()


# --------------------------------------------------
# Prepare the calibration dictionary
# --------------------------------------------------

calibration = {
    "mode": 0x08,
    "axis_map_config": 0b00100001,
    "axis_map_sign": 0b00000001,
    "unit_sel": 0x06,
    "mounting": "romi_mount_v1",
    "profile": list(calibration_profile)
}


# --------------------------------------------------
# Save calibration to JSON
# --------------------------------------------------

save_calibration("imu_calibration.json", calibration)


# --------------------------------------------------
# Return to IMU mode
# --------------------------------------------------

imu.imu_mode()

print("IMU calibration saved successfully!")
