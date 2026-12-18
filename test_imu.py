from pyb import I2C
from time import sleep_ms

#................................................
# Verify I2C communication
# The "devices" should be 0x28 (decimal 40) becuase that is the LOW I2C address (the HIGH one is 0x29)

# Initialize I2C2 peripheral
i2c = I2C(2, I2C.CONTROLLER, baudrate=100000)

# Allow the BNO055 time to finish starting up
sleep_ms(700)

# Check to see if any devices are connected to I2C bus 2
devices = i2c.scan()

print("Detected devices:", devices)
#................................................
# Verify the IMU's identity 

# Read the CHIP_ID register (register 0x00 and should return a value of 0xA0)
chip_id = i2c.mem_read(1, 0x28, 0x00)

print("CHIP_ID:", hex(chip_id[0]))
#................................................