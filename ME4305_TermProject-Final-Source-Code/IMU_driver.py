from micropython import const
from struct import calcsize, unpack_from
from time import sleep_ms

# ~~~
# Configuration instructinos when this driver is called in other code files
# Upon initialization call in this order:
# config_mode()
# configure_axes()
# set_units_rad()
# calibration_writing(calibration_profile)

# imu_mode() below not needed to be called because it is included in calibration_writing(), but this is left here just to note that it switches back to imu_mode
# after writing the calibration profile
# imu_mode()
# ~~~


class BNO055:

    # Class attributes (shared by all objects of this class)
    DEV_ADDR = const(0x28)
    CONFIG_MODE = const(0x00)
    IMU_MODE = const(0x08)
    # The address of OPR_MODE is 0x3D according to section 4.3 of the data sheet (this is the register address that we want to modify to set to IMU or CONFIG mode)
    OPR_MODE = const(0x3D)
    # UNIT_SEL is the address that lets us change the output units of the different sensors
    UNIT_SEL = const(0x3B)
    AXIS_MAP_CONFIG = const(0x41)
    AXIS_MAP_SIGN = const(0x42)
    # This is the address the calibration profile will be written to when calibration_writing is called
    CALIBRATION_PROFILE_ADDR = const(0x55)

    class reg:

        # Nested class attributes

        #------------------------------------------------
        # Euler Data Registers
        
        # EUL_DATA_X (heading) MSB as an unsigned 8-bit integer
        EUL_HEADING_MSB = (const(0x1B), b"<B")
        # EUL_DATA_X (heading) LSB as an unsigned 8-bit integer
        EUL_HEADING_LSB = (const(0x1A), b"<B")
        # All of EUL_DATA_X (heading) as a signed 16-bit integer 
        EUL_HEADING = (const(0x1A), b"<h")
        # All of the EUL_DATA where the first 2 bytes are the X (heading), 
        # second 2 bytes are the Y (roll), and third 2 bytes are the Z (pitch)
        EUL_DATA_ALL = (const(0x1A), b"<hhh")
        #------------------------------------------------

        #------------------------------------------------
        # Gyroscope Registers

        # This is where the yaw rate is store
        # GYR_Z includes both the LSB at 0x18 and MSB at 0x19
        GYR_Z = (const(0x18), b"<h")
        #------------------------------------------------

        #------------------------------------------------
        # Chip and Sensor Registers

        # The registers are interpreted as being unsigned because they are identification
        # codes rather than measurements that could be negative

        # The chip register is at 0x00 and is an unsigned 8-bit integer
        CHP_ID = (const(0x00), b"<B")
        # The accelerometer register is at 0x01 and is an unsigned 8-bit integer
        ACC_ID = (const(0x01), b"<B")
        # The gyroscope register is at 0x03 and is an unsigned 8-bit integer
        GYR_ID = (const(0x03), b"<B")
        #------------------------------------------------

        #------------------------------------------------
        # Calibration Registers

        CALIB_STAT = (const(0x35), b"<B")
        # Make the calibration profile so that it stores the data as 22 unsigned 8-bit bytes
        # This makes it so that they haven't been interpreted yet and it is just the byte values that are being stored
        CALIBRATION_PROFILE = (const(0x55), b"<22B")
        #------------------------------------------------

    def __init__(self, i2c):
        # Address of the i2c
        self._i2c = i2c
        self._buf = bytearray((0 for n in range(22)))

        # DO NOT DELETE THIS. IT IS NOTES ABOUT HOW TO USE THE mem_write() and mem_read() !
        # self._i2c.mem_write( data we want to write , i2c address of the device (DEV_ADDR), address of the internal register we want to write to )

    def _read_reg(self, reg):
        # Determine number of bytes to read
        length = calcsize(reg[1])

        # Create a memoryview object of the size 0 up to but not including length
        buf = memoryview(self._buf)[:length]

        # Read from the I2C bus into the memoryview
        self._i2c.mem_read(buf, self.DEV_ADDR, reg[0])

        # Unpack the bytes into a tuple
        return unpack_from(reg[1], buf)
    
    #------------------------------------------------
    # Configure the axes

    def configure_axes(self):
        # Set which axes on the IMU correspond to which axes on Romi
        # And then set if the axes on the IMU should have their sign flipped to match that of Romi

        # Make sure the IMU is in CONFIG_MODE
        self.config_mode()

        # Overall axes changes needed:
        # IMU x to Romi y
        # IMU y to Romi x
        # IMU -z to Romi z

        # Switching axes
        # IMU x to y
        # IMU y to x
        # IMU z to z

        self._i2c.mem_write(0b00100001, self.DEV_ADDR, self.AXIS_MAP_CONFIG)

        # Now that the axes are switched, the sign changes apply to the "new" IMU axes that correspond to the correct Romi axes. 
        # Therefore:
        # IMU y to y
        # IMU x to x
        # IMU -z to z

        # Switching directions of those axes
        self._i2c.mem_write(0b00000001, self.DEV_ADDR, self.AXIS_MAP_SIGN)       
    #------------------------------------------------

    #------------------------------------------------
    # Get the head, roll, and pitch

    def euler(self):
        # This method uses the nested class and the _read_reg method above to return head, roll, pitch all in radians

        # This will give head, roll, and pitch in counts (900 counts = 1 radian)
        head, roll, pitch = self._read_reg(BNO055.reg.EUL_DATA_ALL)

        return (head / 900, roll / 900, pitch / 900)
    #------------------------------------------------

    #------------------------------------------------
    # Get the yaw rate

    def yaw_rate(self):
        # This method returns the chassis yaw rate in rad/s
        
        # This will give yaw rate in raw counts (dividing by 900 will make it rad/s)
        yaw_rate = self._read_reg(BNO055.reg.GYR_Z)[0]

        return yaw_rate / 900
    #------------------------------------------------

    #------------------------------------------------
    # Setting the operating mode

    def imu_mode(self):
        
        # Set the operating mode by writing the code to the I2C address of the IMU
        self._i2c.mem_write(self.IMU_MODE, self.DEV_ADDR, self.OPR_MODE)

        # Going from CONFIG_MODE to any mode requires 7 ms (Table 3.6), so delay 8 ms so its 7 ms plus 1 ms for extra room
        sleep_ms(8)

    def config_mode(self):
        
        # Set the operating mode by writing the code to the I2C address of the IMU
        self._i2c.mem_write(self.CONFIG_MODE, self.DEV_ADDR, self.OPR_MODE)

        # Going from any mode to CONFIG_MODE requires 19 ms (Table 3.6), so delay 20 ms so its 19 ms plus 1 ms for extra room
        sleep_ms(20)
    #------------------------------------------------

    #------------------------------------------------
    # Setting the output units to be in radians

    def set_units_rad(self):

        # THIS MUST ONLY BE DONE WHEN THE BNO055 IS IN config_mode
        self._i2c.mem_write(0b00000110 , self.DEV_ADDR, self.UNIT_SEL)
    #------------------------------------------------

    #------------------------------------------------
    # Calibration

    def calibration_status(self):
        # See if the the gyroscope and accelerometer are fully calibrated
        
        # Gyroscope will is fully calibrated if a 3 is read
        # Accelerometer is fully calibrated if a 3 is read

        calibration_status = self._read_reg(BNO055.reg.CALIB_STAT)

        # Use bitwise operations to isolate the two specific bits desired
        # Will give an integer value from 0 - 3 for each
        acc_stat = (calibration_status[0] >> 2) & 0b11
        gyr_stat = (calibration_status[0] >> 4) & 0b11

        return (acc_stat, gyr_stat)

    def calibration_reading(self):
        # Read the calibration profile so you can have it to save as a JSON using another file

        # Make sure its in CONFIG_MODE
        self.config_mode()

        # Read the calibration profile
        calibration_profile = self._read_reg(BNO055.reg.CALIBRATION_PROFILE)

        # Maybe switch it back to IMU_MODE so its consistent with calibration_writing

        return calibration_profile

    def calibration_writing(self, calibration_profile):
        # This called in another file and this method will take the calibration_profile readings you already have 
        # saved in a JSON and write them to the 22 Bytes in memory
        # This method will only be called during start-up so its ok if its blocking

        #................................................
        # Validate data
        
        # Check to see that calibration profile has 22 bytes
        if len(calibration_profile) != 22:
            raise ValueError("Incorrect Calibration Profile Size")

        # Check to see that each byte is an integer in the range 0 to 255
        for index, value in enumerate(calibration_profile):
            if type(value) is not int or not (0 <= value <= 255):
                raise ValueError(f"Invalid calibration byte at index {index} and value {value}")
        #................................................

        # Make sure its in CONFIG_MODE
        self.config_mode()

        # Convert calibration_profile from a tuple or list of integers into a bytearray that mem_write() can accept
        calibration_profile_bytes = bytearray(calibration_profile)

        # Write the 22 bytes to memory
        self._i2c.mem_write(calibration_profile_bytes, self.DEV_ADDR, self.CALIBRATION_PROFILE_ADDR)

        # Change the operation more to IMU_MODE
        self.imu_mode()
    #------------------------------------------------


