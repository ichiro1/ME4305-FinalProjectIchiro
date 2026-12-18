from pyb import Pin, ADC, Timer
from array import array

# Defining the sensor class
class LineSensor:

    def __init__(self):
            
        self._sensor_pins =(  
            Pin.cpu.C5,     #  Index 1
            Pin.cpu.C0,     #  Index 2
            Pin.cpu.B1,     #  Index 3
            Pin.cpu.C1,     #  Index 4
            Pin.cpu.C4,     #  Index 5
            Pin.cpu.B0,     #  Index 6
            Pin.cpu.A7,     #  Index 7
            Pin.cpu.A4,     #  Index 8
            Pin.cpu.A6,     #  Index 9
            Pin.cpu.A1,     #  Index 10
            Pin.cpu.C3,     #  Index 11
            Pin.cpu.A0,     #  Index 12
            Pin.cpu.C2      #  Index 13
            )
        # ADC object for all the sensor pins
        self._sensors = tuple(ADC(pin) for pin in self._sensor_pins)

        # object for an array of the sensors 1 - 13
        self._num_sensors = len(self._sensors)

        # this stores the raw readings from every sensors 
        self._raw_readings = [0] * self._num_sensors
        # array for storing the combined averages
        self._averages = [0] * self._num_sensors

        # ADC sample settings
        self._samples = 10                 # I am pretty sure the sample size is 10 as an arbitrary amount of points for each 
                                           # sensor we want to measure from.
        
        # lab says we should not use more than 5000 Hz
        # This is essentially the adc timer where we will be using channel 5 and of course the frequency of 5000
        self._adc_timer = Timer( 5, freq = 5000)

        # 13 buffers which are arrays storing the ADC readings
        # H is essentially denoting the amount of storage the buffer can have, in this case H represents an unsigned 16 bit integer
        self._adc_buffers = tuple(array('H', [0]* self._samples) for _ in range(self._num_sensors))


    # Reading the sensor Data
    def read_raw_data(self):

        for i in range(self._num_sensors):

            self._raw_readings[i] = self._sensors[i].read()

        return self._raw_readings       # returns the raw sensor data reading which I guess we still need to post process

    # reading and returning the averages of the measured sensor data
    def avg_read_data(self):

        success = ADC.read_timed_multi(self._sensors, self._adc_buffers, self._adc_timer)

        if not success:
            raise RuntimeError("ADC Aquisition Overrun")

        for i in range(self._num_sensors):

            total = 0

            for reading in self._adc_buffers[i]:

                total += reading

            self._averages[i] = total/self._samples

        return self._averages     # returns 13 separate means for each of the 13 sensors

    def calibrate(self):

        input("Place sensors over BLACK and press Enter")
        black = self.avg_read_data().copy()

        input("Place sensors over WHITE and press Enter")
        white = self.avg_read_data().copy()

        return black, white