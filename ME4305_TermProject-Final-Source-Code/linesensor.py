from pyb import Pin, ADC, Timer
from array import array

# Defining the sensor class
class LineSensor:

    def __init__(self, index_one: Pin, index_two: Pin, index_three: Pin, index_four: Pin, index_five: Pin, index_six: Pin, index_seven: Pin,
                 index_eight: Pin, index_nine: Pin, index_ten: Pin, index_eleven:Pin, index_twelve:Pin, index_thirteen: Pin):

        self._sensor_pins = (
            index_one,
            index_two,
            index_three,
            index_four,
            index_five,
            index_six,
            index_seven,
            index_eight,
            index_nine,
            index_ten,
            index_eleven,
            index_twelve,
            index_thirteen
        )

        # ADC object for all the sensor pins
        # Store the 13 ADC objects in a tuple, preserving sensor order
        # Each object's .read() method returns a 12-bit ADC value (0-4095)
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
        # This is essentially the adc timer where we will be using channel 5 and a frequency of 5000
        self._adc_timer = Timer(5, freq = 5000)

        # 13 buffers which are arrays storing the ADC readings
        # H is essentially denoting the amount of storage the buffer can have, in this case H represents an unsigned 16 bit integer
        self._adc_buffers = tuple(array('H', [0]* self._samples) for _ in range(self._num_sensors))
        # ^^ The ADC.read_timed_multi() puts the values into a corresponding buffer, so this tuple stores all the buffer arrays together
        # but they are still mutable inside each array within the tuple

        # Weight list initialization
        self._weights = [0] * self._num_sensors


    # Reading the sensor Data
    def read_raw_data(self):

        for i in range(self._num_sensors):

            self._raw_readings[i] = self._sensors[i].read()
            # This gets the voltage output for each sensor and records it in raw_readings

        return self._raw_readings       # returns the raw sensor data reading which I guess we still need to post process

    # reading and returning the averages of the measured sensor data
    def avg_read_data(self):

        success = ADC.read_timed_multi(self._sensors, self._adc_buffers, self._adc_timer)
        # This stores the ADC readings in the buffers and then returns true if it works
        
        if not success:
            raise RuntimeError("ADC Aquisition Overrun")

        for i in range(self._num_sensors):

            total = 0

            for reading in self._adc_buffers[i]:

                total += reading
                # total is the accumulated account of all the readings

            self._averages[i] = total/self._samples

        return self._averages     # returns 13 separate means for each of the 13 sensors

    # implement normalization and clipping for an individual channel
    def per_channel_normalization(self, a_i, W_i, B_i):

        self._a_i = a_i
        self._W_i = W_i
        self._B_i = B_i

        # per-channel normalization
        self._q_i = (self._a_i - self._W_i) / (self._B_i - self._W_i)

        # Calculate dimensionless weight with clipping
        self._w_i = min(1, max(0, self._q_i))

        return self._w_i

    # normalization for all the channels
    # this uses the individual method for normalization inside of this
    def normalize_all(self, W_i, B_i):
        
        readings = self.avg_read_data()

        #self._weights = [0] * self._num_sensors
        #^ moved to init()

        for i in range(self._num_sensors):

            self._weights[i] = self.per_channel_normalization(
                readings[i],
                W_i[i],
                B_i[i]
            )

        return self._weights

    # Find the centroid of the data
    def centroid(self):

        # this is the lateral positions of each channel from 1 (fathest port) to 13 (farthest starboard)
        y_i = [24, 20, 16, 12, 8, 4, 0, -4, -8, -12, -16, -20, -24]   # mm

        # initialize the numerator and denominator to be zeros for the sum
        self._centroid_numerator = 0
        self._centroid_denominator = 0

        for i in range(self._num_sensors):

            self._centroid_numerator += y_i[i] * self._weights[i]
            self._centroid_denominator += self._weights[i]

        # Check for divide by zero error and have the steering update skip if it gets a None
        if self._centroid_denominator == 0:
            return None

        # Centroid calculation in mm
        self._y_hat = self._centroid_numerator / self._centroid_denominator

        return self._y_hat # mm
        

    # Calibrate the sensors
    def calibrate(self):

        input("Place sensors over BLACK and press Enter")
        black = self.avg_read_data().copy()

        input("Place sensors over WHITE and press Enter")
        white = self.avg_read_data().copy()

        return black, white