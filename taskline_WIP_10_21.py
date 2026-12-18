from time import ticks_ms, ticks_diff

class taskline:

    def __init__(self, line_sensor, line_following, stop_continuous, base_velocity, K_line_p, desired_vel_port, desired_vel_starboard,
                 line_centroid, collect_line_array, data_count_line, ROWS_LINE, COLUMNS_LINE, white, black, line_ready):

        # line sensor variables
        self._line_sensor = line_sensor
        self._line_following = line_following
        self._K_line_p = K_line_p
        self._line_centroid = line_centroid
        self._collect_line_array = collect_line_array
        self._data_count_line = data_count_line

        # velocity control variables
        self._stop_continuous = stop_continuous
        self._base_velocity = base_velocity
        self._desired_vel_port = desired_vel_port
        self._desired_vel_starboard = desired_vel_starboard

        # data aquisition sensors
        self._ROWS_LINE = ROWS_LINE
        self._COLUMNS_LINE = COLUMNS_LINE
        self._white = white
        self._black = black

        self._line_ready = line_ready

        # state conditions
        self._s0_init = 0           # task is initialized
        self._s1_resting = 1        # romi is resting everything is off
        self._s2_follow_line = 2    # romi is now following the line

        self._state = self._s0_init

    def run(self):

        while True:

            if self._state == self._s0_init:

                self._line_following.value = 0        # there is no line following

                self._line_centroid.value = None      # centroid has not yet been detected of course

                self._data_count_line.value = 0         # Reset the data collection counter
                
                self._steering_correction = 0           # No line-following correction yet

                self._state = self._s1_resting          # Move into the resting state

                self._line_ready.value = 0              # tells taskmotor that romi is ready to start line following before initializing motors

             # State 1: Resting
            elif self._state == self._s1_resting:
                
                if (self._line_following.value == 1 and self._stop_continuous.value == 0):

                    self._line_sensor.normalize_all(self._white, self._black)     # collecting the centroid data

                    self._line_centroid.value = self._line_sensor.centroid()        # implements the data into the sensor

                    if self._line_centroid.value is not None:

                        self._steering_correction = (self._K_line_p.value * self._line_centroid.value)      # takes centroid data to command a steering correction

                        self._desired_vel_port.value = self._base_velocity.value - self._steering_correction      # for both port and starboard this steering correction
                                                                                                                        # is added for continuous control            

                        self._desired_vel_starboard.value = self._base_velocity.value + self._steering_correction

                        self._data_count_line.value = 0     # resets the data count

                        self._start_time = ticks_ms()       # resets time keeping

                        self._line_ready.value = 1          # tells taskmotor that romi is ready to start line following before initializing motors

                        self._state = self._s2_follow_line

                    else:
                        # No valid centroid detected
                        self._stop_continuous.value = 1
                        self._line_following.value = 0

                        self._desired_vel_port.value = 0
                        self._desired_vel_starboard.value = 0

                        self._state = self._s1_resting

            # State 2: Follow Line
            elif self._state == self._s2_follow_line:

                if (self._stop_continuous.value == 1 or self._line_following.value == 0):

                    self._line_ready.value = 0

                    self._stop_continuous.value = 1         # raises stop flag 

                    self._line_following.value = 0         # no more line following

                    self._desired_vel_starboard.value = 0   # disable both motors to a velocity of complete 0

                    self._desired_vel_port.value = 0

                    self._state = self._s1_resting  # return to resting state

                else:

                    self._line_sensor.normalize_all(self._white, self._black)     # again here we are collecting the centroid data

                    self._line_centroid.value = self._line_sensor.centroid()

                    if self._line_centroid.value is None:

                        self._line_ready.value = 0
                        
                        self._stop_continuous.value = 1         # raises stop flag 
                        
                        self._line_following.value = 0         # no more line following
    
                        self._desired_vel_starboard.value = 0   # disable both motors to a velocity of complete 0
    
                        self._desired_vel_port.value = 0
    
                        self._state = self._s1_resting

                    else:

                        # here we have the entirety of adjusting the velocity based on the line gain to follow the line
                        self._steering_correction = (self._K_line_p.value * self._line_centroid.value)

                        self._desired_vel_port.value = (self._base_velocity.value - self._steering_correction)

                        self._desired_vel_starboard.value = (self._base_velocity.value + self._steering_correction)

                        
                        # Automatic line centroid data collection
                        if self._data_count_line.value < self._ROWS_LINE:

                            index = self._data_count_line.value * self._COLUMNS_LINE

                            self._time = ticks_diff(ticks_ms(), self._start_time)

                            self._collect_line_array.value[index] = self._time
                            self._collect_line_array.value[index + 1] = self._line_centroid.value

                            self._data_count_line.value += 1

            # Let the cooperative scheduler run other tasks
            yield self._state





            

