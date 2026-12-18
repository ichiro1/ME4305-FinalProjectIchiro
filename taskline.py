# taskline.py contains the code required to allow Romi to follow a black line in the lab. There are multiple line configurations where Romi either follows a circular
# black line and a straight black line. There are multiple states used to carry out this task: state 0 initializes the program, flags, and variables, state 1 is when
# Romi is resting, waiting for the line_ready flag to be initialized via taskuser to then begin line following, state 3 adjusts the weights of the color detected by
# the line sensor to stop at the black bar at the end of the line, state 4 begins line folowing again after a successful lane change.

#======================================================= Legend ========================================================#
#| ------- : Major section break / State divider                                                                       |#
#| ....... : Minor section break / Sub-section divider                                                                 |#
#| ///     : Under construction / Section that is being tested but has not been confirmed to work in the final product |#
#| ***     : Like a regular astrisk. Uncertainty of code execution or if the section will be used/reached              |#
#| !!!     : Something is broken here or this needs attention (usually will have been commented out with #!!! above    |#
#|            and below it so that a temporary record can be kept of what is broken or not working)                    |#
#| ???     : Question noted here for later                                                                             |#
#| ~~~     : Distinct notes                                                                                            |#
#=======================================================================================================================#

# imports for this task
from time import ticks_ms, ticks_diff

# class for task as a python function
class taskline:

    # definition of all the variables used in this task for execution
    def __init__(self, line_sensor, line_following, stop_continuous, base_velocity, K_line_p, desired_vel_port, desired_vel_starboard,
                 line_centroid, collect_line_array, data_count_line, ROWS_LINE, COLUMNS_LINE, white, black, line_ready, end_check, steering_mode):

        # line sensor variables
        self._line_sensor = line_sensor
        self._line_following = line_following
        self._K_line_p = K_line_p
        self._line_centroid = line_centroid
        self._collect_line_array = collect_line_array
        self._data_count_line = data_count_line
        self._line_ready = line_ready
        self._end_check = end_check

        # velocity control variables
        self._stop_continuous = stop_continuous
        self._base_velocity = base_velocity
        self._desired_vel_port = desired_vel_port
        self._desired_vel_starboard = desired_vel_starboard
        self._steering_mode = steering_mode

        # data aquisition variables
        self._ROWS_LINE = ROWS_LINE
        self._COLUMNS_LINE = COLUMNS_LINE
        self._white = white
        self._black = black

        
        # state conditions

        # task is initialized
        self._s0_init = 0

        # romi is resting everything is off           
        self._s1_resting = 1

        # romi is now following the line        
        self._s2_follow_line = 2  

        # Romi is looking for a the black bar to then stop  
        self._s3_black_bar = 3     

        # jumps to intialization state
        self._state = self._s0_init

    def run(self):

        while True:

            #------------------------------------------------

            if self._state == self._s0_init:

                # there is no line following
                self._line_following.value = 0        

                # centroid has not yet been detected of course
                self._line_centroid.value = None      

                # Reset the data collection counter
                self._data_count_line.value = 0         

                # No line-following correction yet
                self._steering_correction = 0           

                # Move into the resting state
                self._state = self._s1_resting          

                # tells taskmotor that romi is ready to start line following before initializing motors
                self._line_ready.value = 0              

            #------------------------------------------------

            # State 1: Resting
            elif self._state == self._s1_resting:
                
                if (self._line_following.value == 1 and self._end_check.value == 0):
                    # Changed the check for this to be if line_following = 1 and end_check = 0 so it goes to just the indefinite line following state

                    self._line_sensor.value = 1

                    # Reset/Initialize variables for the line following
                    self._data_count_line.value = 0     
                    self._start_time = ticks_ms()       

                    # Romi is ready for line following
                    self._line_ready.value = 1          

                    # Enter state 2, line following
                    self._state = self._s2_follow_line


                elif (self._line_following.value == 1 and self._end_check.value == 1):
                    # Not going to have it check to see if a line is ready in this state because it just needs to turn on and hopefully
                    # start following whatever line it has already been guided to be on top of

                    # Give steering ownership to taskline and not taskchangelane
                    self._steering_mode.value = 1   

                    # Reset/Initialize variables for the line following
                    self._data_count_line.value = 0    
                    self._start_time = ticks_ms()       

                    # This gets set because we're assuming that its on a line that it can see and is good to go (the change lanes dead reckoning worked)
                    self._line_ready.value = 1          

                    self._line_sensor.value = 1

                    self._state = self._s3_black_bar

                else:
                    # It isn't line following or TaskChangeLane owns steering
                    # Do not write any desired velocities.
                    self._line_sensor.value = 0
                    pass

            #------------------------------------------------

            # State 2: Follow Line (indefinitely until a manual stop or change is commanded)
            elif self._state == self._s2_follow_line:

                # Check for a stop command (X)
                if self._stop_continuous.value == 1:
                    # I think this ^^ can just have the stop_continuous flag check and the line_following is redundant

                    # Set line following vars to zero
                    self._line_ready.value = 0
                    self._line_following.value = 0         

                    # Set both motors to a desired velocity of 0 rad/s because a stop was requested
                    self._desired_vel_starboard.value = 0   # disable both motors to a velocity of complete 0
                    self._desired_vel_port.value = 0

                    self._state = self._s1_resting  # return to resting state

                # This is if something other than line_following is commanded that's not a stop (so in this case it doesn't set the desired velocities to zero)
                elif self._line_following.value == 0:

                    # Set line ready to zero because it will need to re-check if a line is ready next time line following is called
                    self._line_ready.value = 0

                    # Enter state 1, resting
                    self._state = self._s1_resting  


                else:

                    # Normalizing sensor weight data (0 - 1)mm
                    self._line_sensor.normalize_all(self._white, self._black)     

                    # Taking sensor data to calculate centroid
                    self._line_centroid.value = self._line_sensor.centroid()

                    # ///
                    # This should disable line following if Romi were to veer off course but I am not sure if it works yet
                    if self._line_centroid.value is None:

                        # Not ready for line following
                        self._line_ready.value = 0

                        # Continuous stop
                        self._stop_continuous.value = 1         

                        # Exit line following
                        self._line_following.value = 0         

                        # Disable motors  
                        self._desired_vel_starboard.value = 0   
                        self._desired_vel_port.value = 0
    
                        self._state = self._s1_resting
                    # ///

                    else:

                        # here we have the entirety of adjusting the velocity based on the line gain to follow the line
                        self._steering_correction = (self._K_line_p.value * self._line_centroid.value)

                        self._desired_vel_port.value = (self._base_velocity.value - self._steering_correction)

                        self._desired_vel_starboard.value = (self._base_velocity.value + self._steering_correction)

                        
                        # Automatic line centroid data collection
                        if self._data_count_line.value < self._ROWS_LINE:

                            index = self._data_count_line.value * self._COLUMNS_LINE
                            # ///
                            # Need to add a section or part somewhere above that collects the first data point when self._time = 0
                            # ///

                            self._time = ticks_diff(ticks_ms(), self._start_time)

                            self._collect_line_array.value[index] = self._time
                            self._collect_line_array.value[index + 1] = self._line_centroid.value

                            self._data_count_line.value += 1


            #------------------------------------------------

            elif self._state == self._s3_black_bar:

                # Get individual calibrated sensor weights
                weights = self._line_sensor.normalize_all(
                    self._white,
                    self._black
                )

                # Check the finish bar before calculating centroid
                if sum(weight >= 0.6 for weight in weights) >= 10:

                    # Lower all the taskuser state 10 flags (except for change_lane becuase taskchangelane lowers that)
                    # as if an X has been pressed in taskuser state 10
                    self._stop_continuous.value = 1
                    self._line_following.value = 0

                    # Lower the taskline line_ready flag
                    self._line_ready.value = 0

                    # Lower end check because the black bar has now been found
                    self._end_check.value = 0

                    # Return to resting state
                    self._state = self._s1_resting

                else:
                    # Continue following the new line
                    self._line_centroid.value = self._line_sensor.centroid()

                    if self._line_centroid.value is None:

                        # Lost line: stop safely
                        self._stop_continuous.value = 1
                        self._line_following.value = 0
                        self._line_ready.value = 0

                        # Stop motors entirely
                        self._desired_vel_port.value = 0
                        self._desired_vel_starboard.value = 0

                        self._state = self._s1_resting

                    else:
                        # Normal line-following steering
                        self._steering_correction = (
                            self._K_line_p.value *
                            self._line_centroid.value
                        )

                        self._desired_vel_port.value = (
                            self._base_velocity.value -
                            self._steering_correction
                        )

                        self._desired_vel_starboard.value = (
                            self._base_velocity.value +
                            self._steering_correction
                        )

            # Let the cooperative scheduler run other tasks
            yield self._state





            

