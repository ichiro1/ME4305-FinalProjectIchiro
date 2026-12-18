# taskchangelane.py contains the required states to conduct the changing of lanes for Romi. There are 4 states in total, the first being the state 0, initialization 
# state where all the variables, and flags required for the task to function are set. State 1, the resting state is where Romi is waiting for the command that initiates 
# the lane change after line following. State 3, depart state is when Romi receives the command to initiate the lane change and depart from line following find the next
# lane and complete the manuever. State 4, go to next is when Romi begins searching for the next lane after departing from the previous lane, to then continue line 
# following until the black bar is reached at the end of the line, where taskline induces the motors to stop.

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

from time import ticks_ms, ticks_diff
from math import pi

class TaskChangeLane:

    def __init__(self, imu, change_lane: bool, line_following: bool, end_check: bool, steering_mode, stop_continuous, line_ready, 
                 K_change_p: int, desired_vel_port: int, desired_vel_starboard: int, base_velocity, actual_vel_port, actual_vel_starboard):

        # Lane changin variables
        self._imu = imu
        self._change_lane = change_lane
        self._line_following = line_following
        self._end_check = end_check
        self._K_change_p = K_change_p
        self._desired_vel_port = desired_vel_port
        self._desired_vel_starboard = desired_vel_starboard

        # added variables to allow for seemless communication with the other tasks and associated data
        self._steering_mode = steering_mode
        self._stop_continuous = stop_continuous
        self._line_ready = line_ready


        #................................................
        # IMPORTANT
        # forward speed request / wheel radius = base velocity (rad/s)
        # so going to use base_velocity instead of v_0 / r
        self._base_velocity = base_velocity
        #................................................
        self._actual_vel_port = actual_vel_port
        self._actual_vel_starboard = actual_vel_starboard

        #///
        # distance between lines in mm, given to us as d = 0.200 m = 200 mm
        self._d = 180  # mm
        #///
        # Wheel radius = 35 mm = 0.035 m
        self._r = 35  # mm

        #................................................
        # Choosing desired yaw rate

        # If left lane change then self._sigma = 1
        # If right lane change, then self._sigma = -1
        self._sigma = 1
        # Choose desired yaw rate of the turn
        # Later can make desired_yaw_rate a parameter that gets passed into the task
        self._desired_yaw_rate = 30 * (pi/180)   # rad
        #................................................

        # States
        self._S0_init = 0
        self._S1_resting = 1
        self._S2_depart = 2
        self._S3_go_to_next = 3

        self._state = 0

    def run(self):

        while True:

            #------------------------------------------------

            # State 0: Init
            if self._state == self._S0_init:
                # Initial heading and yaw-rate measurements
                self._heading_start = 0
                self._heading = 0
                self._yaw_relative = 0
                self._yaw_rate = 0

                # Lateral displacement estimate
                self._lateral_displacement_current = 0

                # Controller variables
                self._yaw_rate_error = 0
                self._a_p_yaw = 0
                self._steering_correction = 0

                # Track completion of the return turn
                self._return_turn_complete = False

                # Move into resting state
                self._state = self._S1_resting

            #------------------------------------------------

            # State 1: Resting
            elif self._state == self._S1_resting:

                # Check if a lane change was requested
                if self._change_lane.value == 1:

                        #................................................
                        # Reset or Set the controller variables
                        self._yaw_rate_set_point = self._desired_yaw_rate * self._sigma
                        self._yaw_rate_error = 0
                        self._a_p_yaw = 0
                        #................................................

                        #................................................
                        # Reset dead reckoning variables

                        self._lateral_displacement_current = 0
                        # Set the flag high that will start the timer for the lane change
                        self._start_timer = True
                        # Record heading at the start of the lane change
                        self._heading_start = self._imu.euler()[0]

                        self._yaw_relative = 0
                        #................................................
                        
                        #///
                        # Currently unused
                        self._heading = 0
                        self._yaw_rate = 0
                        self._steering_correction = 0
                        self._return_turn_complete = False
                        #///

                        # Transfer steering ownership
                        self._steering_mode.value = 2

                        # Begin departure
                        self._state = self._S2_depart

            #------------------------------------------------

            # State 2: Depart
            elif self._state == self._S2_depart:

                # Check for user commanded exit (an X being pressed from taskuser)
                if self._stop_continuous.value == 1:
                    self._change_lane.value = 0
                    self._steering_mode.value = 0
                    self._state = self._S1_resting

                # Check if Romi is halfway across the lane change
                elif (self._sigma * self._lateral_displacement_current) >= (self._d / 2):

                    # Change the yaw rate set point to now be -1 * sigma * desired_yaw_rate
                    self._yaw_rate_set_point = -1 * self._yaw_rate_set_point

                    self._state = self._S3_go_to_next

                #elif self._steering_mode.value == 2:
                else:
                    # Implement yaw-rate controller here next

                    #................................................
                    # Start timer

                    if self._start_timer is True:
                        self._last_time = ticks_ms()
                        self._start_timer = False
                    #................................................

                    #................................................
                    # Controller

                    # Find actual yaw rate in rad/s of Romi's chassis
                    self._yaw_rate_actual = self._imu.yaw_rate()

                    # Find error between setpoint and actual
                    self._yaw_rate_error = self._yaw_rate_set_point - self._yaw_rate_actual
                    # rad/s (of chassis) =    rad/s (of chassis)  -  rad/s (of chassis)
                    
                    # Multiply the error signal by the gain
                    self._a_p_yaw = self._yaw_rate_error * self._K_change_p.value
                    # rad/s (or wheel) = rad/s (of chassis) * rad/s (of wheel) / rad/s (of chassis)

                    #................................................
                    # Find each of the port and starboard velocity setpoints
                    
                    # Port
                    self._desired_vel_port.value = self._base_velocity.value - self._a_p_yaw
                    #     rad/s            =         rad/s             -      rad/s 

                    # Starboard
                    self._desired_vel_starboard.value = self._base_velocity.value + self._a_p_yaw
                    #     rad/s            =         rad/s             -      rad/s 
                    #................................................
                    #................................................

                    #................................................
                    # Dead Reckoning

                    # Forward speed estimate
                    self._forward_speed_estimate = (self._r / 2) * (self._actual_vel_port.value + self._actual_vel_starboard.value)
                    #   mm/s                     =       mm      *       rad/s

                    # Relative yaw from the departure direction
                    self._yaw_relative = (self._heading_start - self._imu.euler()[0] + pi) % (2 * pi) - pi
                    #   rad

                    # Time from departure in ms
                    self._current_time = ticks_ms()
                    self._time_from_departure_delta = ticks_diff(self._current_time, self._last_time)
                    self._last_time = self._current_time

                    self._lateral_displacement_current += (self._forward_speed_estimate * self._yaw_relative * self._time_from_departure_delta / 1000)
                    #          mm                      +=        mm/s                   *        rad         *        ms                       * (1 s / 1000 ms)
                    #................................................

            #------------------------------------------------

            # State 3: Go to next
            elif self._state == self._S3_go_to_next:
                # Check for user commanded exit (an X being pressed from taskuser)
                if self._stop_continuous.value == 1:
                    self._change_lane.value = 0
                    self._steering_mode.value = 0
                    self._state = self._S1_resting

                # Check if Romi is fully across the lane change
                # Maybe also check to see if Romi's current heading is the same as its initial heading, but I think that is kind of anti-dead reckoning
                # which is what he asked us to use, so I don't think we should include it here
                #///
                # I think this should instead check for if the new line has been found which would be a flag from taskline state 4 saying that is has detected the new line
                elif (self._sigma * self._lateral_displacement_current) >= self._d:
                #///

                    # Change the steering mode value to be 1 for line following
                    self._steering_mode.value = 1

                    # Lower lane change variables
                    self._change_lane.value = 0

                    # These can be kept here and this be what 
                    # Raise line following until black bar variables
                    self._end_check.value = 1
                    self._line_following.value = 1

                    self._state = self._S1_resting

                #elif self._steering_mode.value == 2:
                else:
                    # Implement yaw-rate controller here next
                    
                    #................................................
                    # Controller

                    # Find actual yaw rate in rad/s of Romi's chassis
                    self._yaw_rate_actual = self._imu.yaw_rate()

                    # Find error between setpoint and actual
                    self._yaw_rate_error = self._yaw_rate_set_point - self._yaw_rate_actual
                    # rad/s (of chassis) =    rad/s (of chassis)  -  rad/s (of chassis)
                    
                    # Multiply the error signal by the gain
                    self._a_p_yaw = self._yaw_rate_error * self._K_change_p.value
                    # rad/s (or wheel) = rad/s (of chassis) * rad/s (of wheel) / rad/s (of chassis)

                    #................................................
                    # Find each of the port and starboard velocity setpoints
                    
                    # Port
                    self._desired_vel_port.value = self._base_velocity.value - self._a_p_yaw
                    #     rad/s            =         rad/s             -      rad/s 

                    # Starboard
                    self._desired_vel_starboard.value = self._base_velocity.value + self._a_p_yaw
                    #     rad/s            =         rad/s             -      rad/s 
                    #................................................
                    #................................................

                    #................................................
                    # Dead Reckoning

                    # Forward speed estimate
                    self._forward_speed_estimate = (self._r / 2) * (self._actual_vel_port.value + self._actual_vel_starboard.value)
                    #   mm/s                     =       mm      *       rad/s

                    # Relative yaw from the departure direction
                    self._yaw_relative = (self._heading_start - self._imu.euler()[0] + pi) % (2 * pi) - pi
                    #   rad

                    # Time from departure in ms
                    self._current_time = ticks_ms()
                    self._time_from_departure_delta = ticks_diff(self._current_time, self._last_time)
                    self._last_time = self._current_time

                    self._lateral_displacement_current += (self._forward_speed_estimate * self._yaw_relative * self._time_from_departure_delta / 1000)
                    #          mm                      +=        mm/s                   *        rad         *        ms                       * (1 s / 1000 ms)
                    #................................................

            #------------------------------------------------           
            yield self._state

