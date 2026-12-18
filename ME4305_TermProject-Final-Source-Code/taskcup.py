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

from math import pi

class TaskCup:

    def __init__(self, cup_start: bool, imu, line_following: bool, end_check: bool, steering_mode, k_cup_p: int, 
                 desired_vel_port: int, desired_vel_starboard: int, base_velocity, actual_vel_port, actual_vel_starboard, actual_port_pos, 
                 actual_starboard_pos, stop_continuous, cup_done):

        #...............................................
        # Booleans to determine task states/transitions
        self._cup_start = cup_start
        self._cup_done = cup_done
        self._line_following = line_following
        self._end_check = end_check
        self._stop_continuous = stop_continuous

        # Task controller attributes
        self._imu = imu
        self._steering_mode = steering_mode
        self._k_cup_p = k_cup_p

        # Velocity control variables
        self._desired_vel_port = desired_vel_port
        self._desired_vel_starboard = desired_vel_starboard
        self._base_velocity = base_velocity
        self._actual_vel_port = actual_vel_port
        self._actual_vel_starboard = actual_vel_starboard

        # Position control variables
        self._actual_port_pos = actual_port_pos
        self._actual_starboard_pos = actual_starboard_pos
        #...............................................
        # Task specific numerical values for navigating across the game grid

        # Distance Romi will traverse
        self._travel_distance = 350 # [mm]

        # Initial forward travel distance 
        self._half_step = 163 / 2   # [mm]

        # The desired turn angle for romi
        self._turn_angle = pi/2 # [rad]

        # Radius of Romi wheels 
        self._r = 35  # [mm]

        # ***
        # not super sure if we are going to need this but I have it just in case
        # Allowable heading error 
        self._heading_tolerance = 2 * (pi / 180) # [rad]

        # Allowable displacement error 
        self._distance_tolerance = 5 # [mm]

        # Maximum turning wheel velocity 
        self._max_turn_velocity = 4 # [rad/s]

        # Maximum travel correction
        self._max_travel_correction = 2 # [rad/s]
        # ***
        #...............................................
        # Task states

        # s0_init: initialize the task/variables
        self._s0_init = 0

        # s1_idle: have romi wait for command
        self._s1_idle = 1

        # s6_initial_forward: Move half a Romi length
        self._s6_initial_forward = 6

        # s2_turn_90_left: have romi turn left 90 degrees
        self._s2_turn_90_left = 2

        # s3_move_forward: romi moves forward the specified 425 mm
        self._s3_move_forward = 3

        # s4_move_backward: romi moves backward the specified 425 mm
        self._s4_move_backward = 4

        # s5_turn_90_right: romi turn right 90 degrees/continue line following
        self._s5_turn_90_right = 5

        # Initializing the state counter
        self._state = 0
        #...............................................

    def run(self):

        while True:

            #------------------------------------------------
            # State 0: Initialization

            if self._state == self._s0_init:

                # Initial heading measurements
                self._heading_start = 0
                self._heading = 0
                self._yaw_relative = 0
                self._heading_desired = 0

                # Initialize starting command
                self._cup_start.value = 0

                # Heading controller variables
                self._heading_error = 0
                self._a_p_heading = 0
                self._steering_correction = 0

                # Initial wheel position measurements [rad]
                self._port_pos_start = 0
                self._starboard_pos_start = 0

                # Linear displacement [mm]
                self._displacement = 0

                # Move to idle state
                self._state = self._s1_idle

            #------------------------------------------------
            # State 1 : Idle

            elif self._state == self._s1_idle:

                if (self._cup_start.value == 1 and self._stop_continuous.value == 0):

                    # Disable line following
                    self._line_following.value = 0
                    self._end_check.value = 0

                    self._cup_done.value = 0

                    # Steering ownership is 4 but taskgarage will have the steering ownership be 3 since it comes before taskcup. What this does it essentially
                    # allows for the different tasks to steer romi however they need to without overiding the steering command from other tasks
                    # Transfer steering ownership to TaskCup
                    self._steering_mode.value = 4

                    #................................................
                    # Initialize heading controller

                    # Record original heading
                    self._heading_start = self._imu.euler()[0]

                    # Initialize relative heading
                    self._yaw_relative = 0

                    # Maintain original heading during initial travel
                    self._heading_desired = 0
                    # Reset controller variables
                    self._heading_error = 0
                    self._a_p_heading = 0
                    self._steering_correction = 0
                    #................................................

                    # Record initial encoder positions
                    self._port_pos_start = self._actual_port_pos.value
                    self._starboard_pos_start = self._actual_starboard_pos.value

                    # Reset linear displacement
                    self._displacement = 0

                    # Begin initial forward movement
                    self._state = self._s6_initial_forward

            #------------------------------------------------
            # State 6: Move Half a Romi Length

            elif self._state == self._s6_initial_forward:

                #...............................................
                # Check for stop conditions

                if (
                    self._stop_continuous.value == 1
                    or self._cup_start.value == 0
                    or self._steering_mode.value != 4
                    or self._base_velocity.value <= 0
                    or self._k_cup_p.value <= 0
                ):

                    # Stop both motors
                    self._desired_vel_port.value = 0
                    self._desired_vel_starboard.value = 0

                    # Reset task communication flags
                    self._stop_continuous.value = 1
                    self._cup_start.value = 0
                    self._cup_done.value = 0
                    self._steering_mode.value = 0

                    # Return to idle
                    self._state = self._s1_idle

                else:

                    #...............................................
                    # Encoder displacement calculations

                    self._port_delta = (
                        self._actual_port_pos.value -
                        self._port_pos_start
                    )

                    self._starboard_delta = (
                        self._actual_starboard_pos.value -
                        self._starboard_pos_start
                    )

                    self._displacement = (self._r / 2) * (
                        self._port_delta +
                        self._starboard_delta
                    )

                    #...............................................
                    # Check if initial travel is complete

                    if self._displacement >= self._half_step:

                        # Stop forward motion
                        self._desired_vel_port.value = 0
                        self._desired_vel_starboard.value = 0

                        # Set desired heading for left turn
                        self._heading_desired = self._turn_angle

                        # Begin 90 degree left turn
                        self._state = self._s2_turn_90_left

                    else:

                        #...............................................
                        # Heading measurements

                        self._heading = self._imu.euler()[0]

                        self._yaw_relative = (
                            self._heading_start -
                            self._heading + pi
                        ) % (2 * pi) - pi

                        self._heading_error = (
                            self._heading_desired -
                            self._yaw_relative + pi
                        ) % (2 * pi) - pi

                        #...............................................
                        # Heading controller

                        self._a_p_heading = (
                            self._k_cup_p.value *
                            self._heading_error
                        )

                        # Limit forward velocity
                        base = min(
                            self._base_velocity.value,
                            2.0
                        )

                        # Limit steering correction
                        correction_limit = min(
                            base,
                            self._max_travel_correction
                        )

                        self._steering_correction = max(
                            -correction_limit,
                            min(
                                correction_limit,
                                self._a_p_heading
                            )
                        )

                        # Port velocity setpoint
                        self._desired_vel_port.value = (
                            base - self._steering_correction
                        )

                        # Starboard velocity setpoint
                        self._desired_vel_starboard.value = (
                            base + self._steering_correction
                        )

            #------------------------------------------------
            # State 2: Turn 90 degrees left

            elif self._state == self._s2_turn_90_left:

                # Check for a stop command
                if self._stop_continuous.value == 1:

                    # Stop both motors
                    self._desired_vel_port.value = 0
                    self._desired_vel_starboard.value = 0

                    # Reset task flags
                    self._cup_start.value = 0
                    self._steering_mode.value = 0

                    # Return to idle
                    self._state = self._s1_idle

                else:
                    #................................................
                    # Heading measurements

                    # Obtain current IMU heading
                    self._heading = self._imu.euler()[0]

                    # Calculate relative heading
                    self._yaw_relative = (self._heading_start - self._heading + pi) % (2 * pi) - pi

                    # Calculate heading error
                    self._heading_error = (self._heading_desired - self._yaw_relative + pi) % (2 * pi) - pi

                    #................................................
                    # Check if the desired heading has been reached
                    if abs(self._heading_error) <= self._heading_tolerance:

                        # Stop rotational motion
                        self._desired_vel_port.value = 0
                        self._desired_vel_starboard.value = 0

                        # Record initial wheel positions for forward travel
                        self._port_pos_start = self._actual_port_pos.value
                        self._starboard_pos_start = self._actual_starboard_pos.value

                        # Reset linear displacement
                        self._displacement = 0

                        # Begin forward motion
                        self._state = self._s3_move_forward

                    #................................................
                    # Heading controller
                    else:

                        # Calculate proportional steering correction
                        self._a_p_heading = (self._k_cup_p.value * self._heading_error)

                        # Saturate turning velocity
                        self._steering_correction = max(
                            -self._max_turn_velocity,
                            min(
                                self._max_turn_velocity,
                                self._a_p_heading
                            )
                        )

                        # Port motor velocity setpoint
                        self._desired_vel_port.value = (
                            -self._steering_correction
                        )

                        # Starboard motor velocity setpoint
                        self._desired_vel_starboard.value = (
                            self._steering_correction
                        )
                    #................................................

            #------------------------------------------------
            # State 3: Move Forward

            elif self._state == self._s3_move_forward:

                #................................................
                # Check for a stop command
                if self._stop_continuous.value == 1:

                    # Stop both motors
                    self._desired_vel_port.value = 0
                    self._desired_vel_starboard.value = 0

                    # Reset task flags
                    self._cup_start.value = 0
                    self._steering_mode.value = 0

                    # Return to idle
                    self._state = self._s1_idle

                else:

                    #................................................
                    # Linear displacement calculation

                    # Calculate port angular displacement [rad]
                    self._port_delta = (
                        self._actual_port_pos.value -
                        self._port_pos_start
                    )

                    # Calculate starboard angular displacement [rad]
                    self._starboard_delta = (
                        self._actual_starboard_pos.value -
                        self._starboard_pos_start
                    )

                    # Calculate chassis displacement [mm]
                    self._displacement = (self._r / 2) * (
                        self._port_delta + self._starboard_delta
                    )

                    #................................................
                    # Check if forward travel has been completed

                    if self._displacement >= self._travel_distance:

                        # Stop forward motion
                        self._desired_vel_port.value = 0
                        self._desired_vel_starboard.value = 0

                        # Begin backward motion
                        self._state = self._s4_move_backward

                    #................................................
                    # Heading controller

                    else:

                        # Obtain current IMU heading
                        self._heading = self._imu.euler()[0]

                        # Calculate relative heading
                        self._yaw_relative = (
                            self._heading_start - self._heading + pi
                        ) % (2 * pi) - pi

                        # Calculate heading error
                        self._heading_error = (
                            self._heading_desired -
                            self._yaw_relative + pi
                        ) % (2 * pi) - pi

                        # Calculate proportional steering correction
                        self._a_p_heading = (
                            self._k_cup_p.value *
                            self._heading_error
                        )

                        # Saturate heading correction
                        self._steering_correction = max(
                            -self._max_travel_correction,
                            min(
                                self._max_travel_correction,
                                self._a_p_heading
                            )
                        )

                        # Port motor velocity setpoint
                        self._desired_vel_port.value = (
                            self._base_velocity.value -
                            self._steering_correction
                        )

                        # Starboard motor velocity setpoint
                        self._desired_vel_starboard.value = (
                            self._base_velocity.value +
                            self._steering_correction
                        )

                    #................................................

            #------------------------------------------------
            # State 4: Move Backward
            elif self._state == self._s4_move_backward:

                #................................................
                # Check for a stop command
                if self._stop_continuous.value == 1:

                    # Stop both motors
                    self._desired_vel_port.value = 0
                    self._desired_vel_starboard.value = 0

                    # Reset task flags
                    self._cup_start.value = 0
                    self._steering_mode.value = 0

                    # Return to idle
                    self._state = self._s1_idle

                else:

                    #................................................
                    # Linear displacement calculation

                    # Calculate port angular displacement [rad]
                    self._port_delta = (
                        self._actual_port_pos.value -
                        self._port_pos_start
                    )

                    # Calculate starboard angular displacement [rad]
                    self._starboard_delta = (
                        self._actual_starboard_pos.value -
                        self._starboard_pos_start
                    )

                    # Calculate chassis displacement [mm]
                    self._displacement = (self._r / 2) * (
                        self._port_delta + self._starboard_delta
                    )

                    #................................................
                    # Check if backward travel has been completed

                    if self._displacement <= 0:

                        # Stop backward motion
                        self._desired_vel_port.value = 0
                        self._desired_vel_starboard.value = 0

                        # Reset initial desired heading
                        self._heading_desired = 0

                        # Begin backward motion
                        self._state = self._s5_turn_90_right

                    #................................................
                    # Heading controller

                    else:

                        # Obtain current IMU heading
                        self._heading = self._imu.euler()[0]

                        # Calculate relative heading
                        self._yaw_relative = (
                            self._heading_start - self._heading + pi
                        ) % (2 * pi) - pi

                        # Calculate heading error
                        self._heading_error = (
                            self._heading_desired -
                            self._yaw_relative + pi
                        ) % (2 * pi) - pi

                        # Calculate proportional steering correction
                        self._a_p_heading = (
                            self._k_cup_p.value *
                            self._heading_error
                        )

                        # Saturate heading correction
                        self._steering_correction = max(
                            -self._max_travel_correction,
                            min(
                                self._max_travel_correction,
                                self._a_p_heading
                            )
                        )

                        # Port motor velocity setpoint
                        self._desired_vel_port.value = (
                            -self._base_velocity.value -
                            self._steering_correction
                        )   

                        # Starboard motor velocity setpoint
                        self._desired_vel_starboard.value = (
                            -self._base_velocity.value +
                            self._steering_correction
                        )
            #------------------------------------------------
            # State 5: Turn 90 Degrees Right

            elif self._state == self._s5_turn_90_right:

                # Check for a stop command
                if self._stop_continuous.value == 1:

                    # Stop both motors
                    self._desired_vel_port.value = 0
                    self._desired_vel_starboard.value = 0

                    # Reset task flags
                    self._cup_start.value = 0
                    self._steering_mode.value = 0

                    # Return to idle
                    self._state = self._s1_idle

                else:

                    #................................................
                    # Heading measurements

                    # Obtain current IMU heading
                    self._heading = self._imu.euler()[0]

                    # Calculate relative heading
                    self._yaw_relative = (self._heading_start - self._heading + pi) % (2 * pi) - pi

                    # Calculate heading error
                    self._heading_error = (self._heading_desired - self._yaw_relative + pi) % (2 * pi) - pi

                    #................................................

                    # Check if the desired heading has been reached
                    if abs(self._heading_error) <= self._heading_tolerance:
                        # Stop rotational motion
                        self._desired_vel_port.value = 0
                        self._desired_vel_starboard.value = 0

                        # Signal completion of the cup maneuver
                        self._cup_start.value = 0
                        self._cup_done.value = 1

                        # Disable black bar detection
                        self._end_check.value = 0

                        # Transfer steering ownership to TaskLine
                        self._steering_mode.value = 1

                        # Resume line following
                        self._line_following.value = 1

                        # Return TaskCup to idle
                        self._state = self._s1_idle
                    #................................................
                    # Heading controller

                    else:

                        # Calculate proportional steering correction
                        self._a_p_heading = (self._k_cup_p.value * self._heading_error)

                        # Saturate turning velocity
                        self._steering_correction = max(
                            -self._max_turn_velocity,
                            min(
                                self._max_turn_velocity,
                                self._a_p_heading
                            )
                        )

                        # Port motor velocity setpoint
                        self._desired_vel_port.value = (
                            -self._steering_correction
                        )

                        # Starboard motor velocity setpoint
                        self._desired_vel_starboard.value = (
                            self._steering_correction
                        )
                    #................................................
                #------------------------------------------------
            # Yield for the cooperative scheduler
            yield self._state




                


        