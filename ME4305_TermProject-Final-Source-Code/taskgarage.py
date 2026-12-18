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
from time import ticks_ms, ticks_diff

class TaskGarage:

    # define the recipe
    def __init__(self, desired_vel_port: int, desired_vel_starboard: int, line_following, stop_continuous, steering_mode, garage_start, garage_done, 
                 base_velocity, actual_port_pos, actual_starboard_pos, k_garage_p, imu, bump_sensor_port, bump_sensor_starboard, line_sensor, 
                 end_check, white, black, romi_length):

        #...............................................
        # Velocity Attributes
        self._desired_vel_port = desired_vel_port                        
        self._desired_vel_starboard = desired_vel_starboard 
        #self._actual_vel_port = actual_vel_port
        #self._actual_vel_starboard = actual_vel_starboard
        self._base_velocity = base_velocity

        #...............................................
        # General Control Attributes
        self._k_garage_p = k_garage_p
        self._steering_mode = steering_mode
        self._stop_continuous = stop_continuous
        self._actual_port_pos = actual_port_pos
        self._actual_starboard_pos = actual_starboard_pos
        self._end_check = end_check
        self._white = white
        self._black = black
        #self._line_centroid = line_centroid

        #...............................................
        # Hardware Control Attributes
        self._imu = imu
        self._bump_sensor_port = bump_sensor_port
        self._bump_sensor_starboard = bump_sensor_starboard
        self._line_sensor = line_sensor

        #...............................................
        # Booleans for task/state transtions
        #self._line_ready = line_ready
        self._garage_start = garage_start
        self._garage_done = garage_done
        self._line_following = line_following

        #...............................................
        # Control Vairables and Constants
        self._r = 35 # [mm]
        self._turn_angle = pi / 2   # [rad]
        # Initial garage alignment angle
        self._initial_turn_angle = 18 * (pi / 180)
        self._heading_tolerance = 0.0174533  # [rad]

        
        self._romi_length = romi_length   # [mm]

        self._max_turn_velocity = 4      # [rad/s]
        self._max_travel_correction = 2  # [rad/s]

        # Maximum garage approach velocity 
        self._approach_velocity = 2 # [rad/s]
        self._reverse_velocity = 2  # [rad/s]
        self._reverse_distance = 20 # [mm]
        self._line_threshold = 0.6

        # Settling duration after stationary turns [ms]
        self._settling_time = 200

        #...............................................
        # Task States
        self._s0_init = 0
        self._s6_initial_turn = 6
        self._s1_romi_full_step = 1
        self._s2_turn_right_90 = 2
        self._s3_move_forward = 3
        self._s4_turn_left_90 = 4
        self._s5_detect_line = 5

        #...............................................
        # Start in state 0 (Init)
        self._state = self._s0_init

    def run(self):

        while True:     

            #------------------------------------------------
            # State 0: Initialization
            if self._state == self._s0_init:

                if (
                    self._garage_start.value == 1
                    and self._stop_continuous.value == 0
                    and self._base_velocity.value > 0
                    and self._k_garage_p.value > 0):
                    
                    #...............................................
                    # Task Communication Booleans

                    # setting garage done to zero
                    self._garage_done.value = 0         
                    # disables line following
                    self._line_following.value = 0     
                    # disables checking for the end of the line 
                    self._end_check.value = 0           

                    # this makes it so that the steering of romi is fully owned by this task
                    self._steering_mode.value = 3       

                    #...............................................
                    # Resetting wheel velocities
                    self._desired_vel_port.value = 0
                    self._desired_vel_starboard.value = 0

                    #...............................................
                    # Initializing Positional Arguements
                    self._heading_start = self._imu.euler()[0]

                    self._heading_desired = -self._initial_turn_angle

                    self._settling_start = None

                    self._reverse_started = False

                    # Moving on to state 6
                    self._state = self._s6_initial_turn

            #------------------------------------------------
            # State 6: Initial Right Turn

            elif self._state == self._s6_initial_turn:

                #...............................................
                # Bump Sensor Measurements

                self._bump_sensor_port.update()
                self._bump_sensor_starboard.update()

                self._port_hit = self._bump_sensor_port.get_limit_hit()
                self._starboard_hit = self._bump_sensor_starboard.get_limit_hit()

                #...............................................
                # Check for Stop Conditions

                if (
                    self._stop_continuous.value == 1
                    or self._garage_start.value == 0
                    or self._steering_mode.value != 3
                    or self._port_hit
                    or self._starboard_hit
                    or self._base_velocity.value <= 0
                    or self._k_garage_p.value <= 0
                ):

                    # Stop commanded motion
                    self._desired_vel_port.value = 0
                    self._desired_vel_starboard.value = 0

                    # Reset task communication flags
                    self._stop_continuous.value = 1
                    self._garage_start.value = 0
                    self._garage_done.value = 0
                    self._line_following.value = 0
                    self._end_check.value = 0
                    self._steering_mode.value = 0

                    self._state = self._s0_init

                else:

                    #...............................................
                    # Heading Measurements

                    self._heading_error = (
                                        self._heading_desired -
                                        self._heading_start +
                                        self._imu.euler()[0] + pi
                                    ) % (2 * pi) - pi

                    #...............................................
                    # Check if Initial Turn is Complete

                    if abs(self._heading_error) <= self._heading_tolerance:

                        # Stop rotational motion
                        self._desired_vel_port.value = 0
                        self._desired_vel_starboard.value = 0

                        # Initialize settling timer
                        if self._settling_start is None:
                            self._settling_start = ticks_ms()

                        # Wait for motors and heading to settle
                        elif ticks_diff(
                            ticks_ms(), self._settling_start
                        ) >= self._settling_time:

                            # Record starting encoder positions
                            self._port_pos_start = self._actual_port_pos.value
                            self._starboard_pos_start = self._actual_starboard_pos.value

                            self._displacement = 0
                            self._settling_start = None

                            # Begin forward movement
                            self._state = self._s1_romi_full_step

                    else:

                        self._settling_start = None

                        #...............................................
                        # Heading Controller

                        self._a_p_heading = (
                            self._k_garage_p.value *
                            self._heading_error
                        )

                        self._steering_correction = max(
                            -self._max_turn_velocity,
                            min(
                                self._max_turn_velocity,
                                self._a_p_heading
                            )
                        )

                        # Port velocity setpoint
                        self._desired_vel_port.value = (
                            -self._steering_correction
                        )

                        # Starboard velocity setpoint
                        self._desired_vel_starboard.value = (
                            self._steering_correction
                        )
            #------------------------------------------------
            # State 1: Move 0.5 Romi Length
            elif self._state == self._s1_romi_full_step:

                #...............................................
                # Bump Sensor Measurements
                self._bump_sensor_port.update()
                self._bump_sensor_starboard.update()

                self._port_hit = (self._bump_sensor_port.get_limit_hit())

                self._starboard_hit = (self._bump_sensor_starboard.get_limit_hit())

                #...............................................
                # Check for Stop Conditions

                if (
                    self._stop_continuous.value == 1
                    or self._garage_start.value == 0
                    or self._steering_mode.value != 3
                    or self._port_hit
                    or self._starboard_hit
                    or self._base_velocity.value <= 0
                    or self._k_garage_p.value <= 0
                ):

                    # Stop commanded motion
                    self._desired_vel_port.value = 0
                    self._desired_vel_starboard.value = 0

                    # Reset task communication flags
                    self._stop_continuous.value = 1
                    self._garage_start.value = 0
                    self._garage_done.value = 0
                    self._line_following.value = 0
                    self._end_check.value = 0
                    self._steering_mode.value = 0

                    # Return to initialization
                    self._state = self._s0_init

                else:

                    #...............................................
                    # Encoder Displacement Calculations

                    self._displacement = (self._r / 2) * (
                        (self._actual_port_pos.value - self._port_pos_start)
                        + (self._actual_starboard_pos.value - self._starboard_pos_start)
                    )

                    #...............................................
                    # Check if Half Step is Complete

                    if self._displacement >= self._romi_length:

                        # Stop forward motion
                        self._desired_vel_port.value = 0
                        self._desired_vel_starboard.value = 0

                        # Set desired heading for right turn
                        self._heading_start = self._imu.euler()[0]
                        self._heading_desired = -self._turn_angle

                        # Transition to State 2
                        self._state = self._s2_turn_right_90

                    else:

                        #...............................................
                        # Heading Measurements

                        self._heading_error = (self._heading_desired - self._heading_start + self._imu.euler()[0] + pi) % (2 * pi) - pi

                        #...............................................
                        # Heading Controller

                        # Calculate proportional correction
                        self._a_p_heading = (
                            self._k_garage_p.value *
                            self._heading_error
                        )

                        # Limit forward velocity
                        base = min(
                            self._base_velocity.value,
                            self._approach_velocity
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

                    #...............................................
                                
             #------------------------------------------------
            # State 2: Turn Right 90 Degrees
            elif self._state == self._s2_turn_right_90:

                #...............................................
                # Bump Sensor Measurements
                self._bump_sensor_port.update()
                self._bump_sensor_starboard.update()

                self._port_hit = self._bump_sensor_port.get_limit_hit()
                self._starboard_hit = self._bump_sensor_starboard.get_limit_hit()

                #...............................................
                # Check for Stop Conditions
                if (
                    self._stop_continuous.value == 1
                    or self._garage_start.value == 0
                    or self._steering_mode.value != 3
                    or self._port_hit
                    or self._starboard_hit
                    or self._k_garage_p.value <= 0
                ):

                    # Stop commanded motion
                    self._desired_vel_port.value = 0
                    self._desired_vel_starboard.value = 0

                    # Reset task communication flags
                    self._stop_continuous.value = 1
                    self._garage_start.value = 0
                    self._garage_done.value = 0
                    self._line_following.value = 0
                    self._end_check.value = 0
                    self._steering_mode.value = 0

                    # Return to initialization
                    self._state = self._s0_init

                else:
                    #...............................................
                    # Heading Measurements

                    self._heading_error = (self._heading_desired - self._heading_start + self._imu.euler()[0] + pi) % (2 * pi) - pi


                    #...............................................
                    # Check if Desired Heading has been Reached
                    if abs(self._heading_error) <= self._heading_tolerance:

                        # Stop rotational motion
                        self._desired_vel_port.value = 0
                        self._desired_vel_starboard.value = 0

                        # Initialize settling timer
                        if self._settling_start is None:
                            self._settling_start = ticks_ms()

                        # Confirm heading has settled
                        elif ticks_diff(
                            ticks_ms(), self._settling_start
                        ) >= self._settling_time:

                            self._settling_start = None

                            # Begin approaching wall
                            self._state = self._s3_move_forward

                    else:
                        self._settling_start = None

                        #...............................................
                        # Heading Controller

                        self._a_p_heading = (
                            self._k_garage_p.value *
                            self._heading_error
                        )

                        # Saturate turning velocity
                        self._steering_correction = max(
                            -self._max_turn_velocity,
                            min(
                                self._max_turn_velocity,
                                self._a_p_heading
                            )
                        )

                        # Port velocity setpoint
                        self._desired_vel_port.value = (
                            -self._steering_correction
                        )

                        # Starboard velocity setpoint
                        self._desired_vel_starboard.value = (
                            self._steering_correction
                        )

                    #...............................................

            #------------------------------------------------
            # State 3: Move Forward and Reverse from Wall

            elif self._state == self._s3_move_forward:

                #...............................................
                # Bump Sensor Measurements

                self._bump_sensor_port.update()
                self._bump_sensor_starboard.update()

                self._port_hit = self._bump_sensor_port.get_limit_hit()
                self._starboard_hit = self._bump_sensor_starboard.get_limit_hit()

                #...............................................
                # Check for Stop Conditions

                if (
                    self._stop_continuous.value == 1
                    or self._garage_start.value == 0
                    or self._steering_mode.value != 3
                    or self._base_velocity.value <= 0
                    or self._k_garage_p.value <= 0
                ):

                    # Stop commanded motion
                    self._desired_vel_port.value = 0
                    self._desired_vel_starboard.value = 0

                    # Reset task communication flags
                    self._stop_continuous.value = 1
                    self._garage_start.value = 0
                    self._garage_done.value = 0
                    self._line_following.value = 0
                    self._end_check.value = 0
                    self._steering_mode.value = 0

                    self._reverse_started = False

                    # Return to initialization
                    self._state = self._s0_init

                #...............................................
                # Detect Initial Wall Contact

                elif (
                    not self._reverse_started
                    and (self._port_hit or self._starboard_hit)
                ):

                    # Stop forward motion
                    self._desired_vel_port.value = 0
                    self._desired_vel_starboard.value = 0

                    # Record encoder positions at wall contact
                    self._port_pos_start = (
                        self._actual_port_pos.value
                    )

                    self._starboard_pos_start = (
                        self._actual_starboard_pos.value
                    )

                    # Reset relative displacement
                    self._displacement = 0

                    # Enable reverse motion
                    self._reverse_started = True

                else:

                    #...............................................
                    # Encoder Displacement Calculations

                    self._displacement = (self._r / 2) * (
                        (self._actual_port_pos.value - self._port_pos_start)
                        + (self._actual_starboard_pos.value - self._starboard_pos_start)
                    )

                    #...............................................
                    # Check if Reverse Motion is Complete

                    if (
                        self._reverse_started
                        and self._displacement <= -self._reverse_distance
                    ):

                        # Stop reverse motion
                        self._desired_vel_port.value = 0
                        self._desired_vel_starboard.value = 0

                        # Confirm bump sensors have released
                        if self._port_hit or self._starboard_hit:

                            # Request global stop
                            self._stop_continuous.value = 1
                            self._garage_start.value = 0
                            self._garage_done.value = 0
                            self._line_following.value = 0
                            self._end_check.value = 0
                            self._steering_mode.value = 0

                            self._reverse_started = False

                            self._state = self._s0_init

                        else:

                            # Restore original desired heading
                            self._heading_desired = 0

                            # Reset reverse movement flag
                            self._reverse_started = False

                            # Begin left turn
                            self._state = self._s4_turn_left_90

                    else:

                        #...............................................
                        # Heading Measurements

                        self._heading_error = (self._heading_desired - self._heading_start + self._imu.euler()[0] + pi) % (2 * pi) - pi


                        #...............................................
                        # Heading Controller

                        self._a_p_heading = (
                            self._k_garage_p.value *
                            self._heading_error
                        )

                        # Determine direction of motion
                        if self._reverse_started:

                            base = -min(
                                self._base_velocity.value,
                                self._reverse_velocity
                            )

                        else:

                            base = min(
                                self._base_velocity.value,
                                self._approach_velocity
                            )

                        # Limit steering correction
                        correction_limit = min(
                            abs(base),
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

                    #...............................................

            #------------------------------------------------
            # State 4: Turn Left 90 Degrees
            elif self._state == self._s4_turn_left_90:

                #...............................................
                # Bump Sensor Measurements

                self._bump_sensor_port.update()
                self._bump_sensor_starboard.update()

                self._port_hit = self._bump_sensor_port.get_limit_hit()
                self._starboard_hit = self._bump_sensor_starboard.get_limit_hit()

                #...............................................
                # Check for Stop Conditions

                if (
                    self._stop_continuous.value == 1
                    or self._garage_start.value == 0
                    or self._steering_mode.value != 3
                    or self._port_hit
                    or self._starboard_hit
                    or self._k_garage_p.value <= 0
                ):

                    # Stop commanded motion
                    self._desired_vel_port.value = 0
                    self._desired_vel_starboard.value = 0

                    # Reset task communication flags
                    self._stop_continuous.value = 1
                    self._garage_start.value = 0
                    self._garage_done.value = 0
                    self._line_following.value = 0
                    self._end_check.value = 0
                    self._steering_mode.value = 0

                    # Return to initialization
                    self._state = self._s0_init

                else:

                    #...............................................
                    # Heading Measurements

                    self._heading_error = (self._heading_desired - self._heading_start + self._imu.euler()[0] + pi) % (2 * pi) - pi


                    #...............................................
                    # Check if original heading has been reached
                    if abs(self._heading_error) <= self._heading_tolerance:

                        # Stop rotational motion
                        self._desired_vel_port.value = 0
                        self._desired_vel_starboard.value = 0

                        # Begin searching for exit line
                        self._state = self._s5_detect_line

                    else:

                        #...............................................
                        # Heading Controller

                        self._a_p_heading = (
                            self._k_garage_p.value *
                            self._heading_error
                        )

                        # Saturate turning velocity
                        self._steering_correction = max(
                            -self._max_turn_velocity,
                            min(
                                self._max_turn_velocity,
                                self._a_p_heading
                            )
                        )

                        # Port velocity setpoint
                        self._desired_vel_port.value = (
                            -self._steering_correction
                        )

                        # Starboard velocity setpoint
                        self._desired_vel_starboard.value = (
                            self._steering_correction
                        )

                    #...............................................

            #------------------------------------------------
            # State 5: Detect Line
            elif self._state == self._s5_detect_line:

                #...............................................
                # Bump Sensor Measurements

                self._bump_sensor_port.update()
                self._bump_sensor_starboard.update()

                self._port_hit = self._bump_sensor_port.get_limit_hit()
                self._starboard_hit = self._bump_sensor_starboard.get_limit_hit()

                #...............................................
                # Check for Stop Conditions

                if (
                    self._stop_continuous.value == 1
                    or self._garage_start.value == 0
                    or self._steering_mode.value != 3
                    or self._port_hit
                    or self._starboard_hit
                    or self._base_velocity.value <= 0
                    or self._k_garage_p.value <= 0
                ):

                    # Stop commanded motion
                    self._desired_vel_port.value = 0
                    self._desired_vel_starboard.value = 0

                    # Reset task communication flags
                    self._stop_continuous.value = 1
                    self._garage_start.value = 0
                    self._garage_done.value = 0
                    self._line_following.value = 0
                    self._end_check.value = 0
                    self._steering_mode.value = 0

                    # Return to initialization
                    self._state = self._s0_init

                else:

                    #...............................................
                    # Line Sensor Measurements
                    weights = self._line_sensor.normalize_all(
                        self._white,
                        self._black
                    )

                    #...............................................
                    # Check if Line has been Detected
                    if (max(weights[5], weights[6], weights[7]) >= self._line_threshold):

                        # Stop garage-controlled motion
                        self._desired_vel_port.value = 0
                        self._desired_vel_starboard.value = 0

                        # Signal completion of garage maneuver
                        self._garage_start.value = 0
                        self._garage_done.value = 1

                        # Transfer steering ownership to TaskLine
                        self._steering_mode.value = 1

                        # Resume line following
                        self._line_following.value = 1

                        # Enable black bar detection
                        self._end_check.value = 1

                        # Return to initialization
                        self._state = self._s0_init

                    else:

                        #...............................................
                        self._heading_error = (self._heading_desired - self._heading_start + self._imu.euler()[0] + pi) % (2 * pi) - pi

                        #...............................................
                        # Heading Controller
                        self._a_p_heading = (
                            self._k_garage_p.value *
                            self._heading_error
                        )

                        # Limit forward velocity
                        base = min(
                            self._base_velocity.value,
                            self._approach_velocity
                        )

                        # Limit steering correction
                        correction_limit = min(base,self._max_travel_correction)
                        self._steering_correction = max(-correction_limit, min(correction_limit, self._a_p_heading))

                        # Port velocity setpoint
                        self._desired_vel_port.value = (
                            base - self._steering_correction
                        )
                        # Starboard velocity setpoint
                        self._desired_vel_starboard.value = (
                            base + self._steering_correction
                        )
                    #...............................................
            #------------------------------------------------
            # Yield the value of the next state to run
            yield self._state