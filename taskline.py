#======================================================= Legend ========================================================#
#| ------- : Major section break / State divider                                                                       |#
#| ....... : Minor section break / Sub-section divider                                                                 |#
#=======================================================================================================================#

#------------------------------------------------
# Imports

from time import ticks_ms, ticks_diff
from math import pi

#------------------------------------------------
# Task Class

class taskline:

    #------------------------------------------------
    # Constructor

    def __init__(
        self, line_sensor, line_following, stop_continuous, base_velocity, K_line_p,
        desired_vel_port, desired_vel_starboard, line_centroid, collect_line_array,
        data_count_line, ROWS_LINE, COLUMNS_LINE, white, black, line_ready, end_check,
        steering_mode, loop_start, loop_done, imu, actual_port_pos, actual_starboard_pos,
        line_event,
    ):

        #................................................
        # Line Sensor and Task Communication Attributes

        self._line_sensor = line_sensor
        self._line_following = line_following
        self._stop_continuous = stop_continuous

        #................................................
        # Velocity Control and Steering Attributes

        self._base_velocity = base_velocity
        self._K_line_p = K_line_p
        self._desired_vel_port = desired_vel_port
        self._desired_vel_starboard = desired_vel_starboard
        self._line_centroid = line_centroid
        self._line_ready = line_ready
        self._end_check = end_check
        self._steering_mode = steering_mode
        self._line_event = line_event

        #................................................
        # Data Collection and Calibration Attributes

        self._collect_line_array = collect_line_array
        self._data_count_line = data_count_line
        self._ROWS_LINE = ROWS_LINE
        self._COLUMNS_LINE = COLUMNS_LINE
        self._white = white
        self._black = black

        #................................................
        # Circular Loop Attributes

        self._loop_start = loop_start
        self._loop_done = loop_done
        self._imu = imu
        self._actual_port_pos = actual_port_pos
        self._actual_starboard_pos = actual_starboard_pos

        #................................................
        # Line Detection and Correction Limits

        self._line_threshold = 0.1
        self._max_exit_correction = 2.0

        #................................................
        # Task States

        self._s0_init = 0
        self._s1_resting = 1
        self._s2_follow_line = 2
        self._s3_black_bar = 3
        self._s4_follow_loop = 4
        self._s5_exit_loop = 5

        #................................................
        # Loop Exit Parameters

        self._r = 35
        self._k_exit_p = 4
        self._exit_velocity = 4
        self._max_exit_distance = 250
        self._min_exit_distance = 100
        self._max_exit_time = 10000
        self._loop_entry_deg = 15
        self._loop_exit_deg = 350
        self._exit_bias_deg = 5
        self._exit_bias_distance = 100
        self._loop_entry_angle = self._loop_entry_deg * (pi / 180)
        self._loop_exit_angle = self._loop_exit_deg * (pi / 180)
        self._exit_bias = self._exit_bias_deg * pi / 180

        #................................................
        # Initial State

        self._state = self._s0_init

    #------------------------------------------------
    # Task State Machine

    def run(self):
        while True:
            state = self._state

            #------------------------------------------------
            # State 0: Initialization

            if state == self._s0_init:
                self._line_following.value = 0
                self._line_centroid.value = None
                self._data_count_line.value = 0
                self._line_ready.value = 0
                self._loop_start.value = 0
                self._loop_done.value = 0
                self._state = self._s1_resting

            #------------------------------------------------
            # State 1: Resting

            elif state == self._s1_resting:

                #................................................
                # Check for Circular Loop Request

                if self._loop_start.value == 1 and self._stop_continuous.value == 0:
                    self._loop_done.value = 0
                    self._line_following.value = 1
                    self._line_ready.value = 1
                    self._end_check.value = 0
                    self._steering_mode.value = 1

                    #................................................
                    # Initialize Heading Measurements

                    self._heading_start = self._imu.euler()[0]
                    self._last_heading = self._heading_start
                    self._yaw_accumulated = 0
                    self._loop_entered = False
                    self._data_count_line.value = 0
                    self._state = self._s4_follow_loop

                #................................................
                # Check for Line Following Request

                elif self._line_following.value == 1 and self._end_check.value in (0, 1):
                    self._steering_mode.value = 1
                    self._data_count_line.value = 0
                    self._start_time = ticks_ms()
                    self._line_ready.value = 1
                    if self._end_check.value == 0:
                        self._state = self._s2_follow_line
                    elif self._end_check.value == 1:
                        self._state = self._s3_black_bar

            #------------------------------------------------
            # State 2: Follow Line

            elif state == self._s2_follow_line:

                #................................................
                # Check for Global Stop

                if self._stop_continuous.value == 1:
                    self._stop_continuous.value = 1
                    self._line_following.value = 0
                    self._line_ready.value = 0
                    self._desired_vel_port.value = 0
                    self._desired_vel_starboard.value = 0
                    self._state = self._s1_resting

                #................................................
                # Check for Steering Handoff

                elif self._line_following.value == 0:
                    self._line_ready.value = 0
                    self._state = self._s1_resting
                else:

                    #................................................
                    # Line Sensor Measurements

                    weights = self._line_sensor.normalize_all(self._white, self._black)
                    centroid = self._line_sensor.centroid()
                    self._line_centroid.value = centroid

                    #................................................
                    # Check for Line Loss

                    if max(weights) < self._line_threshold or centroid is None:
                        self._line_event.value = 1
                        self._stop_continuous.value = 1
                        self._line_following.value = 0
                        self._line_ready.value = 0
                        self._desired_vel_port.value = 0
                        self._desired_vel_starboard.value = 0
                        self._state = self._s1_resting
                    else:

                        #................................................
                        # Line Following Controller

                        correction = self._K_line_p.value * centroid
                        self._desired_vel_port.value = self._base_velocity.value - correction
                        self._desired_vel_starboard.value = self._base_velocity.value + correction

                        #................................................
                        # Line Centroid Data Collection

                        if self._data_count_line.value < self._ROWS_LINE:
                            index = self._data_count_line.value * self._COLUMNS_LINE
                            self._collect_line_array.value[index] = (
                                ticks_diff(ticks_ms(), self._start_time)
                            )
                            self._collect_line_array.value[index + 1] = centroid
                            self._data_count_line.value += 1

            #------------------------------------------------
            # State 3: Black Bar Detection

            elif state == self._s3_black_bar:

                #................................................
                # Check for Global Stop

                if self._stop_continuous.value == 1:
                    self._steering_mode.value = 0
                    self._stop_continuous.value = 1
                    self._line_following.value = 0
                    self._line_ready.value = 0
                    self._desired_vel_port.value = 0
                    self._desired_vel_starboard.value = 0
                    self._end_check.value = 0
                    self._state = self._s1_resting

                #................................................
                # Check for Steering Handoff

                elif self._line_following.value == 0 or self._steering_mode.value != 1:
                    self._line_ready.value = 0
                    self._state = self._s1_resting
                else:

                    #................................................
                    # Line Sensor Measurements

                    weights = self._line_sensor.normalize_all(self._white, self._black)

                    #................................................
                    # Black Bar Detection

                    count = 0
                    for weight in weights:
                        if weight >= 0.6:
                            count += 1
                    black_bar = count >= 10
                    if black_bar:
                        self._line_event.value = 2
                        self._stop_continuous.value = 1
                        self._line_following.value = 0
                        self._line_ready.value = 0
                        self._desired_vel_port.value = 0
                        self._desired_vel_starboard.value = 0
                        self._end_check.value = 0
                        self._state = self._s1_resting
                    else:

                        #................................................
                        # Centroid Measurement

                        centroid = self._line_sensor.centroid()
                        self._line_centroid.value = centroid

                        #................................................
                        # Check for Line Loss

                        if max(weights) < self._line_threshold or centroid is None:
                            self._line_event.value = 1
                            self._stop_continuous.value = 1
                            self._line_following.value = 0
                            self._line_ready.value = 0
                            self._desired_vel_port.value = 0
                            self._desired_vel_starboard.value = 0
                            self._end_check.value = 0
                            self._state = self._s1_resting
                        else:

                            #................................................
                            # Line Following Controller

                            correction = self._K_line_p.value * centroid
                            self._desired_vel_port.value = self._base_velocity.value - correction
                            self._desired_vel_starboard.value = (
                                self._base_velocity.value
                                + correction
                            )

            #------------------------------------------------
            # State 4: Follow Circular Loop

            elif state == self._s4_follow_loop:

                #................................................
                # Check for Stop Conditions

                if (
                    self._stop_continuous.value == 1
                    or self._loop_start.value == 0
                    or self._line_following.value == 0
                    or self._steering_mode.value != 1
                    or self._base_velocity.value <= 0
                    or self._K_line_p.value <= 0
                ):
                    self._stop_continuous.value = 1
                    self._line_following.value = 0
                    self._line_ready.value = 0
                    self._desired_vel_port.value = 0
                    self._desired_vel_starboard.value = 0
                    self._loop_start.value = 0
                    self._loop_done.value = 0
                    self._end_check.value = 0
                    self._steering_mode.value = 0
                    self._state = self._s1_resting
                else:

                    #................................................
                    # Heading Measurements

                    heading = self._imu.euler()[0]
                    self._yaw_accumulated += (heading - self._last_heading + pi) % (2 * pi) - pi
                    self._last_heading = heading

                    #................................................
                    # Detect Loop Entrance

                    if not self._loop_entered and self._yaw_accumulated >= self._loop_entry_angle:
                        self._loop_entered = True
                        print('Loop entrance detected')

                    #................................................
                    # Check Loop Departure Angle

                    if self._loop_entered and self._yaw_accumulated >= self._loop_exit_angle:

                        #................................................
                        # Initialize Encoder References

                        self._port_pos_start = self._actual_port_pos.value
                        self._starboard_pos_start = self._actual_starboard_pos.value
                        self._loop_line_cleared = False
                        self._exit_start_time = ticks_ms()

                        #................................................
                        # Initial Exit Wheel Velocities

                        base = min(self._base_velocity.value, self._exit_velocity)
                        self._desired_vel_port.value = base
                        self._desired_vel_starboard.value = base
                        self._state = self._s5_exit_loop
                    else:

                        #................................................
                        # Line Sensor Measurements

                        weights = self._line_sensor.normalize_all(self._white, self._black)
                        centroid = self._line_sensor.centroid()
                        self._line_centroid.value = centroid

                        #................................................
                        # Check for Line Loss

                        if max(weights) < self._line_threshold or centroid is None:
                            self._stop_continuous.value = 1
                            self._line_following.value = 0
                            self._line_ready.value = 0
                            self._desired_vel_port.value = 0
                            self._desired_vel_starboard.value = 0
                            self._loop_start.value = 0
                            self._loop_done.value = 0
                            self._end_check.value = 0
                            self._steering_mode.value = 0
                            self._state = self._s1_resting
                        else:

                            #................................................
                            # Line Following Controller

                            correction = self._K_line_p.value * centroid
                            self._desired_vel_port.value = self._base_velocity.value - correction
                            self._desired_vel_starboard.value = (
                                self._base_velocity.value
                                + correction
                            )

            #------------------------------------------------
            # State 5: Exit Loop and Acquire Next Line

            elif state == self._s5_exit_loop:

                #................................................
                # Check for Stop Conditions

                if (
                    self._stop_continuous.value == 1
                    or self._loop_start.value == 0
                    or self._line_following.value == 0
                    or self._steering_mode.value != 1
                    or self._base_velocity.value <= 0
                ):
                    self._stop_continuous.value = 1
                    self._line_following.value = 0
                    self._line_ready.value = 0
                    self._desired_vel_port.value = 0
                    self._desired_vel_starboard.value = 0
                    self._loop_start.value = 0
                    self._loop_done.value = 0
                    self._end_check.value = 0
                    self._steering_mode.value = 0
                    self._state = self._s1_resting
                else:

                    #................................................
                    # Encoder Displacement Calculations

                    displacement = (
                        (self._r / 2)
                        * (
                            self._actual_port_pos.value - self._port_pos_start
                            + (self._actual_starboard_pos.value - self._starboard_pos_start)
                        )
                    )

                    #................................................
                    # Check Exit Distance and Timeout

                    if (
                        displacement >= self._max_exit_distance
                        or ticks_diff(ticks_ms(), self._exit_start_time) >= self._max_exit_time
                    ):
                        self._stop_continuous.value = 1
                        self._line_following.value = 0
                        self._line_ready.value = 0
                        self._desired_vel_port.value = 0
                        self._desired_vel_starboard.value = 0
                        self._loop_start.value = 0
                        self._loop_done.value = 0
                        self._end_check.value = 0
                        self._steering_mode.value = 0
                        self._state = self._s1_resting
                    else:

                        #................................................
                        # Line Sensor Measurements

                        weights = self._line_sensor.normalize_all(self._white, self._black)

                        #................................................
                        # Detect Clearance of Circular Line

                        if max(weights) < self._line_threshold:
                            self._loop_line_cleared = True

                        #................................................
                        # Check for Next Line Acquisition

                        if (
                            self._loop_line_cleared
                            and displacement >= self._min_exit_distance
                            and max(weights[5], weights[6], weights[7]) >= 0.3
                        ):

                            #................................................
                            # Transfer to Normal Line Following

                            self._loop_start.value = 0
                            self._loop_done.value = 1
                            self._line_following.value = 1
                            self._line_ready.value = 1
                            self._end_check.value = 0
                            self._steering_mode.value = 1
                            self._data_count_line.value = 0
                            self._start_time = ticks_ms()
                            self._state = self._s2_follow_line
                        else:

                            #................................................
                            # Heading Measurements

                            yaw_relative = (
                                ((self._heading_start - self._imu.euler()[0] + pi) % (2 * pi))
                                - pi
                            )

                            #................................................
                            # Leftward Heading Bias

                            heading_desired = (
                                self._exit_bias
                                * min(1.0, max(0.0, displacement / self._exit_bias_distance))
                            )
                            heading_error = (heading_desired - yaw_relative + pi) % (2 * pi) - pi

                            #................................................
                            # Heading Controller and Wheel Velocity Limits

                            base = min(self._base_velocity.value, self._exit_velocity)
                            limit = min(base, self._max_exit_correction)
                            correction = max(-limit, min(limit, self._k_exit_p * heading_error))

                            #................................................
                            # Wheel Velocity Setpoints

                            self._desired_vel_port.value = base - correction
                            self._desired_vel_starboard.value = base + correction

            #------------------------------------------------
            # Return Control to Cooperative Scheduler

            yield self._state
