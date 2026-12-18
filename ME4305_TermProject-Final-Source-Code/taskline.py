# TaskLine: normal line following, black-bar detection, loop and exit.
# State IDs and integer tuning parameters are compile-time constants.
from time import ticks_ms, ticks_diff
from math import pi
from micropython import const

_S0_INIT = const(0)
_S1_RESTING = const(1)
_S2_FOLLOW_LINE = const(2)
_S3_BLACK_BAR = const(3)
_S4_FOLLOW_LOOP = const(4)
_S5_EXIT_LOOP = const(5)

# Loop exit tuning (same values as latest uploaded TaskLine)
_R = const(35)                   # wheel radius [mm]
_K_EXIT_P = const(4)
_EXIT_VELOCITY = const(4)        # rad/s
_MAX_EXIT_DISTANCE = const(250)  # mm
_MIN_EXIT_DISTANCE = const(100)  # mm
_MAX_EXIT_TIME = const(10000)     # ms
_LOOP_ENTRY_DEG = const(15)
_LOOP_EXIT_DEG = const(350)
_EXIT_BIAS_DEG = const(5)
_EXIT_BIAS_DISTANCE = const(100) # mm


class taskline:

    def __init__(self, line_sensor, line_following, stop_continuous, base_velocity,
                 K_line_p, desired_vel_port, desired_vel_starboard, line_centroid,
                 collect_line_array, data_count_line, ROWS_LINE, COLUMNS_LINE,
                 white, black, line_ready, end_check, steering_mode, loop_start,
                 loop_done, imu, actual_port_pos, actual_starboard_pos, line_event):

        # Shared line-following and motor variables
        self._line_sensor = line_sensor
        self._line_following = line_following
        self._stop_continuous = stop_continuous
        self._base_velocity = base_velocity
        self._K_line_p = K_line_p
        self._desired_vel_port = desired_vel_port
        self._desired_vel_starboard = desired_vel_starboard
        self._line_centroid = line_centroid
        self._line_ready = line_ready
        self._end_check = end_check
        self._steering_mode = steering_mode
        self._line_event = line_event

        # Preserve manual data collection interface
        self._collect_line_array = collect_line_array
        self._data_count_line = data_count_line
        self._ROWS_LINE = ROWS_LINE
        self._COLUMNS_LINE = COLUMNS_LINE
        self._white = white
        self._black = black

        # Loop communication and measurement variables
        self._loop_start = loop_start
        self._loop_done = loop_done
        self._imu = imu
        self._actual_port_pos = actual_port_pos
        self._actual_starboard_pos = actual_starboard_pos

        self._line_threshold = 0.1
        self._max_exit_correction = 2.0
        self._loop_entry_angle = _LOOP_ENTRY_DEG * (pi / 180)
        self._loop_exit_angle = _LOOP_EXIT_DEG * (pi / 180)
        self._exit_bias = _EXIT_BIAS_DEG * pi / 180

        self._state = _S0_INIT

    def run(self):
        while True:
            state = self._state
            stop = False
            follow = False

            #------------------------------------------------
            # State 0: Initialization
            if state == _S0_INIT:
                self._line_following.value = 0
                self._line_centroid.value = None
                self._data_count_line.value = 0
                self._line_ready.value = 0
                self._loop_start.value = 0
                self._loop_done.value = 0
                self._state = _S1_RESTING

            #------------------------------------------------
            # State 1: Resting
            elif state == _S1_RESTING:
                if (self._loop_start.value == 1
                    and self._stop_continuous.value == 0):
                    self._loop_done.value = 0
                    self._line_following.value = 1
                    self._line_ready.value = 1
                    self._end_check.value = 0
                    self._steering_mode.value = 1

                    self._heading_start = self._imu.euler()[0]
                    self._last_heading = self._heading_start
                    self._yaw_accumulated = 0
                    self._loop_entered = False

                    self._data_count_line.value = 0
                    self._state = _S4_FOLLOW_LOOP

                elif (self._line_following.value == 1
                      and self._end_check.value in (0, 1)):
                    # Keep both normal and black-bar line modes.
                    self._steering_mode.value = 1
                    self._data_count_line.value = 0
                    self._start_time = ticks_ms()
                    self._line_ready.value = 1
                    if self._end_check.value == 0:
                        self._state = _S2_FOLLOW_LINE
                    elif self._end_check.value == 1:
                        self._state = _S3_BLACK_BAR

            #------------------------------------------------
            # States 2 / 3: Normal or black-bar line following
            elif state == _S2_FOLLOW_LINE or state == _S3_BLACK_BAR:
                if self._stop_continuous.value == 1:
                    stop = True
                    if state == _S3_BLACK_BAR:
                        self._steering_mode.value = 0

                elif (self._line_following.value == 0
                      or (state == _S3_BLACK_BAR
                          and self._steering_mode.value != 1)):
                    # Another task owns the motors; do not write velocities.
                    self._line_ready.value = 0
                    self._state = _S1_RESTING

                else:
                    follow = True

            #------------------------------------------------
            # States 4 / 5: Follow the loop or exit it
            elif state == _S4_FOLLOW_LOOP or state == _S5_EXIT_LOOP:
                if (self._stop_continuous.value == 1
                    or self._loop_start.value == 0
                    or self._line_following.value == 0
                    or self._steering_mode.value != 1
                    or self._base_velocity.value <= 0
                    or (state == _S4_FOLLOW_LOOP
                        and self._K_line_p.value <= 0)):
                    stop = True

                # State 4: accumulate raw clockwise IMU heading.
                elif state == _S4_FOLLOW_LOOP:
                    heading = self._imu.euler()[0]
                    self._yaw_accumulated += (
                        heading - self._last_heading + pi
                    ) % (2 * pi) - pi
                    self._last_heading = heading

                    if (not self._loop_entered
                        and self._yaw_accumulated >= self._loop_entry_angle):
                        self._loop_entered = True
                        print("Loop entrance detected")

                    if (self._loop_entered
                        and self._yaw_accumulated >= self._loop_exit_angle):
                        # Take encoder references only when exit starts.
                        self._port_pos_start = self._actual_port_pos.value
                        self._starboard_pos_start = self._actual_starboard_pos.value
                        self._loop_line_cleared = False
                        self._exit_start_time = ticks_ms()

                        base = min(self._base_velocity.value, _EXIT_VELOCITY)
                        self._desired_vel_port.value = base
                        self._desired_vel_starboard.value = base
                        self._state = _S5_EXIT_LOOP
                    else:
                        follow = True

                # State 5: IMU-guided gap crossing and reacquisition.
                else:
                    displacement = (_R / 2) * (
                        self._actual_port_pos.value - self._port_pos_start
                        + (self._actual_starboard_pos.value
                           - self._starboard_pos_start)
                    )

                    if (displacement >= _MAX_EXIT_DISTANCE
                        or ticks_diff(ticks_ms(), self._exit_start_time)
                           >= _MAX_EXIT_TIME):
                        stop = True

                    else:
                        weights = self._line_sensor.normalize_all(
                            self._white, self._black)

                        if max(weights) < self._line_threshold:
                            self._loop_line_cleared = True

                        if (self._loop_line_cleared
                            and displacement >= _MIN_EXIT_DISTANCE
                            and max(weights[5], weights[6], weights[7]) >= 0.3):
                            self._loop_start.value = 0
                            self._loop_done.value = 1
                            self._line_following.value = 1
                            self._line_ready.value = 1
                            self._end_check.value = 0
                            self._steering_mode.value = 1
                            self._data_count_line.value = 0
                            self._start_time = ticks_ms()
                            self._state = _S2_FOLLOW_LINE

                        else:
                            # Restore missing yaw calculation from latest source.
                            yaw_relative = (
                                self._heading_start - self._imu.euler()[0] + pi
                            ) % (2 * pi) - pi

                            heading_desired = self._exit_bias * min(
                                1.0, max(0.0, displacement / _EXIT_BIAS_DISTANCE))
                            heading_error = (
                                heading_desired - yaw_relative + pi
                            ) % (2 * pi) - pi

                            base = min(self._base_velocity.value, _EXIT_VELOCITY)
                            limit = min(base, self._max_exit_correction)
                            correction = max(
                                -limit, min(limit, _K_EXIT_P * heading_error))
                            self._desired_vel_port.value = base - correction
                            self._desired_vel_starboard.value = base + correction

            #------------------------------------------------
            # Shared line sensor and steering logic for states 2, 3, 4.
            if follow:
                weights = self._line_sensor.normalize_all(self._white, self._black)

                # Only S3 recognizes a transverse black bar.
                black_bar = False
                if state == _S3_BLACK_BAR:
                    count = 0
                    for weight in weights:
                        if weight >= 0.6:
                            count += 1
                    black_bar = count >= 10

                if black_bar:
                    self._line_event.value = 2
                    stop = True
                else:
                    centroid = self._line_sensor.centroid()
                    self._line_centroid.value = centroid

                    if max(weights) < self._line_threshold or centroid is None:
                        if state != _S4_FOLLOW_LOOP:
                            self._line_event.value = 1
                        stop = True
                    else:
                        correction = self._K_line_p.value * centroid
                        self._desired_vel_port.value = (
                            self._base_velocity.value - correction)
                        self._desired_vel_starboard.value = (
                            self._base_velocity.value + correction)

                        # Preserve S2 manual logging; zero rows in standalone.
                        if (state == _S2_FOLLOW_LINE
                            and self._data_count_line.value < self._ROWS_LINE):
                            index = self._data_count_line.value * self._COLUMNS_LINE
                            self._collect_line_array.value[index] = ticks_diff(
                                ticks_ms(), self._start_time)
                            self._collect_line_array.value[index + 1] = centroid
                            self._data_count_line.value += 1

            #------------------------------------------------
            # Common stop logic; keep each original state's flag semantics.
            if stop:
                self._stop_continuous.value = 1
                self._line_following.value = 0
                self._line_ready.value = 0
                self._desired_vel_port.value = 0
                self._desired_vel_starboard.value = 0
                if state == _S3_BLACK_BAR:
                    self._end_check.value = 0
                elif state == _S4_FOLLOW_LOOP or state == _S5_EXIT_LOOP:
                    self._loop_start.value = 0
                    self._loop_done.value = 0
                    self._end_check.value = 0
                    self._steering_mode.value = 0
                self._state = _S1_RESTING

            # Return control to cooperative scheduler.
            yield self._state
