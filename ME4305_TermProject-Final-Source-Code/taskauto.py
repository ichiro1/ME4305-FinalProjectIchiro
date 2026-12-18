# TaskAuto coordinates the existing navigation tasks during standalone operation.
# Full course: CP0 through garage, cup, loop, slalom and reverse finish.

#======================================================= Legend ========================================================#
#| ------- : Major section break / State divider                                                                       |#
#| ....... : Minor section break / Sub-section divider                                                                 |#
#| ///     : Under construction / Section that is being tested but has not been confirmed to work in the final product |#
#=======================================================================================================================#

from time import ticks_ms, ticks_diff
from math import pi
from micropython import const

# State IDs are compile-time constants, not instance attributes.
_S0_INIT = const(0)
_S1_START_DELAY = const(1)
_S2_FOLLOW_INITIAL_LINE = const(2)
_S3_CHANGE_LANE = const(3)
_S4_APPROACH_GARAGE = const(4)
_S5_STOP_AT_GARAGE = const(5)
_S6_GARAGE = const(6)
_S7_APPROACH_CUP = const(7)
_S8_STOP_AT_CUP = const(8)
_S9_CUP = const(9)
_S10_APPROACH_LOOP = const(10)
_S11_SETTLE_LOOP = const(11)
_S12_FAULT = const(12)
_S13_LOOP = const(13)
_S14_SLALOM = const(14)
_S15_CENTER_CP7 = const(15)
_S16_SETTLE_REVERSE = const(16)
_S17_REVERSE_STRAIGHT = const(17)
_S18_REVERSE_ARC = const(18)
_S19_REVERSE_FINISH = const(19)
_S20_FINISHED = const(20)
_S21_SETTLE_AFTER_CUP = const(21)
_S22_ADVANCE_TO_CP3 = const(22)
_S23_SETTLE_AT_CP3 = const(23)
_S24_TURN_AT_CP3 = const(24)
_S25_SETTLE_AFTER_CP3 = const(25)

# Fixed integer tuning parameters (edit here before uploading).
_R = const(35)  # [mm]
_LANE_START_DISTANCE = const(450)  # [mm] from starting axle position
_GARAGE_MIN_DISTANCE = const(800)  # [mm] after lane change completion
_MAX_INITIAL_TIME = const(12000)  # [ms]
_MAX_LANE_TIME = const(15000)  # [ms]
_MAX_GARAGE_APPROACH_TIME = const(30000)  # [ms]
_SETTLING_TIME = const(500)  # [ms]
_MAX_GARAGE_TIME = const(45000)  # [ms]
_MAX_CUP_APPROACH_TIME = const(20000)  # [ms]
_MAX_CUP_TIME = const(45000)  # [ms]
_CP3_DISTANCE = const(135)  # mm from cup-complete axle position; tune
_CP3_TURN_SETTLING = const(200)  # ms within heading tolerance
_MAX_CP3_TIME = const(12000)  # ms per moving state
_LOOP_APPROACH_DISTANCE = const(150)  # mm west of CP3 (before CP4A)
_LOOP_APPROACH_MAX = const(350)  # mm west of CP3
_MAX_LOOP_APPROACH_TIME = const(12000)
_MAX_LOOP_TIME = const(35000)
_CP7_MIN_DISTANCE = const(1400)  # mm after loop reacquisition
_CP7_MAX_DISTANCE = const(2600)  # mm after loop reacquisition
_MAX_SLALOM_TIME = const(45000)
_REVERSE_STRAIGHT = const(100)  # mm, CP7 to arc tangent
_REVERSE_RADIUS = const(200)  # mm, finish arc
_REVERSE_FINISH = const(100)  # mm, arc end to CP8
_TRACK_WIDTH = const(140)  # mm; verify actual wheel track
_MAX_FINISH_SEGMENT_TIME = const(15000)  # ms per segment

class TaskAuto:

    def __init__(self, line_following, line_ready, change_lane, stop_continuous, end_check, steering_mode, line_event, base_velocity, desired_vel_port, 
                 desired_vel_starboard, actual_port_pos, actual_starboard_pos, start_delay, start_velocity, garage_start, garage_done, cup_start, cup_done, 
                 loop_start, loop_done, imu, auto_drive):

        #................................................
        # Task Communication Attributes
        self._line_following = line_following
        self._line_ready = line_ready
        self._change_lane = change_lane
        self._stop_continuous = stop_continuous
        self._end_check = end_check
        self._steering_mode = steering_mode
        self._line_event = line_event
        self._garage_start = garage_start
        self._garage_done = garage_done
        self._cup_start = cup_start
        self._cup_done = cup_done
        self._loop_start = loop_start
        self._loop_done = loop_done
        self._imu = imu
        self._auto_drive = auto_drive

        #................................................
        # Velocity and Position Attributes
        self._base_velocity = base_velocity
        self._desired_vel_port = desired_vel_port
        self._desired_vel_starboard = desired_vel_starboard
        self._actual_port_pos = actual_port_pos
        self._actual_starboard_pos = actual_starboard_pos

        #................................................
        # Autonomous Parameters
        self._start_delay = start_delay # [ms]
        self._start_velocity = start_velocity # [rad/s]
        # /// Preliminary track distances; verify experimentally

        #................................................
        # Additional maneuver timeouts and settling period

        #................................................
        # Remaining course parameters (preliminary; measure on track)
        # CP3: stop at the corner, then turn right before resuming line following.
        self._cp3_velocity = 2.0            # rad/s
        self._cp3_k_p = 3.0
        self._cp3_max_turn_velocity = 3.0   # rad/s
        self._cp3_turn_tolerance = 2 * pi / 180
        self._cp7_center_distance = 81.5    # mm; measure sensor-to-axle offset
        self._finish_velocity = 2.0         # rad/s
        self._finish_k_p = 3.0
        self._heading_tolerance = 15 * pi / 180

        #................................................
        # Initial state
        self._state = _S0_INIT

    def run(self):

        while True:

            state = self._state
            # Shared time, encoder and heading calculations. Only read the IMU
            # during states that actually need it.
            if state != _S0_INIT:
                elapsed = ticks_diff(ticks_ms(), self._start_time)
            if state in (_S2_FOLLOW_INITIAL_LINE, _S4_APPROACH_GARAGE,
                         _S22_ADVANCE_TO_CP3, _S10_APPROACH_LOOP, _S14_SLALOM,
                         _S15_CENTER_CP7, _S17_REVERSE_STRAIGHT,
                         _S18_REVERSE_ARC, _S19_REVERSE_FINISH):
                displacement = (_R / 2) * (
                    self._actual_port_pos.value - self._port_pos_start
                    + self._actual_starboard_pos.value - self._starboard_pos_start)
            if (state in (_S22_ADVANCE_TO_CP3, _S24_TURN_AT_CP3,
                          _S10_APPROACH_LOOP, _S14_SLALOM, _S17_REVERSE_STRAIGHT,
                          _S18_REVERSE_ARC, _S19_REVERSE_FINISH)
                or (state == _S25_SETTLE_AFTER_CP3 and elapsed >= _SETTLING_TIME)
                or (state == _S15_CENTER_CP7 and self._centering_started)):
                yaw_relative = (self._heading_start - self._imu.euler()[0] + pi) % (2 * pi) - pi

            #------------------------------------------------
            # State 0: Initialization
            if state == _S0_INIT:
                self._stop_continuous.value = 1
                self._line_following.value = 0
                self._line_ready.value = 0
                self._change_lane.value = 0
                self._end_check.value = 0
                self._steering_mode.value = 0
                self._line_event.value = 0
                self._desired_vel_port.value = 0
                self._desired_vel_starboard.value = 0
                self._base_velocity.value = self._start_velocity
                self._garage_start.value = 0
                self._garage_done.value = 0
                self._cup_start.value = 0
                self._cup_done.value = 0
                self._loop_start.value = 0
                self._loop_done.value = 0
                self._auto_drive.value = 0
                self._state = _S1_START_DELAY

            #------------------------------------------------
            # State 1: Nonblocking Startup Delay
            elif state == _S1_START_DELAY:
                if elapsed >= self._start_delay:

                    # Record encoder references before motion begins
                    self._line_event.value = 0
                    self._end_check.value = 0
                    self._steering_mode.value = 1
                    self._line_following.value = 1
                    self._stop_continuous.value = 0
                    self._state = _S2_FOLLOW_INITIAL_LINE

            #------------------------------------------------
            # State 2: Follow Initial Line
            elif state == _S2_FOLLOW_INITIAL_LINE:
                if (self._stop_continuous.value == 1
                    or elapsed >= _MAX_INITIAL_TIME):
                    self._state = _S12_FAULT
                elif displacement >= _LANE_START_DISTANCE:

                    # Transfer steering ownership to TaskChangeLane
                    self._line_following.value = 0
                    self._line_ready.value = 0
                    self._end_check.value = 0
                    self._line_event.value = 0
                    self._steering_mode.value = 2
                    self._change_lane.value = 1
                    self._state = _S3_CHANGE_LANE

            #------------------------------------------------
            # State 3: Wait for Lane Change Completion
            elif state == _S3_CHANGE_LANE:
                if (self._stop_continuous.value == 1
                    or elapsed >= _MAX_LANE_TIME):
                    self._state = _S12_FAULT
                elif (self._change_lane.value == 0
                      and self._line_following.value == 1
                      and self._steering_mode.value == 1):

                    # TaskChangeLane has already enabled line following
                    self._state = _S4_APPROACH_GARAGE

            #------------------------------------------------
            # State 4: Follow Line to Garage Entrance
            elif state == _S4_APPROACH_GARAGE:
                if self._stop_continuous.value == 1:

                    # A line endpoint is only plausible after sufficient travel
                    if (self._line_event.value == 1
                        and displacement >= _GARAGE_MIN_DISTANCE):

                        # Hold the stop until both motor tasks have disabled.
                        self._state = _S5_STOP_AT_GARAGE
                    else:
                        self._state = _S12_FAULT
                elif elapsed >= _MAX_GARAGE_APPROACH_TIME:
                    self._state = _S12_FAULT

            #------------------------------------------------
            # Shared nonblocking settling (state IDs retained for diagnostics).
            elif state in (_S5_STOP_AT_GARAGE, _S8_STOP_AT_CUP,
                           _S21_SETTLE_AFTER_CUP, _S23_SETTLE_AT_CP3,
                           _S11_SETTLE_LOOP, _S16_SETTLE_REVERSE):
                if elapsed >= _SETTLING_TIME:
                    if state in (_S21_SETTLE_AFTER_CUP, _S23_SETTLE_AT_CP3,
                                 _S16_SETTLE_REVERSE):
                        self._steering_mode.value = 5
                        self._auto_drive.value = 1
                    if state == _S5_STOP_AT_GARAGE:
                        self._line_event.value = 0
                        self._garage_done.value = 0
                        self._garage_start.value = 1
                        self._steering_mode.value = 3
                        self._state = _S6_GARAGE
                    elif state == _S8_STOP_AT_CUP:
                        self._line_event.value = 0
                        self._cup_done.value = 0
                        self._cup_start.value = 1
                        self._steering_mode.value = 4
                        self._state = _S9_CUP
                    elif state == _S21_SETTLE_AFTER_CUP:
                        self._line_event.value = 0
                        self._state = _S22_ADVANCE_TO_CP3
                    elif state == _S23_SETTLE_AT_CP3:
                        self._turn_settling_start = None
                        self._state = _S24_TURN_AT_CP3
                    elif state == _S11_SETTLE_LOOP:
                        self._line_event.value = 0
                        self._loop_done.value = 0
                        self._loop_start.value = 1
                        self._steering_mode.value = 1
                        self._end_check.value = 0
                        self._line_following.value = 1
                        self._state = _S13_LOOP
                    elif state == _S16_SETTLE_REVERSE:
                        self._heading_start = self._imu.euler()[0]
                        self._state = _S17_REVERSE_STRAIGHT
                    self._stop_continuous.value = 0

            #------------------------------------------------
            # State 6: Wait for Garage Completion
            elif state == _S6_GARAGE:
                if (self._garage_done.value == 1
                    and self._garage_start.value == 0):

                    # TaskGarage owns the handoff to black-bar line following.
                    # Leave any new line_event intact.
                    self._state = _S7_APPROACH_CUP
                elif (self._stop_continuous.value == 1
                      or elapsed >= _MAX_GARAGE_TIME):
                    self._state = _S12_FAULT

            #------------------------------------------------
            # State 7: Follow Line to the Cup Black Bar
            elif state == _S7_APPROACH_CUP:
                if self._stop_continuous.value == 1:
                    if self._line_event.value == 2:
                        self._state = _S8_STOP_AT_CUP
                    else:
                        self._state = _S12_FAULT
                elif elapsed >= _MAX_CUP_APPROACH_TIME:
                    self._state = _S12_FAULT

            #------------------------------------------------
            # State 9: Wait for Cup Completion
            elif state == _S9_CUP:
                if (self._stop_continuous.value == 1
                    or elapsed >= _MAX_CUP_TIME):
                    self._state = _S12_FAULT
                elif (self._cup_done.value == 1
                      and self._cup_start.value == 0):

                    # Interrupt TaskCup's automatic handoff to TaskLine.
                    # Record the axle position and south-facing heading at cup completion.
                    self._heading_start = self._imu.euler()[0]
                    self._state = _S21_SETTLE_AFTER_CUP

            #------------------------------------------------
            # State 22: Advance axle to CP3 with heading control
            elif state == _S22_ADVANCE_TO_CP3:
                heading_error = -yaw_relative
                if (self._stop_continuous.value == 1
                    or self._auto_drive.value != 1
                    or self._steering_mode.value != 5
                    or elapsed >= _MAX_CP3_TIME
                    or abs(heading_error) > 35 * pi / 180):
                    self._state = _S12_FAULT
                elif displacement >= _CP3_DISTANCE:
                    self._state = _S23_SETTLE_AT_CP3
                else:
                    base = self._cp3_velocity
                    correction = max(-base, min(base, self._cp3_k_p * heading_error))
                    self._desired_vel_port.value = base - correction
                    self._desired_vel_starboard.value = base + correction

            #------------------------------------------------
            # State 24: Turn right 90 degrees using original cup-exit heading
            elif state == _S24_TURN_AT_CP3:
                heading_error = (-pi / 2 - yaw_relative + pi) % (2 * pi) - pi
                if (self._stop_continuous.value == 1
                    or self._auto_drive.value != 1
                    or self._steering_mode.value != 5
                    or elapsed >= _MAX_CP3_TIME):
                    self._state = _S12_FAULT
                elif abs(heading_error) <= self._cp3_turn_tolerance:
                    self._desired_vel_port.value = 0
                    self._desired_vel_starboard.value = 0
                    if self._turn_settling_start is None:
                        self._turn_settling_start = ticks_ms()
                    elif ticks_diff(ticks_ms(), self._turn_settling_start) >= _CP3_TURN_SETTLING:
                        self._state = _S25_SETTLE_AFTER_CP3
                else:
                    self._turn_settling_start = None
                    limit = self._cp3_max_turn_velocity
                    correction = max(-limit, min(limit, self._cp3_k_p * heading_error))
                    self._desired_vel_port.value = -correction
                    self._desired_vel_starboard.value = correction

            #------------------------------------------------
            # State 25: Settle after turn and resume westward line following
            elif state == _S25_SETTLE_AFTER_CP3:
                if elapsed >= _SETTLING_TIME:
                    if abs((-pi / 2 - yaw_relative + pi) % (2 * pi) - pi) > 5 * pi / 180:
                        self._state = _S12_FAULT
                    else:

                        # New heading and displacement references for the straight to CP4A.
                        self._heading_start = self._imu.euler()[0]
                        self._line_event.value = 0
                        self._end_check.value = 0
                        self._steering_mode.value = 1
                        self._line_following.value = 1
                        self._stop_continuous.value = 0
                        self._state = _S10_APPROACH_LOOP

            #------------------------------------------------
            # State 10: Follow the straight from CP3 toward CP4A
            elif state == _S10_APPROACH_LOOP:
                heading_error = yaw_relative
                if (self._stop_continuous.value == 1
                    or displacement >= _LOOP_APPROACH_MAX
                    or elapsed >= _MAX_LOOP_APPROACH_TIME):
                    self._state = _S12_FAULT
                elif (displacement >= _LOOP_APPROACH_DISTANCE
                      and abs(heading_error) <= self._heading_tolerance):

                    # TaskLine accepts loop_start only from its resting state.
                    self._state = _S11_SETTLE_LOOP

            #------------------------------------------------
            # State 13: Wait for TaskLine loop and exit completion
            elif state == _S13_LOOP:
                if (self._stop_continuous.value == 1
                    or elapsed >= _MAX_LOOP_TIME):
                    self._state = _S12_FAULT
                elif (self._loop_done.value == 1
                      and self._loop_start.value == 0
                      and self._line_following.value == 1):
                    self._heading_start = self._imu.euler()[0]
                    self._state = _S14_SLALOM

            #------------------------------------------------
            # State 14: Follow the slalom and approach CP7
            elif state == _S14_SLALOM:
                heading_error = yaw_relative
                if self._stop_continuous.value == 1:

                    # CP7 is an endpoint, not a transverse black bar.
                    # Require plausible path length and east-facing heading.
                    if (self._line_event.value == 1
                        and _CP7_MIN_DISTANCE <= displacement <= _CP7_MAX_DISTANCE
                        and abs(abs(heading_error) - pi) <= 35 * pi / 180):
                        self._centering_started = False
                        self._state = _S15_CENTER_CP7
                    else:
                        self._state = _S12_FAULT
                elif (displacement >= _CP7_MAX_DISTANCE
                      or elapsed >= _MAX_SLALOM_TIME):
                    self._state = _S12_FAULT

            #------------------------------------------------
            # State 15: Advance axle to CP7 after front sensor loses line
            elif state == _S15_CENTER_CP7:
                if not self._centering_started:
                    if elapsed >= _SETTLING_TIME:
                        self._heading_start = self._imu.euler()[0]
                        # Keep endpoint encoder references to include coast distance.
                        self._line_event.value = 0
                        self._steering_mode.value = 5
                        self._auto_drive.value = 1
                        self._stop_continuous.value = 0
                        self._start_time = ticks_ms()
                        self._centering_started = True
                else:
                    heading_error = -yaw_relative
                    if (self._stop_continuous.value == 1
                        or elapsed >= _MAX_FINISH_SEGMENT_TIME
                        or abs(heading_error) > 35 * pi / 180):
                        self._state = _S12_FAULT
                    elif displacement >= self._cp7_center_distance:
                        self._state = _S16_SETTLE_REVERSE
                    else:
                        base = self._finish_velocity
                        correction = max(-base, min(base, self._finish_k_p * heading_error))
                        self._desired_vel_port.value = base - correction
                        self._desired_vel_starboard.value = base + correction

            #------------------------------------------------
            # States 17-19: Reverse along straight, arc and final straight
            elif (self._state == _S17_REVERSE_STRAIGHT
                  or self._state == _S18_REVERSE_ARC
                  or self._state == _S19_REVERSE_FINISH):

                # Signed encoder displacement is negative in reverse.

                displacement = -displacement
                base = self._finish_velocity
                arc_length = _REVERSE_RADIUS * pi / 2
                feedforward = 0.0
                if self._state == _S17_REVERSE_STRAIGHT:
                    target = 0.0
                    distance = _REVERSE_STRAIGHT
                elif state == _S18_REVERSE_ARC:
                    target = -min(max(displacement, 0), arc_length) / _REVERSE_RADIUS
                    distance = arc_length
                    feedforward = -base * _TRACK_WIDTH / (2 * _REVERSE_RADIUS)
                else:
                    target = -pi / 2
                    distance = _REVERSE_FINISH
                heading_error = (target - yaw_relative + pi) % (2 * pi) - pi
                if (self._stop_continuous.value == 1
                    or self._auto_drive.value != 1
                    or self._steering_mode.value != 5
                    or elapsed >= _MAX_FINISH_SEGMENT_TIME
                    or abs(heading_error) > 35 * pi / 180):
                    self._state = _S12_FAULT
                elif displacement >= distance:
                    if abs(heading_error) > self._heading_tolerance:
                        self._state = _S12_FAULT
                    elif state == _S19_REVERSE_FINISH:
                        self._state = _S20_FINISHED
                    else:
                        if state == _S17_REVERSE_STRAIGHT:
                            self._state = _S18_REVERSE_ARC
                        else:
                            self._state = _S19_REVERSE_FINISH
                else:
                    correction = max(-base, min(base, feedforward + self._finish_k_p * heading_error))
                    self._desired_vel_port.value = -base - correction
                    self._desired_vel_starboard.value = -base + correction

            #------------------------------------------------
            # Record new state entry time and encoder origin once per transition.
            if self._state != state:
                self._start_time = ticks_ms()
                if self._state in (_S2_FOLLOW_INITIAL_LINE, _S4_APPROACH_GARAGE,
                                   _S21_SETTLE_AFTER_CUP, _S10_APPROACH_LOOP,
                                   _S14_SLALOM, _S15_CENTER_CP7, _S17_REVERSE_STRAIGHT,
                                   _S18_REVERSE_ARC, _S19_REVERSE_FINISH):
                    self._port_pos_start = self._actual_port_pos.value
                    self._starboard_pos_start = self._actual_starboard_pos.value

            # Shared stop on entry to a settling state, or latched finish/fault.
            if (self._state in (_S20_FINISHED, _S12_FAULT)
                or (self._state != state and self._state in (
                    _S5_STOP_AT_GARAGE, _S8_STOP_AT_CUP, _S11_SETTLE_LOOP,
                    _S15_CENTER_CP7, _S16_SETTLE_REVERSE, _S21_SETTLE_AFTER_CUP,
                    _S23_SETTLE_AT_CP3, _S25_SETTLE_AFTER_CP3))):
                self._stop_continuous.value = 1
                self._line_following.value = 0
                self._line_ready.value = 0
                self._end_check.value = 0
                self._steering_mode.value = 0
                self._auto_drive.value = 0
                self._desired_vel_port.value = 0
                self._desired_vel_starboard.value = 0
                if self._state in (_S20_FINISHED, _S12_FAULT):
                    self._change_lane.value = 0
                    self._garage_start.value = 0
                    self._cup_start.value = 0
                    self._loop_start.value = 0

            #------------------------------------------------
            yield self._state
