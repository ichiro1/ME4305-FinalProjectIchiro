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

class TaskAuto:

    def __init__(self, line_following, line_ready, change_lane, stop_continuous, end_check, steering_mode, line_event, base_velocity, desired_vel_port, 
                 desired_vel_starboard, actual_port_pos, actual_starboard_pos, start_delay, start_velocity, garage_start, garage_done, cup_start, cup_done, 
                 loop_start, loop_done, imu, auto_drive,):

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

        #................................................
        # Loop and Steering Attributes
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
        # Autonomous Startup Parameters
        self._start_delay = start_delay
        self._start_velocity = start_velocity

        #................................................
        # Heading Controller and Finish Parameters
        self._cp3_velocity = 2.0
        self._cp3_k_p = 3.0
        self._cp3_max_turn_velocity = 3.0
        self._cp3_turn_tolerance = 2 * pi / 180
        self._cp7_center_distance = 81.5
        self._finish_velocity = 2.0
        self._finish_k_p = 3.0
        self._heading_tolerance = 15 * pi / 180

        #................................................
        # Task States
        self._S0_INIT = 0
        self._S1_START_DELAY = 1
        self._S2_FOLLOW_INITIAL_LINE = 2
        self._S3_CHANGE_LANE = 3
        self._S4_APPROACH_GARAGE = 4
        self._S5_STOP_AT_GARAGE = 5
        self._S6_GARAGE = 6
        self._S7_APPROACH_CUP = 7
        self._S8_STOP_AT_CUP = 8
        self._S9_CUP = 9
        self._S10_APPROACH_LOOP = 10
        self._S11_SETTLE_LOOP = 11
        self._S12_FAULT = 12
        self._S13_LOOP = 13
        self._S14_SPATH = 14
        self._S15_CENTER_CP7 = 15
        self._S16_SETTLE_REVERSE = 16
        self._S17_REVERSE_STRAIGHT = 17
        self._S18_REVERSE_ARC = 18
        self._S19_REVERSE_FINISH = 19
        self._S20_FINISHED = 20
        self._S21_SETTLE_AFTER_CUP = 21
        self._S22_ADVANCE_TO_CP3 = 22
        self._S23_SETTLE_AT_CP3 = 23
        self._S24_TURN_AT_CP3 = 24
        self._S25_SETTLE_AFTER_CP3 = 25

        #................................................
        # Navigation and Timing Parameters
        self._r = 35
        self._lane_start_distance = 450
        self._garage_min_distance = 800
        self._max_initial_time = 12000
        self._max_lane_time = 15000
        self._max_garage_approach_time = 30000
        self._settling_time = 500
        self._max_garage_time = 45000
        self._max_cup_approach_time = 20000
        self._max_cup_time = 45000
        self._cp3_distance = 135
        self._cp3_turn_settling = 200
        self._max_cp3_time = 12000
        self._loop_approach_distance = 150
        self._loop_approach_max = 350
        self._max_loop_approach_time = 12000
        self._max_loop_time = 35000
        self._cp7_min_distance = 1400
        self._cp7_max_distance = 2600
        self._max_slalom_time = 45000
        self._reverse_straight = 100
        self._reverse_radius = 200
        self._reverse_finish = 100
        self._track_width = 140
        self._max_finish_segment_time = 15000


        self._state = self._S0_INIT

    #------------------------------------------------
    def run(self):
        while True:
            state = self._state

            #------------------------------------------------
            # State 0: Initialization
            if state == self._S0_INIT:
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
                self._state = self._S1_START_DELAY

            #------------------------------------------------
            # State 1: Startup Delay
            elif state == self._S1_START_DELAY:
                elapsed = ticks_diff(ticks_ms(), self._start_time)
                if elapsed >= self._start_delay:
                    self._line_event.value = 0
                    self._end_check.value = 0
                    self._steering_mode.value = 1
                    self._line_following.value = 1
                    self._stop_continuous.value = 0
                    self._state = self._S2_FOLLOW_INITIAL_LINE

            #------------------------------------------------
            # State 2: Follow Initial Line
            elif state == self._S2_FOLLOW_INITIAL_LINE:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Encoder Displacement Calculations
                displacement = (
                    (self._r / 2)
                    * (
                        self._actual_port_pos.value - self._port_pos_start
                        + self._actual_starboard_pos.value - self._starboard_pos_start
                    )
                )

                #................................................
                # Check for Stop Conditions
                if self._stop_continuous.value == 1 or elapsed >= self._max_initial_time:
                    self._state = self._S12_FAULT
                elif displacement >= self._lane_start_distance:
                    self._line_following.value = 0

                    #................................................
                    # Transfer Steering Ownership to TaskChangeLane
                    self._line_ready.value = 0
                    self._end_check.value = 0
                    self._line_event.value = 0
                    self._steering_mode.value = 2
                    self._change_lane.value = 1
                    self._state = self._S3_CHANGE_LANE

            #------------------------------------------------
            # State 3: Wait for Lane Change Completion
            elif state == self._S3_CHANGE_LANE:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Check Lane Change Completion
                if self._stop_continuous.value == 1 or elapsed >= self._max_lane_time:
                    self._state = self._S12_FAULT
                elif (
                    self._change_lane.value == 0
                    and self._line_following.value == 1
                    and self._steering_mode.value == 1
                ):
                    self._state = self._S4_APPROACH_GARAGE

            #------------------------------------------------
            # State 4: Follow Line to Garage Entrance
            elif state == self._S4_APPROACH_GARAGE:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Encoder Displacement Calculations
                displacement = (
                    (self._r / 2)
                    * (
                        self._actual_port_pos.value - self._port_pos_start
                        + self._actual_starboard_pos.value - self._starboard_pos_start
                    )
                )

                #................................................
                # Check Garage Entrance Event
                if self._stop_continuous.value == 1:
                    if self._line_event.value == 1 and displacement >= self._garage_min_distance:
                        self._state = self._S5_STOP_AT_GARAGE
                    else:
                        self._state = self._S12_FAULT
                elif elapsed >= self._max_garage_approach_time:
                    self._state = self._S12_FAULT

            #------------------------------------------------
            # State 5: Stop at Garage
            elif state == self._S5_STOP_AT_GARAGE:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Settle and Activate TaskGarage
                if elapsed >= self._settling_time:
                    self._line_event.value = 0
                    self._garage_done.value = 0
                    self._garage_start.value = 1
                    self._steering_mode.value = 3
                    self._state = self._S6_GARAGE
                    self._stop_continuous.value = 0

            #------------------------------------------------
            # State 6: Wait for Garage Completion
            elif state == self._S6_GARAGE:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Check Garage Completion and Timeout
                if self._garage_done.value == 1 and self._garage_start.value == 0:
                    self._state = self._S7_APPROACH_CUP
                elif self._stop_continuous.value == 1 or elapsed >= self._max_garage_time:
                    self._state = self._S12_FAULT

            #------------------------------------------------
            # State 7: Follow Line to Cup Black Bar
            elif state == self._S7_APPROACH_CUP:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Check Cup Black Bar Event
                if self._stop_continuous.value == 1:
                    if self._line_event.value == 2:
                        self._state = self._S8_STOP_AT_CUP
                    else:
                        self._state = self._S12_FAULT
                elif elapsed >= self._max_cup_approach_time:
                    self._state = self._S12_FAULT

            #------------------------------------------------
            # State 8: Stop at Cup
            elif state == self._S8_STOP_AT_CUP:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Settle and Activate TaskCup
                if elapsed >= self._settling_time:
                    self._line_event.value = 0
                    self._cup_done.value = 0
                    self._cup_start.value = 1
                    self._steering_mode.value = 4
                    self._state = self._S9_CUP
                    self._stop_continuous.value = 0

            #------------------------------------------------
            # State 9: Wait for Cup Completion
            elif state == self._S9_CUP:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Check Cup Completion and Timeout
                if self._stop_continuous.value == 1 or elapsed >= self._max_cup_time:
                    self._state = self._S12_FAULT
                elif self._cup_done.value == 1 and self._cup_start.value == 0:
                    self._heading_start = self._imu.euler()[0]
                    self._state = self._S21_SETTLE_AFTER_CUP

            #------------------------------------------------
            # State 10: Approach Circular Loop
            elif state == self._S10_APPROACH_LOOP:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Encoder Displacement Calculations
                displacement = (
                    (self._r / 2)
                    * (
                        self._actual_port_pos.value - self._port_pos_start
                        + self._actual_starboard_pos.value - self._starboard_pos_start
                    )
                )

                #................................................
                # Heading Measurements
                yaw_relative = (self._heading_start - self._imu.euler()[0] + pi) % (2 * pi) - pi
                heading_error = yaw_relative

                #................................................
                # Check Loop Approach Conditions
                if (
                    self._stop_continuous.value == 1
                    or displacement >= self._loop_approach_max
                    or elapsed >= self._max_loop_approach_time
                ):
                    self._state = self._S12_FAULT
                elif (
                    displacement >= self._loop_approach_distance
                    and abs(heading_error) <= self._heading_tolerance
                ):
                    self._state = self._S11_SETTLE_LOOP

            #------------------------------------------------
            # State 11: Settle Before Loop
            elif state == self._S11_SETTLE_LOOP:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Settle and Activate TaskLine Loop Mode
                if elapsed >= self._settling_time:
                    self._line_event.value = 0
                    self._loop_done.value = 0
                    self._loop_start.value = 1
                    self._steering_mode.value = 1
                    self._end_check.value = 0
                    self._line_following.value = 1
                    self._state = self._S13_LOOP
                    self._stop_continuous.value = 0

            #------------------------------------------------
            # State 12: Latched Fault
            elif state == self._S12_FAULT:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

            #------------------------------------------------
            # State 13: Wait for Loop and Exit Completion
            elif state == self._S13_LOOP:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Check Loop Completion and Timeout
                if self._stop_continuous.value == 1 or elapsed >= self._max_loop_time:
                    self._state = self._S12_FAULT
                elif (
                    self._loop_done.value == 1
                    and self._loop_start.value == 0
                    and self._line_following.value == 1
                ):
                    self._heading_start = self._imu.euler()[0]
                    self._state = self._S14_SPATH

            #------------------------------------------------
            # State 14: Follow Slalom to CP7
            elif state == self._S14_SPATH:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Encoder Displacement Calculations
                displacement = (
                    (self._r / 2)
                    * (
                        self._actual_port_pos.value - self._port_pos_start
                        + self._actual_starboard_pos.value - self._starboard_pos_start
                    )
                )

                #................................................
                # Heading Measurements
                yaw_relative = (self._heading_start - self._imu.euler()[0] + pi) % (2 * pi) - pi
                heading_error = yaw_relative

                #................................................
                # Check CP7 Endpoint Conditions
                if self._stop_continuous.value == 1:
                    if (
                        self._line_event.value == 1
                        and self._cp7_min_distance <= displacement <= self._cp7_max_distance
                        and abs(abs(heading_error) - pi) <= 35 * pi / 180
                    ):
                        self._centering_started = False
                        self._state = self._S15_CENTER_CP7
                    else:
                        self._state = self._S12_FAULT
                elif displacement >= self._cp7_max_distance or elapsed >= self._max_slalom_time:
                    self._state = self._S12_FAULT

            elif state == self._S15_CENTER_CP7:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Encoder Displacement Calculations
                displacement = (
                    (self._r / 2)
                    * (
                        self._actual_port_pos.value - self._port_pos_start
                        + self._actual_starboard_pos.value - self._starboard_pos_start
                    )
                )

                #................................................
                # Heading Measurement During Centering
                if self._centering_started:
                    yaw_relative = (
                        ((self._heading_start - self._imu.euler()[0] + pi) % (2 * pi))
                        - pi
                    )

                #................................................
                # Settle and Center Axle at CP7
                if not self._centering_started:
                    if elapsed >= self._settling_time:
                        self._heading_start = self._imu.euler()[0]
                        self._line_event.value = 0
                        self._steering_mode.value = 5
                        self._auto_drive.value = 1
                        self._stop_continuous.value = 0
                        self._start_time = ticks_ms()
                        self._centering_started = True
                else:
                    heading_error = -yaw_relative
                    if (
                        self._stop_continuous.value == 1
                        or elapsed >= self._max_finish_segment_time
                        or abs(heading_error) > 35 * pi / 180
                    ):
                        self._state = self._S12_FAULT
                    elif displacement >= self._cp7_center_distance:
                        self._state = self._S16_SETTLE_REVERSE
                    else:
                        base = self._finish_velocity

                        #................................................
                        # Heading Controller

                        correction = max(-base, min(base, self._finish_k_p * heading_error))
                        self._desired_vel_port.value = base - correction
                        self._desired_vel_starboard.value = base + correction

            #------------------------------------------------
            # State 16: Settle Before Reverse
            elif state == self._S16_SETTLE_REVERSE:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Settle and Enable Reverse Control
                if elapsed >= self._settling_time:
                    self._steering_mode.value = 5
                    self._auto_drive.value = 1
                    self._heading_start = self._imu.euler()[0]
                    self._state = self._S17_REVERSE_STRAIGHT
                    self._stop_continuous.value = 0

            #------------------------------------------------
            # State 17: Reverse Straight
            elif state == self._S17_REVERSE_STRAIGHT:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Encoder Displacement Calculations
                displacement = (
                    (self._r / 2)
                    * (
                        self._actual_port_pos.value - self._port_pos_start
                        + self._actual_starboard_pos.value - self._starboard_pos_start
                    )
                )

                #................................................
                # Heading Measurements
                yaw_relative = (self._heading_start - self._imu.euler()[0] + pi) % (2 * pi) - pi

                #................................................
                # Reverse Displacement and Heading Target
                displacement = -displacement
                base = self._finish_velocity
                arc_length = self._reverse_radius * pi / 2
                feedforward = 0.0
                target = 0.0
                distance = self._reverse_straight
                heading_error = (target - yaw_relative + pi) % (2 * pi) - pi

                #................................................
                # Check Stop and Segment Completion Conditions
                if (
                    self._stop_continuous.value == 1
                    or self._auto_drive.value != 1
                    or self._steering_mode.value != 5
                    or elapsed >= self._max_finish_segment_time
                    or abs(heading_error) > 35 * pi / 180
                ):
                    self._state = self._S12_FAULT
                elif displacement >= distance:
                    if abs(heading_error) > self._heading_tolerance:
                        self._state = self._S12_FAULT
                    else:
                        self._state = self._S18_REVERSE_ARC
                else:

                    #................................................
                    # Heading Controller
                    correction = (
                        max(-base, min(base, feedforward + self._finish_k_p * heading_error))
                    )
                    self._desired_vel_port.value = -base - correction
                    self._desired_vel_starboard.value = -base + correction

            #------------------------------------------------
            # State 18: Reverse Arc
            elif state == self._S18_REVERSE_ARC:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Encoder Displacement Calculations
                displacement = (
                    (self._r / 2)
                    * (
                        self._actual_port_pos.value - self._port_pos_start
                        + self._actual_starboard_pos.value - self._starboard_pos_start
                    )
                )

                #................................................
                # Heading Measurements
                yaw_relative = (self._heading_start - self._imu.euler()[0] + pi) % (2 * pi) - pi

                #................................................
                # Reverse Arc Heading Target and Feedforward
                displacement = -displacement
                base = self._finish_velocity
                arc_length = self._reverse_radius * pi / 2
                feedforward = 0.0
                target = -min(max(displacement, 0), arc_length) / self._reverse_radius
                distance = arc_length
                feedforward = -base * self._track_width / (2 * self._reverse_radius)
                heading_error = (target - yaw_relative + pi) % (2 * pi) - pi

                #................................................
                # Check Stop and Segment Completion Conditions
                if (
                    self._stop_continuous.value == 1
                    or self._auto_drive.value != 1
                    or self._steering_mode.value != 5
                    or elapsed >= self._max_finish_segment_time
                    or abs(heading_error) > 35 * pi / 180
                ):
                    self._state = self._S12_FAULT
                elif displacement >= distance:
                    if abs(heading_error) > self._heading_tolerance:
                        self._state = self._S12_FAULT
                    else:
                        self._state = self._S19_REVERSE_FINISH
                else:

                    #................................................
                    # Heading Controller
                    correction = (
                        max(-base, min(base, feedforward + self._finish_k_p * heading_error))
                    )
                    self._desired_vel_port.value = -base - correction
                    self._desired_vel_starboard.value = -base + correction

            #------------------------------------------------
            # State 19: Reverse to CP8
            elif state == self._S19_REVERSE_FINISH:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Encoder Displacement Calculations
                displacement = (
                    (self._r / 2)
                    * (
                        self._actual_port_pos.value - self._port_pos_start
                        + self._actual_starboard_pos.value - self._starboard_pos_start
                    )
                )

                #................................................
                # Heading Measurements
                yaw_relative = (self._heading_start - self._imu.euler()[0] + pi) % (2 * pi) - pi

                #................................................
                # Final Reverse Heading Target
                displacement = -displacement
                base = self._finish_velocity
                arc_length = self._reverse_radius * pi / 2
                feedforward = 0.0
                target = -pi / 2
                distance = self._reverse_finish
                heading_error = (target - yaw_relative + pi) % (2 * pi) - pi

                #................................................
                # Check Stop and Segment Completion Conditions
                if (
                    self._stop_continuous.value == 1
                    or self._auto_drive.value != 1
                    or self._steering_mode.value != 5
                    or elapsed >= self._max_finish_segment_time
                    or abs(heading_error) > 35 * pi / 180
                ):
                    self._state = self._S12_FAULT
                elif displacement >= distance:
                    if abs(heading_error) > self._heading_tolerance:
                        self._state = self._S12_FAULT
                    else:
                        self._state = self._S20_FINISHED
                else:

                    #................................................
                    # Heading Controller
                    correction = (
                        max(-base, min(base, feedforward + self._finish_k_p * heading_error))
                    )
                    self._desired_vel_port.value = -base - correction
                    self._desired_vel_starboard.value = -base + correction

            #------------------------------------------------
            # State 20: Finished
            elif state == self._S20_FINISHED:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

            #------------------------------------------------
            # State 21: Settle After Cup
            elif state == self._S21_SETTLE_AFTER_CUP:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Settle and Enable CP3 Approach
                if elapsed >= self._settling_time:
                    self._steering_mode.value = 5
                    self._auto_drive.value = 1
                    self._line_event.value = 0
                    self._state = self._S22_ADVANCE_TO_CP3
                    self._stop_continuous.value = 0

            elif state == self._S22_ADVANCE_TO_CP3:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Encoder Displacement Calculations
                displacement = (
                    (self._r / 2)
                    * (
                        self._actual_port_pos.value - self._port_pos_start
                        + self._actual_starboard_pos.value - self._starboard_pos_start
                    )
                )

                #................................................
                # Heading Measurements
                yaw_relative = (self._heading_start - self._imu.euler()[0] + pi) % (2 * pi) - pi
                heading_error = -yaw_relative

                #................................................
                # Check Stop and CP3 Arrival Conditions
                if (
                    self._stop_continuous.value == 1
                    or self._auto_drive.value != 1
                    or self._steering_mode.value != 5
                    or elapsed >= self._max_cp3_time
                    or abs(heading_error) > 35 * pi / 180
                ):
                    self._state = self._S12_FAULT
                elif displacement >= self._cp3_distance:
                    self._state = self._S23_SETTLE_AT_CP3
                else:
                    base = self._cp3_velocity

                    #................................................
                    # Heading Controller
                    correction = max(-base, min(base, self._cp3_k_p * heading_error))
                    self._desired_vel_port.value = base - correction
                    self._desired_vel_starboard.value = base + correction

            elif state == self._S23_SETTLE_AT_CP3:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Settle and Enable CP3 Turn
                if elapsed >= self._settling_time:
                    self._steering_mode.value = 5
                    self._auto_drive.value = 1
                    self._turn_settling_start = None
                    self._state = self._S24_TURN_AT_CP3
                    self._stop_continuous.value = 0

            elif state == self._S24_TURN_AT_CP3:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Heading Measurements
                yaw_relative = (self._heading_start - self._imu.euler()[0] + pi) % (2 * pi) - pi
                heading_error = (-pi / 2 - yaw_relative + pi) % (2 * pi) - pi

                #................................................
                # Check Stop and Turn Completion Conditions
                if (
                    self._stop_continuous.value == 1
                    or self._auto_drive.value != 1
                    or self._steering_mode.value != 5
                    or elapsed >= self._max_cp3_time
                ):
                    self._state = self._S12_FAULT
                elif abs(heading_error) <= self._cp3_turn_tolerance:
                    self._desired_vel_port.value = 0
                    self._desired_vel_starboard.value = 0
                    if self._turn_settling_start is None:
                        self._turn_settling_start = ticks_ms()
                    elif ticks_diff(ticks_ms(), self._turn_settling_start) >= self._cp3_turn_settling:
                        self._state = self._S25_SETTLE_AFTER_CP3
                else:
                    self._turn_settling_start = None

                    #................................................
                    # Heading Controller
                    limit = self._cp3_max_turn_velocity
                    correction = max(-limit, min(limit, self._cp3_k_p * heading_error))
                    self._desired_vel_port.value = -correction
                    self._desired_vel_starboard.value = correction

            elif state == self._S25_SETTLE_AFTER_CP3:
                elapsed = ticks_diff(ticks_ms(), self._start_time)

                #................................................
                # Measure Heading After Settling
                if elapsed >= self._settling_time:
                    yaw_relative = (
                        ((self._heading_start - self._imu.euler()[0] + pi) % (2 * pi))
                        - pi
                    )

                #................................................
                # Verify Turn and Restore Line Following
                if elapsed >= self._settling_time:
                    if abs((-pi / 2 - yaw_relative + pi) % (2 * pi) - pi) > 5 * pi / 180:
                        self._state = self._S12_FAULT
                    else:
                        self._heading_start = self._imu.euler()[0]
                        self._line_event.value = 0
                        self._end_check.value = 0
                        self._steering_mode.value = 1
                        self._line_following.value = 1
                        self._stop_continuous.value = 0
                        self._state = self._S10_APPROACH_LOOP

            #------------------------------------------------
            # State Transition Timing and Encoder References
            if self._state != state:
                self._start_time = ticks_ms()
                if self._state in (
                    self._S2_FOLLOW_INITIAL_LINE,
                    self._S4_APPROACH_GARAGE,
                    self._S21_SETTLE_AFTER_CUP,
                    self._S10_APPROACH_LOOP,
                    self._S14_SPATH,
                    self._S15_CENTER_CP7,
                    self._S17_REVERSE_STRAIGHT,
                    self._S18_REVERSE_ARC,
                    self._S19_REVERSE_FINISH,
                ):
                    self._port_pos_start = self._actual_port_pos.value
                    self._starboard_pos_start = self._actual_starboard_pos.value

            #------------------------------------------------
            # Shared Safety Stop and Task Flag Reset
            if (
                self._state in (self._S20_FINISHED, self._S12_FAULT)
                or (
                    self._state != state
                    and self._state in (
                        self._S5_STOP_AT_GARAGE,
                        self._S8_STOP_AT_CUP,
                        self._S11_SETTLE_LOOP,
                        self._S15_CENTER_CP7,
                        self._S16_SETTLE_REVERSE,
                        self._S21_SETTLE_AFTER_CUP,
                        self._S23_SETTLE_AT_CP3,
                        self._S25_SETTLE_AFTER_CP3,
                    )
                )
            ):
                self._stop_continuous.value = 1
                self._line_following.value = 0
                self._line_ready.value = 0
                self._end_check.value = 0
                self._steering_mode.value = 0
                self._auto_drive.value = 0
                self._desired_vel_port.value = 0
                self._desired_vel_starboard.value = 0
                if self._state in (self._S20_FINISHED, self._S12_FAULT):
                    self._change_lane.value = 0
                    self._garage_start.value = 0
                    self._cup_start.value = 0
                    self._loop_start.value = 0

            #------------------------------------------------
            yield self._state
