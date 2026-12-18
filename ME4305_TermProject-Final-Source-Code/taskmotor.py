# There are 3 states: Initialize, Collect, and Wait for trigger
# Initialize starts the entire sequence
# Collect is how the data is being recorded and also where the closedloop controller class is called
# Wait for trigger is where the program goes after initialization and between trial runs when it's waiting for user input telling it to run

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

from time import sleep_ms, ticks_us, ticks_diff, ticks_ms

class TaskMotor:

    def __init__(self, encoder, motor, effort, closedloop, print_flag, data_count, data_count_continuous, collect_array_continous, rows, COLUMNS, V_sat,
                 K_p: float, K_i: float, desired_vel: float, actual_vel: float, V_MAX: float, V_MIN: float,PERIOD: float, line_following, stop_continuous,
                 line_ready, line_centroid, change_lane, observer, USE_OBSERVER, actual_pos, cup_start, garage_start, auto_drive):

        #.................................................
        # Controller Attributes
        self._closedloop = closedloop
        self._observer = observer
        self._USE_OBSERVER = USE_OBSERVER
        self._K_p = K_p        
        self._K_i = K_i
        self._V_MAX = V_MAX   # [V]
        self._V_MIN = V_MIN   # [V]
        self._V_sat = V_sat   # [V]

        #.................................................
        # Motor Attributes
        self._motor = motor
        self._effort = effort
        self._desired_vel = desired_vel
        self._actual_vel = actual_vel
        self._encoder = encoder

        #.................................................
        # Line Following Attributes
        self._line_following = line_following
        self._line_ready = line_ready
        self._line_centroid = line_centroid

        #.................................................
        # Lane Change/Cup/Garage Attributes
        self._change_lane = change_lane
        self._actual_pos = actual_pos
        self._cup_start = cup_start
        self._garage_start = garage_start
        self._auto_drive = auto_drive

        #.................................................
        # Data Collection Attributes
        self._print_flag = print_flag                    
        self._data_count = data_count
        self._collect_array_continuous = collect_array_continous
        self._rows = rows
        self._COLUMNS = COLUMNS
        self._data_count_continuous = data_count_continuous

        #.................................................
        # General Attributes
        self._PERIOD = PERIOD  # [ms]
        self._stop_continuous = stop_continuous

        #.................................................
        # Identify states with their values
        self._S0_init = 0
        self._S2_wait = 2
        self._S3_continuous_control = 3

        # Start in State 0 (init)
        self._state = self._S0_init      

        # Add a task label
        # This is a label for the task to distinguish its print statements
        #self._task_label = task_label

    def run(self):

        # When run() is called, it should go through init and then collect and then print and then return to the collect state and repeat for all the trial values 
        #   until the sweep is done, and then it should go to the idle state and stay there
        while True:
            #------------------------------------------------

            # State 0 (Init)
            if self._state == self._S0_init:

                # If only testing one effort at a time can now make effort_count_max = 1
                self._effort_count_max = 1  
                # start the count for going through the efforts at zero                                 
                self._effort_count = 0                                       

                # Set on to 1 so that State 1 (Collect) knows to start timing for a new trial
                self._on = 1                                           

                # Zero the encoder position so wherever it currently is positioned at starts as the datum
                self._encoder.zero()

                # Initialize shared encoder measurements
                self._actual_pos.value = 0.0
                self._actual_vel.value = 0.0

                # Turn off the motor before each trial is run
                self._motor.disable()  

                #/// These below might be redundant with whats under on=1 in Collect
                # Set the motor effort for the trial but don't enable() the motor yet
                self._motor.set_effort(self._effort.value)
                # Set the command
                self._command = self._effort.value
                # Set time to be equal to zero before each effort iteration happens so that each of their time values start from zero
                self._time = 0
                #///

                # Change state to State 2 (Wait for trigger)
                self._state = self._S2_wait

            # 
            # #------------------------------------------------

            # # State 2 Wait
            # elif self._state == self._S2_wait:

            #     if self._stop_continuous.value == 0 and (
            #         (self._line_following.value == 1 and
            #         self._line_ready.value == 1)
            #         or self._change_lane.value == 1
            #         or self._cup_start.value == 1
            #         or self._garage_start.value == 1
            #     ):

            #         self._on = 1
            #         self._encoder.zero()

            #         # Synchronize shared measurements
            #         self._actual_pos.value = 0.0
            #         self._actual_vel.value = 0.0

            #         self._state = self._S3_continuous_control

            # #------------------------------------------------

            #------------------------------------------------
            # State 2 Wait

            elif self._state == self._S2_wait:

                #.................................................
                # Update Encoder Measurements

                self._encoder.update()

                # Actual angular position [rad]
                self._actual_pos.value = (
                    self._encoder.get_position()
                )

                # Actual angular velocity [rad/s]
                self._actual_vel.value = (
                    self._encoder.get_velocity()
                )

                #.................................................
                # Check for Task Activation

                if self._stop_continuous.value == 0 and (
                    (self._line_following.value == 1 and
                     self._line_ready.value == 1)
                    or self._change_lane.value == 1
                    or self._cup_start.value == 1
                    or self._garage_start.value == 1
                    or self._auto_drive.value == 1
                ):

                    # Initialize continuous control
                    self._on = 1

                    # Transition to State 3
                    self._state = self._S3_continuous_control

            #------------------------------------------------

            # State 3 Line Following
            elif self._state == self._S3_continuous_control:

                if self._stop_continuous.value == 1:

                    # Disable the motor
                    self._motor.disable()

                    # Reset motor velocity command
                    self._desired_vel.value = 0

                    # Reset motor command variables
                    self._effort.value = 0
                    self._motor.set_effort(0)
                    self._V_sat.value = 0
                    self._command = 0
                    self._motor_supply_voltage = 0

                    # Reset the PI controller
                    self._closedloop.reset()

                    # Signal that data collection has finished
                    self._print_flag.value = 1

                    # Return to wait state
                    self._state = self._S2_wait

                #................................................
                # Start of a new trial
                elif self._on == 1:

                    # Make sure motor is off before starting
                    self._motor.disable()

                    # Set new effort value
                    self._effort.value = 0
                    self._motor.set_effort(self._effort.value)
                    # Set new command value
                    self._command = self._effort.value
                    # Set new motor supply voltage value
                    self._motor_supply_voltage = 0

                    # Reset the controller so that the accumulated error from previous trials doesn't carry over
                    self._closedloop.reset()

                    # Update encoder measurements
                    self._encoder.update()

                    # Publish initial encoder measurements
                    self._actual_pos.value = self._encoder.get_position()
                    self._actual_vel.value = self._encoder.get_velocity()

                    # Reset the observer for a new independent run
                    if self._USE_OBSERVER:
                        self._observer.reset(self._actual_pos.value)

                    # Reset shared voltage command
                    self._V_sat.value = 0

                    # Reset trial time
                    self._time = 0

                    # VERY IMPORTANT
                    self._data_count_continuous.value = 0
                    # This is so that the data count is something that doesn't have a limit for this type of test and can still be used with all the rest of
                    # our code to print and store data

                    # Raise the flag to signal the on = 0 section to start timing the trials
                    self._start_timing_flag = True
                    # Turn motor on
                    self._motor.enable()
                    # _on = 0 means motor is running and normal data collection has begun
                    self._on = 0
                #................................................ 

                #................................................
                # Motor is enabled - run and collect one point each time cotask schedules this task
                elif self._on == 0:

                    #................................................
                    if self._start_timing_flag == True:
                        # Start timing the trial for this line following trial
                        self._trial_start = ticks_ms()
                        # Lower the start timing flag
                        self._start_timing_flag = False
                    #................................................

                    #................................................
                    # Update every time before you get encoder position and velocity
                    self._encoder.update()
                    # Time since motor was enabled
                    self._time = ticks_diff(ticks_ms(), self._trial_start)
                    # Get encoder data
                    self._encoder_position = self._encoder.get_position()
                    self._motor_velocity = self._encoder.get_velocity()

                    # Get the current estimated observer states
                    # self._observer_velocity = self._observer.get_velocity()
                    # self._observer_position = self._observer.get_position()
                    # self._observer_disturbance = self._observer.get_disturbance()

                    if self._USE_OBSERVER:
                        self._observer_velocity = self._observer.get_velocity()

                    if self._data_count_continuous.value < self._rows:

                        # Store one row of data points
                        # COLUMNS is the amount of columns, and this offsets the index so every command starts at 0 +1 +2 +3 +4, 5 +1=6 +1=7 +1=8 +1=9, 10 +1=11, etc.
                        index = (self._data_count_continuous.value) * self._COLUMNS      
                        self._collect_array_continuous.value[index] = self._command
                        self._collect_array_continuous.value[index + 1] = self._motor_supply_voltage
                        self._collect_array_continuous.value[index + 2] = self._time
                        self._collect_array_continuous.value[index + 3] = self._encoder_position
                        self._collect_array_continuous.value[index + 4] = self._motor_velocity
                        self._collect_array_continuous.value[index + 5] = self._desired_vel.value
                        self._collect_array_continuous.value[index + 6] = (self._line_centroid.value
                                                                if self._line_centroid.value is not None
                                                                else float("nan"))
                        # self._collect_array_continuous.value[index + 7] = self._observer_velocity
                        # self._collect_array_continuous.value[index + 8] = self._observer_position
                        # self._collect_array_continuous.value[index + 9] = self._observer_disturbance

                        # Increment data count
                        self._data_count_continuous.value += 1

                    #................................................
                    # Publish actual encoder measurements

                    # Actual angular velocity [rad/s]
                    self._actual_vel.value = self._motor_velocity

                    # Actual angular position [rad]
                    self._actual_pos.value = self._encoder_position

                    #................................................
                    # Discrete PI Motor Controller

                    # Convert continuous integral gain to discrete gain
                    K_i_discrete = self._K_i.value * (self._PERIOD / 1000.0)

                    # Select the velocity feedback source
                    if self._USE_OBSERVER:
                        feedback_velocity = self._observer_velocity

                    else:
                        feedback_velocity = self._motor_velocity

                    # Calculate the saturated PI voltage command
                    self._V_sat.value = self._closedloop.update(
                        self._desired_vel.value,
                        feedback_velocity,
                        self._K_p.value,
                        K_i_discrete,
                        self._V_MAX,
                        self._V_MIN
                    )

                    # Convert saturated voltage to requested duty cycle
                    duty_requested = (100.0 / 7.2) * self._V_sat.value

                    # Apply motor effort and retrieve the saturated duty cycle
                    self._effort.value = self._motor.set_effort(duty_requested)

                    # Record the final duty cycle command
                    self._command = self._effort.value

                    # Reconstruct the effective motor voltage
                    self._observer_voltage = (self._command / 100.0) * 7.2
                    self._motor_supply_voltage = self._observer_voltage

                    # Predict the observer states for the next sample
                    if self._USE_OBSERVER:
                        self._observer.update(
                        self._observer_voltage,
                        self._encoder_position)

                    #................................................
                    
            #------------------------------------------------

            # Yield the value of the next state to run
            yield self._state