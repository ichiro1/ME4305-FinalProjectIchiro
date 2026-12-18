# There are 3 states: Initialize, Collect, and Wait for trigger
# Initialize starts the entire sequence
# Collect is how the data is being recorded and also where the closedloop controller class is called
# Wait for trigger is where the program goes after initialization and between trial runs when it's waiting for user input telling it to run

from time import sleep_ms, ticks_us, ticks_diff, ticks_ms

class TaskMotor:

    def __init__(self, encoder, motor, effort, closedloop, collect_flag, print_flag, data_count, data_count_continuous, collect_array, rows, COLUMNS, V_sat, 
                 K_p: float, K_i: float, desired_vel: float, actual_vel: float, V_MAX: float, V_MIN: float, PERIOD: float, line_following, stop_continuous, line_ready):

        # K_p: float, K_i: float, desired_vel: float, actual_vel: float, V_MAX: float, V_MIN: float, period: float

        # Attributes
        self._encoder = encoder
        self._motor = motor
        self._effort = effort
        self._closedloop = closedloop

        self._collect_flag = collect_flag                # This tells taskmotor to run its test
        self._print_flag = print_flag                    # This is set by taskmotor and tells taskuser that it's done with its collecting and taskuser can now print
        self._data_count = data_count
        self._collect_array = collect_array              # this is the array data points are stored serially in
        self._rows = rows
        self._COLUMNS = COLUMNS
        # Attributes that mainly interact with the controller
        #/// I don't think V_sat needs to be an attribute but we can figure this out next lab. No, I actually think it does
        self._V_sat = V_sat    
        #///           
        self._K_p = K_p        
        self._K_i = K_i
        self._desired_vel = desired_vel
        self._actual_vel = actual_vel
        self._V_MAX = V_MAX                 # V
        self._V_MIN = V_MIN                 # V
        self._PERIOD = PERIOD               # ms (this is the period that the tasks run at and then this can be used instead of delta t from 
                                            # the photo on 10/12 at 6:27pm)

        #///
        # Both attributes
        self._line_following = line_following
        self._data_count_continuous = data_count_continuous
        #self._COLUMNS_LINE = COLUMNS_LINE
        # ^^ getting rid of COLUMNS_LINE, look at note in main underneath it in there
        self._stop_continuous = stop_continuous
        #///

        self._line_ready = line_ready

        # Identify states with their values
        self._S0_init = 0
        self._S1_collect = 1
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
                self._effort_count_max = 1                                   # Only running one trial per time
                self._effort_count = 0                                       # start the count for going through the efforts at zero

                # Set on to 1 so that State 1 (Collect) knows to start timing for a new trial
                self._on = 1                                           

                # Zero the encoder position so wherever it currently is positioned at starts as the datum
                self._encoder.zero()
                # Turn off the motor before each trial is run
                self._motor.disable()                                                # Make sure the motor is disabled to start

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
        
            #------------------------------------------------

            #State 1 - Collect
            elif self._state == 1:
                #................................................
                # Start of a new effort trial
                if self._on == 1:

                    # Make sure motor is off before starting
                    self._motor.disable()

                    #/// Should be setting all of these to zero so it starts with zero duty cycle (command) or motor supply voltage
                    # # Set new effort value
                    # self._motor.set_effort(self._effort.value)
                    # # Set new command value
                    # self._command = self._effort.value
                    # # Set new motor supply voltage value
                    # self._motor_supply_voltage = self._V_sat.value
                    # Set new effort value
                    self._effort.value = 0
                    self._motor.set_effort(self._effort.value)
                    # Set new command value
                    self._command = self._effort.value
                    # Set new motor supply voltage value
                    self._motor_supply_voltage = 0
                    #///

                    # Reset the controller so that the accumulated error from previous trials doesn't carry over
                    self._closedloop.reset()

                    # Reset trial time
                    self._time = 0

                    # Start the 1 second settling timer
                    self._settle_start = ticks_ms()

                    # _on = 2 means we are waiting for the motor to settle before beginning the trial
                    self._on = 2

                    #///
                    # # Start timing the rest of the effort trials
                    # self._trial_start = ticks_ms()
                    # # Turn motor on
                    # self._motor.enable()
                    # # _on = 0 means motor is running and normal data collection has begun
                    # self._on = 0
                    #///
                #................................................

                #................................................
                # Waiting 1 second before starting motor
                elif self._on == 2:

                    # Check whether 1 second has passed
                    if ticks_diff(ticks_ms(), self._settle_start) >= 1000:

                        # Raise the flag to signal the on = 0 section to start timing the trials
                        self._start_timing_flag = True
                        # self._trial_start = ticks_ms()
                        # Turn motor on
                        self._motor.enable()
                        # _on = 0 means motor is running and normal data collection has begun
                        self._on = 0
                #................................................

                #................................................
                # Motor is enabled - collect one point each time cotask schedules this task
                elif self._on == 0:

                    #................................................
                    if self._start_timing_flag == True:
                        # Start timing the trial for this desired velocity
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
                    
                    # Store one row of data points
                    index = (self._rows - self._data_count.value) * self._COLUMNS       # 5 is the amount of columns, and this offsets the index so every command starts at 0 +1 +2 +3 +4, 5 +1=6 +1=7 +1=8 +1=9, 10 +1=11, etc.
                    self._collect_array.value[index] = self._command
                    self._collect_array.value[index + 1] = self._motor_supply_voltage
                    self._collect_array.value[index + 2] = self._time
                    self._collect_array.value[index + 3] = self._encoder_position
                    self._collect_array.value[index + 4] = self._motor_velocity
                    self._collect_array.value[index + 5] = self._desired_vel.value

                    # One less data point remaining
                    self._data_count.value -= 1

                    # Return actual velocity
                    self._actual_vel.value = self._motor_velocity
                    #................................................

                    #................................................
                    # Run the controller

                    # Run the compare on the controller
                    self._closedloop.compare(self._desired_vel.value, self._actual_vel.value)              # This returns the error within the closedloop class

                    # Run the proportional part of the compare                    
                    self._closedloop.proportional_control(self._K_p.value)                  # This returns the proportional called voltage (self._a_p) within the closedloop class
                    # Run the integral part of the compare                    
                    self._closedloop.integral_control(self._K_i.value, self._V_MAX, self._V_MIN, self._PERIOD)                      # This returns the integral called voltage (self._a_i) within the closedloop class
                    
                    # Sum the individual output of each PID control and check for saturation
                    self._V_sat.value = self._closedloop.sum_PID_output(self._V_MAX, self._V_MIN)

                    # Voltage to duty cycle conversion
                    self._effort.value = (100/7.2)*self._V_sat.value

                    # Set new effort value
                    self._motor.set_effort(self._effort.value)
                    # Set new command value
                    self._command = self._effort.value
                    # Set new motor supply voltage value
                    self._motor_supply_voltage = self._V_sat.value
                    #................................................

                    # Check whether current effort trial is finished
                    if self._data_count.value == 0:
                    #if self._
                        # /// ^^^ Maybe change that to if desired_vel == actual_vel +/- something then its done

                        # Stop motor
                        self._motor.disable()
                        # Move to next effort value
                        self._effort_count += 1
                        # Set up next trial
                        # Set the collect flag low so it doesn't start again unless called
                        self._collect_flag.value = 0
                        # Set the print flag high to tell taskuser its done collecting data and to go to the print state
                        self._print_flag.value = 1
                        # Move to wait state
                        self._state = self._S2_wait
                #................................................

            #------------------------------------------------

            # State 2 Wait
            elif self._state == self._S2_wait:

                if self._collect_flag.value == 1:
                    # Just make sure that data_count is set to the right amount
                    self._data_count.value = self._rows
                    # Set up next trial
                    self._on = 1
                    self._effort_count = 0      # reset the effort count to start again from the top of the list (in this case its just one value right now)
                    # Zero the encoder so that the position values all start from 0
                    self._encoder.zero()
                    # Change the state
                    self._state = self._S1_collect

                elif (self._line_following.value == 1 and self._line_ready.value == 1 and self._stop_continuous.value == 0):
                    self._on = 1
                    self._state = self._S3_continuous_control


            #------------------------------------------------

            # State 3 Line Following
            elif self._state == self._S3_continuous_control:

                if self._stop_continuous.value == 1:
                    self._motor.disable()
                    # Set the collect flag low so it doesn't start again unless called
                    self._collect_flag.value = 0
                    # Set the print flag high to tell taskuser its done collecting data and to go to the print state
                    self._print_flag.value = 1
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

                    if self._data_count_continuous.value < self._rows:

                        # Store one row of data points
                        index = (self._data_count_continuous.value) * self._COLUMNS      # COLUMNS is the amount of columns, and this offsets the index so every command starts at 0 +1 +2 +3 +4, 5 +1=6 +1=7 +1=8 +1=9, 10 +1=11, etc.
                        self._collect_array.value[index] = self._command
                        self._collect_array.value[index + 1] = self._motor_supply_voltage
                        self._collect_array.value[index + 2] = self._time
                        self._collect_array.value[index + 3] = self._encoder_position
                        self._collect_array.value[index + 4] = self._motor_velocity
                        self._collect_array.value[index + 5] = self._desired_vel.value

                        # Increment data count
                        self._data_count_continuous.value += 1

                    # Return actual velocity
                    self._actual_vel.value = self._motor_velocity
                    #................................................

                    #................................................
                    # Run the controller

                    # Run the compare on the controller
                    self._closedloop.compare(self._desired_vel.value, self._actual_vel.value)              # This returns the error within the closedloop class

                    # Run the proportional part of the compare                    
                    self._closedloop.proportional_control(self._K_p.value)                  # This returns the proportional called voltage (self._a_p) within the closedloop class
                    # Run the integral part of the compare                    
                    self._closedloop.integral_control(self._K_i.value, self._V_MAX, self._V_MIN, self._PERIOD)                      # This returns the integral called voltage (self._a_i) within the closedloop class
                    
                    # Sum the individual output of each PID control and check for saturation
                    self._V_sat.value = self._closedloop.sum_PID_output(self._V_MAX, self._V_MIN)

                    # Voltage to duty cycle conversion
                    self._effort.value = (100/7.2)*self._V_sat.value

                    # Set new effort value
                    self._motor.set_effort(self._effort.value)
                    # Set new command value
                    self._command = self._effort.value
                    # Set new motor supply voltage value
                    self._motor_supply_voltage = self._V_sat.value
                    #................................................

                    # # Check whether current line following trial is finished
                    # if self._stop_line_following == 1:
                    # #if self._
                    #     # /// ^^^ Maybe change that to if desired_vel == actual_vel +/- something then its done

                    #     # Stop motor
                    #     self._motor.disable()
                    #     # Set up next trial
                    #     # Set the collect flag low so it doesn't start again unless called
                    #     self._collect_flag.value = 0
                    #     # Set the line following flag low
                    #     self._line_following.value = 0
                    #     # Set the print flag high to tell taskuser its done collecting data and to go to the print state
                    #     self._print_flag.value = 1
                    #     # Move to wait state
                    #     self._state = self._S2_wait
                #................................................
            

            #------------------------------------------------

            # Yield the value of the next state to run
            yield self._state