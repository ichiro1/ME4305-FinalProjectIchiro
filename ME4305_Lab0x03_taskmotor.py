# There are 4 states: Initialize, Collect, Print, and Idle
# Initialize starts the entire sequence
# Collect is how the data is being recorded
# Print is how we print it and use it for post processing
# Idle is where it goes once the sweep of all the trials is done

from time import sleep_ms, ticks_us, ticks_diff, ticks_ms

# The labels all say port, but it should work the same for starboard too. I'll go back and change everything later when that is more important or becomes and issue

class TaskMotor:

    def __init__(self, encoder, motor, effort_trials, collect_flag, print_flag, data_count, collect_array, rows):

        # Attributes
        self._encoder = encoder
        self._motor = motor
        self._effort_trials = effort_trials

        self._collect_flag = collect_flag                # This tells taskmotor to run its test
        self._print_flag = print_flag                    # This is set by taskmotor and tells taskuser that it's done with its collecting and taskuser can now print
        self._data_count = data_count
        self._collect_array = collect_array                        # not sure about this one and might have to get changed later
        self._rows = rows

        # Identify states with their values
        self._S0_init = 0
        self._S1_collect = 1
        self._S2_wait = 2
        self._S3_idle = 3

        # Start in State 0 (init)
        self._state = self._S0_init      

        # Add a state count
        # This is a counter variable used to track runs through
        self._count = 0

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
                # Attributes it will need to use

                # Effort Count Iterations
                self._effort_count_max = len(self._effort_trials)            # Determines how many total iterations will need to be run to go through all the effort values
                                                                             #   in the list
                self._effort_count = 0                                       # start the count for going through the efforts at zero

                self._on = 1                                                 # Set to 1 to start collecting for a new effort trial

                # Zero the encoder position so wherever it currently is positioned at starts as the datum
                self._encoder.zero()

                # Change state to State 1 (Collect)
                self._state = self._S2_wait

                # Turn off the motor before each trial is run
                self._motor.disable()                                                # Make sure the motor is disabled to start
                # Set the motor effort for the trial but don't enable() the motor yet
                self._motor.set_effort(self._effort_trials[self._effort_count])      # self._effort_count will be incremented as it goes through, and this will
                                                                                          #   be how the effort is changed
                # Set the command
                self._command = self._effort_trials[self._effort_count]                   # this is the current command effort
                # Set time to be equal to zero before each effort iteration happens so that each of their time values start from zero
                self._time = 0
        
            #------------------------------------------------

            #State 1 - Collect
            elif self._state == 1:
                #................................................
                # Start of a new effort trial
                if self._on == 1:

                    # Make sure motor is off before starting
                    self._motor.disable()
                    # Set effort for current trial
                    self._command = self._effort_trials[self._effort_count]
                    self._motor.set_effort(self._command)
                    # Calculate motor supply voltage
                    self._battery_sum_voltages = 7.992
                    self._motor_supply_voltage = (self._command / 100) * self._battery_sum_voltages

                    # Reset trial time
                    self._time = 0

                    # Start the 1 second settling timer
                    self._settle_start = ticks_ms()

                    # _on = 2 means we are waiting for the motor to settle before beginning the trial
                    self._on = 2
                #................................................

                #................................................
                # Waiting 1 second before starting motor
                elif self._on == 2:

                    # Check whether 1 second has passed
                    if ticks_diff(ticks_ms(), self._settle_start) >= 1000:

                        # Update encoder before taking first reading
                        self._encoder.update()
                        # First data point
                        self._encoder_position = self._encoder.get_position()
                        self._motor_velocity = self._encoder.get_velocity()
                        # First point occurs at t = 0
                        self._time = 0
                        
                        # Save the first data point
                        # This sets the index variable based off the current data_count and total rows
                        index = (self._rows - self._data_count.value) * 5       # 5 is the amount of columns, and this offsets the index so every command starts at 0 +1 +2 +3 +4, 5 +1=6 +1=7 +1=8 +1=9, 10 +1=11, etc.
                        self._collect_array.value[index] = self._command
                        self._collect_array.value[index + 1] = self._motor_supply_voltage
                        self._collect_array.value[index + 2] = self._time
                        self._collect_array.value[index + 3] = self._encoder_position
                        self._collect_array.value[index + 4] = self._motor_velocity

                        # One data point has now been collected
                        self._data_count.value -= 1
                        # Start timing the rest of the effort trials
                        self._trial_start = ticks_ms()
                        # Turn motor on
                        self._motor.enable()
                        # _on = 0 means motor is running and normal data collection has begun
                        self._on = 0
                #................................................

                #................................................
                # Motor is running - collect one point each time cotask schedules this task
                elif self._on == 0:
                    
                    # Update every time before you get encoder position and velocity
                    self._encoder.update()
                    # Time since motor was enabled
                    self._time = ticks_diff(ticks_ms(), self._trial_start)
                    # Get encoder data
                    self._encoder_position = self._encoder.get_position()
                    self._motor_velocity = self._encoder.get_velocity()

                    # Store one row of data points
                    index = (self._rows - self._data_count.value) * 5       # 5 is the amount of columns, and this offsets the index so every command starts at 0 +1 +2 +3 +4, 5 +1=6 +1=7 +1=8 +1=9, 10 +1=11, etc.
                    self._collect_array.value[index] = self._command
                    self._collect_array.value[index + 1] = self._motor_supply_voltage
                    self._collect_array.value[index + 2] = self._time
                    self._collect_array.value[index + 3] = self._encoder_position
                    self._collect_array.value[index + 4] = self._motor_velocity

                    # One less data point remaining
                    self._data_count.value -= 1

                    # Check whether current effort trial is finished
                    if self._data_count.value == 0:

                        # Stop motor
                        self._motor.disable()
                        # Move to next effort value
                        self._effort_count += 1
                        # Set up next trial
                        # /// moved self._on = 1 to state 2 if collect flag gets set high
                        #self._on = 1
                        # ///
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

                # Check is sweep is done
                # if self._effort_count == self._effort_count_max and self._collect_flag.value == 0:
                #     self._state = self._S3_idle                    # if all the trials have been run and the sweep is finished, then go to the idle state

                # elif self._collect_flag.value == 1:
                if self._collect_flag.value == 1:
                    # Just make sure that data_count is set to the right amount
                    self._data_count.value = self._rows
                    # Set up next trial
                    self._on = 1
                    self._effort_count = 0      # reset the effort count to start again from the top of the list (in this case its just one value right now)
                    # Change the state
                    self._state = self._S1_collect

            #------------------------------------------------

            # State 3 Idle
            elif self._state == self._S3_idle:
                self._motor.disable()             # turn motor off because sweep is done

            #------------------------------------------------

            # Yield the value of the next state to run
            yield self._state