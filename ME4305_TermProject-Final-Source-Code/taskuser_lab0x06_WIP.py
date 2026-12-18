# There are 11 states: Initialize, Wait for user input, Print help menu, Port motor step response, Starboard motor step response, 
# Print data to PuTTY, Exit program, Wait for duty cycle entry, Print gain menu, Set K_p or K_i, and Both motors
# 0 Initialize starts the entire sequence
# 1 Wait for user input waits for a character typed by the user to be read from the REPL
# 2 Print help menu prints the help menu line by line
# 3 Port motor step response triggers the step response sequence on the port motor and recieves the results
# 4 Starboard motor step response triggers the step response sequence on the starboard motor and recieves the results
# 5 Print data to PuTTY prints the recieved data to the PuTTY terminal line by line
# 6 Exit program raises a KeyboardInterrupt that gets seen in main and then goes into clean up and turn everything off mode
# 7 Wait for user to input the duty cycle
# 8 Print gain menu prints the gain menu line by line and then waits for the user to select proportional or integral
# 9 Set K_p or K_i waits for the user to input the K_p or K_i depending on if proportional or integral was selected in state 8
# 10 Both motors runs the desired velocity on both motors at the same time

class TaskUser:

    # define the recipe
    def __init__(self, collect_flag_port, collect_flag_starboard, print_flag_port, print_flag_starboard, print_flag_both, collect_array_port, 
                 collect_array_starboard, rows_port, rows_starboard, ser_VCP, desired_vel_port, desired_vel_starboard, K_i_starboard, K_p_starboard,
                 K_i_port, K_p_port, K_line_p, PERIOD_PORT, PERIOD_STARBOARD, PERIOD_TASKUSER, RUNTIME, COLUMNS, line_following):

        # Attributes
        self._collect_flag_port = collect_flag_port                # This tells port_task_mot to run its test
        self._collect_flag_starboard = collect_flag_starboard      # This tells starboard_task_mot to run its test
        self._print_flag_port = print_flag_port
        self._print_flag_starboard = print_flag_starboard
        self._collect_array_port = collect_array_port
        self._collect_array_starboard = collect_array_starboard
        self._rows_port = rows_port
        self._rows_starboard = rows_starboard
        #self._collect_array = collect_array                        # not sure about this one and might have to get changed later
        self._ser_VCP = ser_VCP                                    # This is the serial port so that .ser can be used and read from

        #///
        # Both Attributes
        self._print_flag_both = print_flag_both
        self._line_following = line_following
        #///

        # Gain variables
        self._K_i_port = K_i_port
        self._K_p_port = K_p_port
        self._K_i_starboard = K_i_starboard
        self._K_p_starboard = K_p_starboard
        #///
        self._K_line_p = K_line_p
        #///

        # Period variables for the labels
        self._PERIOD_PORT = PERIOD_PORT
        self._PERIOD_STARBOARD = PERIOD_STARBOARD
        self._PERIOD_TASKUSER = PERIOD_TASKUSER

        # Duration/ Runtime variable for the labels
        self._RUNTIME = RUNTIME

        # Column constant that is set in main
        self._COLUMNS = COLUMNS

        # *Note changing these port and starboard efforts to port and starboard desired velocity
        self._desired_vel_port = desired_vel_port                        # This is the integer that will be storing the port desired velocity
        self._desired_vel_starboard = desired_vel_starboard                        # This is the integer that will be storing the starboard desired velocity

        # Identify States with their Values
        self._S0_init = 0
        self._S1_wait = 1
        self._S2_print_help_menu = 2
        self._S3_port_step_response = 3
        self._S4_starboard_step_response = 4
        self._S5_print_to_PuTTY = 5
        self._S6_exit = 6
        self._S7_desired_velocity = 7
        self._S8_print_gain_menu = 8
        self._S9_set_gain = 9
        self._S10_both_motors = 10

        # Start in state 0 (Init)
        self._state = self._S0_init

    def run(self):

        while True:     # this makes it a generator function with the yield at the end yeilding the state
            #------------------------------------------------

            # State 0 (Init)
            if self._state == self._S0_init:

                # Create the menu layout ahead of time to prevent heap churn
                # Use a tuple for the values because they are set and not planning to change
                # The first value is the state, the second is to set port flag, and the third is to set the starboard flag
                # Some keys have second and third values to be consistent dimensions with the others
                self._cmd_map = {
                    "h": (self._S2_print_help_menu, 0, 0),
                    "H": (self._S2_print_help_menu, 0, 0),
                    "p": (self._S3_port_step_response, 1, 0),
                    "P": (self._S3_port_step_response, 1, 0),
                    "s": (self._S4_starboard_step_response, 0, 1),
                    "S": (self._S4_starboard_step_response, 0, 1),
                    "e": (self._S6_exit, 0, 0),
                    "E": (self._S6_exit, 0, 0),
                    "d": (self._S7_desired_velocity, 0, 0),
                    "D": (self._S7_desired_velocity, 0, 0),
                    "k": (self._S8_print_gain_menu, 0, 0),
                    "K": (self._S8_print_gain_menu,0, 0),
                    "b": (self._S10_both_motors, 0, 0),
                    "B": (self._S10_both_motors, 0, 0)
                }

                # Create an echo digit dictionary
                # This echo map should be able to be used for all single digit entry (p and P are each used twice but within their own contexts so having each
                # here to echo out of this should be fine)
                self._echo_map = {
                    "h": ">: h",
                    "H": ">: H",
                    "p": ">: p",
                    "P": ">: P",
                    "s": ">: s",
                    "S": ">: S",
                    "e": ">: e",
                    "E": ">: E",
                    "d": ">: d",
                    "D": ">: D",
                    "k": ">: k",
                    "K": ">: K",
                    "i": ">: i",
                    "I": ">: I",
                    "b": ">: b",
                    "B": ">: B"
                }

                # Make the print help menu list
                self._help_list = ["+------------------------------------------------------------------------------+",
                                   "| ME 4305 Romi Closed-Loop Test Interface                                      |",
                                   "+-----+------------------------------------------------------------------------+",
                                   "| h/H | Print help menu                                                        |",
                                   "| d/D | Enter the desired velocity for the next closed-loop test               |",
                                   "| k/K | Go to gain menu to enter proportional or interal gain                  |",
                                   "| p/P | Collect and print a response from the port motor                       |",
                                   "| s/S | Collect and print a response from the starboard motor                  |",
                                   "| b/B | Run and print a response from both motors                              |",
                                   "| e/E | Exit the program safely                                                |",
                                   "+-----+------------------------------------------------------------------------+"
                                   ]

                # Make the print gain menu list
                self._gain_menu_list = ["Select p or P to enter proportional gain value      ",
                                        "Select i or I to enter integral gain value          ",
                                        "Select l or L to enter line following gain value    "]

                # Make the both menu list
                self._both_menu_list = ["Select l or L to go into line following mode        "]

                # Set the print help menu count to start at the first row
                self._help_count = 0

                # Set the print gain menu count to start at the first row
                self._gain_menu_count = 0

                # Set the both menu count to start at the first row
                self._both_menu_count = 0

                # Set the print index
                self._print_index = 0

                # Set the first print flags to 0
                self._first_print = 0

                # Set the User Input: flag
                self._user_input_printed = False

                # Set the desired velocity input print flag
                self._desired_vel_input_printed = False
                self._velocity_invalid = False

                # Gain entry variables
                self._selected_gain = None
                self._gain_input_printed = False
                self._gain_invalid = False

                # Header Print super boolean to break up the chunk of printing
                self._header_print = 0

                # Maybe need to make this a cross task variable, but will at least have to add it as an attribute for this class

                # A character buffer used to store incoming characters as they're
                # received by the command processor
                self._char_buf: list = []

                # A set used to quickly check if a character entered by the user is
                # a numerical digit.
                self._digits: set = set(map(str, range(10)))

                # A set used to quickly check if a character entered by the user is
                # a terminator (a carriage return or newline)
                self._term: set = {"\r", "\n"}

                # Change state to state 2
                self._state = self._S2_print_help_menu

            #------------------------------------------------

            # State 1 (Wait for user input)
            elif self._state == self._S1_wait:

                if not self._user_input_printed:
                    print("User input:")
                    self._user_input_printed = True

                # Check if at least one byte is pending
                if self._ser_VCP.any():

                    # Keeping self._char_in as self. and not just char_in, but need to just make sure that this doesn't interfere with changing it later when/if
                    # self._char_in is used in other states to record the input character

                    # Read the byte when ready and decode it into a single character string
                    self._char_in = self._ser_VCP.read(1).decode()

                    # Echo the digit to PuTTY
                    print(self._echo_map.get(self._char_in, f"Invalid character '{self._char_in}'. Press h for the help menu or input valid character:"))
                    # Look up the next state using .get() where the first argument is the key and the second argument is the 
                    # value to default to if the first argument isn't a valid key in the dictionary object .get() is the method for
                    # self._state = self._cmd_map.get(self._char_in, self._S1_wait)
                    # self._collect_flag_port = self._cmd_map.get(self._char_in, 0)
                    
                    self._get = self._cmd_map.get(self._char_in, (self._S1_wait, 0, 0))      # First value is the state, second value is what to set the port flag 
                                                                                             # to and the third is what to set the third flag to
                                                                                             # (self._S1_wait, 0, 0) says if self._char_in isn't a key, then make
                                                                                             # self._get a tuple thats (self._S1_wait, 0, 0)
                    self._state = self._get[0]
                    self._collect_flag_port.value = self._get[1]                             # this flag is then translated by main into taskmotor to be used as the
                                                                                             # the attribute collect_flag
                    self._collect_flag_starboard.value = self._get[2]                        # ^ same thing as above
                    self._user_input_printed = False

            #------------------------------------------------

            # State 2 (Print help menu)
            elif self._state == self._S2_print_help_menu:

                # Read and ignore any user input when not in State 1
                # Read the user input (removes it from the buffer) and then do nothing with it
                #self._ser_VCP.read(1)

                # Check to see if its done printing the help menu
                if self._help_count == len(self._help_list):
                    # Set the help count back to 0 so it can print again next time the user asks for it
                    self._help_count = 0
                    # Print the user input prompt 
                    #print("User Input:")     
                    # Change the state to state 1
                    self._state = self._S1_wait

                # Otherwise print the next row in the help menu
                else:
                    # Print one row of the help menu
                    print(self._help_list[self._help_count])
                    # Increment the help count to make it so the next row prints next time
                    self._help_count += 1 

            #------------------------------------------------

            # State 3 (Port motor step response)
            elif self._state == self._S3_port_step_response:

                # Read and ignore any user input when not in State 1
                # Read the user input (removes it from the buffer) and then do nothing with it
                #self._ser_VCP.read(1)

                # Wait for flag that port motor step response sequence is finished and then change state to printing state
                if self._print_flag_port.value == 1:
                    self._first_print = 1
                    self._state = self._S5_print_to_PuTTY
                else:
                    self._state = self._S3_port_step_response

            #------------------------------------------------

            # State 4 (Starboard motor step response)
            elif self._state == self._S4_starboard_step_response:

                # Read and ignore any user input when not in State 1
                # Read the user input (removes it from the buffer) and then do nothing with it
                #self._ser_VCP.read(1)
            
                # Wait for flag that starboard motor step response sequence is finished and then change state to printing state
                if self._print_flag_starboard.value == 1:
                    self._first_print = 1
                    self._state = self._S5_print_to_PuTTY
                else:
                    self._state = self._S4_starboard_step_response


            #------------------------------------------------

            # State 5 (Print to PuTTY)
            elif self._state == self._S5_print_to_PuTTY:

                # Read and ignore any user input when not in State 1
                # Read the user input (removes it from the buffer) and then do nothing with it
                #self._ser_VCP.read(1)

                #................................................
                # Check to see if need to print a header (the first print) and then setup for the correct motor
                if self._first_print == 1:

                    #................................................
                    if self._print_flag_port.value == 1:
                        # Set the active collect array to know which motor array the data is coming from
                        self._active_collect_array = self._collect_array_port.value
                        # Set the active rows
                        self._active_rows = self._rows_port
                        
                        if self._header_print == 0:
                        
                            # Descriptive Header for port motor
                            print("Motor: Port")
                            # Use K_i being zero or not to signal the PI closed loop to be P or PI
                            if self._K_i_port.value == 0:
                                print("Control Structure: P Closed Loop")
                            else:
                                print("Control Structure: PI Closed Loop")

                            self._header_print += 1

                        elif self._header_print == 1:
                        
                            print("Setpoint [rad/s]:", self._desired_vel_port.value)
                            print("K_p [V/(rad/s)]:", self._K_p_port.value)
                            print("K_i [V/rad]:", self._K_i_port.value)
                            self._header_print += 1

                        elif self._header_print == 2:

                            print(f"Motor Task Period [ms]: {self._PERIOD_PORT}")
                            print(f"User Task Period [ms]: {self._PERIOD_TASKUSER}")
                            print(f"Duration [ms]: {self._RUNTIME}")
                            self._header_print += 1

                        elif self._header_print == 3:

                            print("Battery Voltage Reference [V]: 7.2")
                            print("Voltage Limits [V]: -7.2 to 7.2")
                            print(f"Step Time [ms]: {self._PERIOD_PORT}")
                            self._header_print += 1

                        elif self._header_print == 4:

                            print()
                            #///


                            # //
                            # We might not need these anymore
                            # Header for Port Motor
                            # Print Motor Label
                            # print("Port Motor")
                            # print("Open-loop response:")
                            # #print("Command | Supply Voltage | Time | Position | Velocity")
                            # print("Command",
                            #         "Supply Voltage [V]",
                            #         "Time [ms]",
                            #         "Position [rad]",
                            #         "Velocity [rad/s]",
                            #         sep=","
                            #         )

                            print(
                            "Command [%]",
                            "Applied Voltage [V]",
                            "Time [ms]",
                            "Position [rad]",
                            "Velocity [rad/s]",
                            "Setpoint [rad/s]",
                            sep=","
                            )

                            # Lower the first print flag
                            self._first_print = 0
                            # Reset the header print flag
                            self._header_print = 0
                    #................................................
    
                    #................................................
                    # Check if starboard motor data is being printed
                    elif self._print_flag_starboard.value == 1:
                        # Set the active collect array to know which motor array the data is coming from
                        self._active_collect_array = self._collect_array_starboard.value
                        # Set the active rows
                        self._active_rows = self._rows_starboard

                        if self._header_print == 0:
                        
                            # Descriptive Header for starboard motor
                            print("Motor: Starboard")
                            # Use K_i being zero or not to signal the PI closed loop to be P or PI
                            if self._K_i_starboard.value == 0:
                                print("Control Structure: P Closed Loop")
                            else:
                                print("Control Structure: PI Closed Loop")
                            
                            self._header_print += 1

                        elif self._header_print == 1:
                        
                            print("Setpoint [rad/s]:", self._desired_vel_starboard.value)
                            print("K_p [V/(rad/s)]:", self._K_p_starboard.value)
                            print("K_i [V/rad]:", self._K_i_starboard.value)
                            self._header_print += 1

                        elif self._header_print == 2:

                            print(f"Motor Task Period [ms]: {self._PERIOD_STARBOARD}")
                            print(f"User Task Period [ms]: {self._PERIOD_TASKUSER}")
                            print(f"Duration [ms]: {self._RUNTIME}")
                            self._header_print += 1

                        elif self._header_print == 3:

                            print("Battery Voltage Reference [V]: 7.2")
                            print("Voltage Limits [V]: -7.2 to 7.2")
                            print(f"Step Time [ms]: {self._PERIOD_STARBOARD}")
                            self._header_print += 1

                        elif self._header_print == 4:
                        
                            print()

                            # //
                            # We might not need these anymore
                            # Header for Starboard Motor
                            # Print Motor Label
                            # print("Starboard Motor")
                            # print("Open-loop response:")
                            # print("Command",
                            #     "Supply Voltage [V]",
                            #     "Time [ms]",
                            #     "Position [rad]",
                            #     "Velocity [rad/s]",
                            #     sep=","
                            #     )

                            print(
                            "Command [%]",
                            "Applied Voltage [V]",
                            "Time [ms]",
                            "Position [rad]",
                            "Velocity [rad/s]",
                            "Setpoint [rad/s]",
                            sep=","
                            )

                            # Lower the first print flag
                            self._first_print = 0
                            # Reset the header print flag
                            self._header_print = 0
                    #................................................
                #................................................

                #................................................
                elif self._first_print == 0:

                    # This sets the index variable based off the current data_count
                    index = self._print_index * self._COLUMNS       # 6 is the amount of columns, and this offsets the index so every command starts at 0 +1 +2 +3 +4, 5 +1=6 +1=7 +1=8 +1=9, 10 +1=11, etc.
                    #/// Look into changing the 5 above^ into a self. var based off the constant COLUMNS in main that is based on how many data values we want.
                    
                    # This section works
                    print(self._active_collect_array[index],
                        self._active_collect_array[index + 1],
                        self._active_collect_array[index + 2],
                        self._active_collect_array[index + 3],
                        self._active_collect_array[index + 4],
                        self._active_collect_array[index + 5],
                        sep=","
                        )

                    self._print_index += 1   # Increment _print_index up to track printing
                #................................................

                #................................................
                # Check if trial is done
                if self._print_index == self._active_rows:

                    print("End of data")
                    print("Status: Completed")

                    # Print the user input prompt 
                    #print("User Input:")  
  
                    # Lower both print flags
                    self._print_flag_port.value = 0
                    self._print_flag_starboard.value = 0
                    # Set print_index back to zero
                    self._print_index = 0
                    # Change state to state 1
                    self._state = self._S1_wait
                #................................................

            #------------------------------------------------

            # State 6 (Exit program)
            elif self._state == self._S6_exit:
                raise KeyboardInterrupt

            #------------------------------------------------

            # State 7 (Enter duty cycle)
            elif self._state == self._S7_desired_velocity:

                if not self._desired_vel_input_printed:
                    print("Approximate maximum velocity is 25 rad/s\nApproximate minimum velocity is -25 rad/s")
                    print("Input desired velocity [rad/s]:")
                    self._desired_vel_input_printed = True


                # Only read and process characters if they're available. This
                # avoids blocking on the serial read, although this surrounding
                # loop still runs until the complete number has been entered.
                if self._ser_VCP.any():
                    
                    # Each input character is processed individually, so only one
                    # needs to be read from the serial port. The character coming
                    # from the serial port is of type bytes, so it is decoded as a
                    # string.
                    char_in = self._ser_VCP.read(1).decode()
                    
                    # Digits are simply appended to the incoming character
                    # buffer and echoed back to the UI.
                    if char_in in self._digits:
                        self._ser_VCP.write(char_in)
                        self._char_buf.append(char_in)
            
                    # Check for a period and make sure that only one period is entered per duty cycle value
                    elif char_in == "." and "." not in self._char_buf:
                        self._ser_VCP.write(char_in)
                        self._char_buf.append(char_in)
                    
                    # Dashes are used for negative values but are only valid if
                    # they're the first character in the buffer. Valid dashes
                    # are echoed.
                    elif char_in == "-" and len(self._char_buf) == 0:
                        self._ser_VCP.write(char_in)
                        self._char_buf.append(char_in)
                    
                    # If a "rubout" character is received, as would come from
                    # a serial monitor like PuTTY, and there is at least one
                    # character in the character buffer then the last character
                    # in the buffer is removed. Echoing the validated "rubout"
                    # character deletes the previous digit in the serial
                    # monitor and also moves the cursor a unit to the left.
                    elif char_in == "\x7f" and len(self._char_buf) > 0:
                        self._ser_VCP.write(char_in)
                        self._char_buf.pop()
                    
                    # If a termination character is received it is interpreted
                    # as the end of data entry.
                    elif char_in in self._term:
                        
                        # If the buffer is empty then the value is left unchanged.
                        # That way the user can choose not to enter a new value
                        # even if they've already issued the command to change it.
                        if len(self._char_buf) == 0:
                            self._ser_VCP.write("\r\n")
                            self._ser_VCP.write("Desired velocity not changed\r\nUser Input:")
                            self._char_buf = []
                            
                        # If the character buffer is not empty the termination
                        # character is interpreted as an end to the user input.
                        # However, if the buffer only contains a single dash, the
                        # termination key is ignored because no digits were entered.
                        # elif self._char_buf != ["-"]:
                        #     self._ser_VCP.write("\r\n")
                        #     desired_vel_input = float("".join(self._char_buf))
                        #     self._desired_vel_port.value = desired_vel_input
                        #     self._desired_vel_starboard.value = desired_vel_input

                        #     #/// Saturation Protection is handled in closedloop, so I don't think its needed here
                        #     # # Saturation Protection
                        #     # if self._effort.value > 100:                                           # Protects against too high of an effort being called
                        #     #     self._effort.value = 100
                        #     #     self._ser_VCP.write("Duty cycle set too high, so it has been adjusted to the maximum value\n\r")
                    
                        #     # elif self._effort.value < -100:                                        # Protects against too low of an effort being called
                        #     #     self._effort.value = -100
                        #     #     self._ser_VCP.write("Duty cycle set too low, so it has been adjusted to the minimum value\n\r")

                        #     #self._ser_VCP.write(f"Value set to {self._value}\r\n")
                        #     self._ser_VCP.write(f"Desired velocity set to {desired_vel_input} rad/s\r\n")
                        #     self._char_buf = []
                        #     self._desired_vel_input_printed = False
                        #     self._state = self._S1_wait
                        elif char_in in self._term:

                            self._ser_VCP.write("\r\n")

                            if len(self._char_buf) == 0:

                                print("Desired velocity not changed")

                            elif self._velocity_invalid:

                                print("Invalid velocity. Previous value preserved.")

                            else:

                                try:
                                    desired_vel_input = float(
                                        "".join(self._char_buf)
                                    )

                                    if not (-25 <= desired_vel_input <= 25):
                                        raise ValueError

                                except (ValueError, OverflowError):

                                    print("Invalid velocity. Previous value preserved.")

                                else:

                                    self._desired_vel_port.value = desired_vel_input
                                    self._desired_vel_starboard.value = desired_vel_input

                                    print(
                                        "Desired velocity set to",
                                        desired_vel_input,
                                        "rad/s"
                                    )

                            # Reset after Enter
                            self._char_buf = []
                            self._velocity_invalid = False
                            self._desired_vel_input_printed = False
                            self._user_input_printed = False
                            self._state = self._S1_wait
            
                    # All other characters, including decimal points, are ignored.
                    # The flowchart shows the additional logic needed to accept them.
                    else:
                        self._velocity_invalid = True
                        print("Invalid character in velocity input")

            #------------------------------------------------
            
            # State 8 (Print gain menu)
            elif self._state == self._S8_print_gain_menu:

                # # Read and ignore any user input when not in State 1
                # # Read the user input (removes it from the buffer) and then do nothing with it
                # #self._ser_VCP.read(1)

                   # Print gain menu one line at a time
                if self._gain_menu_count < len(self._gain_menu_list):

                    print(self._gain_menu_list[self._gain_menu_count])

                    self._gain_menu_count += 1

                # Wait for user to choose proportional or integral gain
                else:

                    if self._ser_VCP.any():

                        char_in = self._ser_VCP.read(1).decode()

                        # Proportional gain selected
                        if char_in in ("p", "P"):

                            self._selected_gain = "K_p"
                            self._state = self._S9_set_gain

                        # Integral gain selected
                        elif char_in in ("i", "I"):

                            self._selected_gain = "K_i"
                            self._state = self._S9_set_gain

                        # Integral gain selected
                        elif char_in in ("l", "L"):

                            self._selected_gain = "K_line_p"
                            self._state = self._S9_set_gain

                        elif char_in in self._term:

                            pass

                        else:

                            print("Invalid selection. Enter p or i.")

                        # Prepare numeric entry after a valid selection
                        if self._state == self._S9_set_gain:

                            self._gain_menu_count = 0
                            self._char_buf = []
                            self._gain_invalid = False
                            self._gain_input_printed = False

            #------------------------------------------------
            
            # State 9 (Set K_p or K_i)
            elif self._state == self._S9_set_gain:

                # Very similar to the enter desired velocity state but some variables will probably just have to be changed
                # make sure to be setting the gains as the Cell vars with their values

                # Print input prompt once
                if not self._gain_input_printed:

                    print("Input desired", self._selected_gain, "gain:")
                    self._gain_input_printed = True

                # Check for incoming serial data
                if self._ser_VCP.any():

                    char_in = self._ser_VCP.read(1).decode()

                    # Accept digits
                    if char_in in self._digits:

                        self._ser_VCP.write(char_in)
                        self._char_buf.append(char_in)

                    # Accept one decimal point
                    elif char_in == "." and "." not in self._char_buf:

                        self._ser_VCP.write(char_in)
                        self._char_buf.append(char_in)

                    # Handle backspace
                    elif char_in in ("\x7f", "\x08"):

                        if len(self._char_buf) > 0:

                            self._char_buf.pop()
                            self._ser_VCP.write("\b \b")

                    # Enter pressed
                    elif char_in in self._term:

                        self._ser_VCP.write("\r\n")

                        # No input provided
                        if len(self._char_buf) == 0:

                            print("Gain not changed")

                        # Invalid input
                        elif self._gain_invalid:

                            print("Invalid gain. Previous value preserved.")

                        else:

                            try:
                                desired_gain_input = float(
                                    "".join(self._char_buf)
                                )

                                # Example validation limit
                                if not (0 <= desired_gain_input <= 10):
                                    raise ValueError

                            except (ValueError, OverflowError):

                                print("Invalid gain. Previous value preserved.")

                            else:

                                # Update proportional gains
                                if self._selected_gain == "K_p":

                                    self._K_p_port.value = desired_gain_input
                                    self._K_p_starboard.value = desired_gain_input

                                # Update integral gains
                                elif self._selected_gain == "K_i":

                                    self._K_i_port.value = desired_gain_input
                                    self._K_i_starboard.value = desired_gain_input

                                # Update integral gains
                                elif self._selected_gain == "K_line_p":

                                    self._K_line_p.value = desired_gain_input
                        
                                print(
                                    self._selected_gain,
                                    "for both motors set to",
                                    desired_gain_input
                                )

                        # Reset input variables AFTER Enter is pressed
                        self._char_buf = []
                        self._gain_invalid = False
                        self._gain_input_printed = False
                        self._user_input_printed = False
                        self._selected_gain = None

                        # Return to main menu
                        self._state = self._S1_wait

                    # Handle invalid characters
                    else:

                        self._gain_invalid = True
                        print("Invalid character in gain input")

            #------------------------------------------------
                        
            # State 10 (Both motors)
            elif self._state == self._S10_both_motors:

                #................................................
                # Print the menu like this to be able to expand it in the future
                if self._both_menu_count != len(self._both_menu_list):

                    print(self._both_menu_list[self._both_menu_count])
                    self._both_menu_count += 1
                #................................................

                #................................................
                # Check for different patterns and modes to be requested
                # Check for incoming serial data
                if self._ser_VCP.any():
                    char_in = self._ser_VCP.read(1).decode()

                    if char_in in ("l", "L"):
                        self._line_following.value = 1      # Set the flag for line following to happen
                #................................................

                #................................................
                # Check to see if the pattern or mode is done and can print results
                if self._print_flag_port.value and self._print_flag_starboard.value == 1:
                    self._first_print = 1
                    self._both_menu_count = 0
                    self._state = self._S5_print_to_PuTTY
                #................................................

            #------------------------------------------------

            # Yield the value of the next state to run
            yield self._state
            

            