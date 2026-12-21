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

class TaskUser:

    # define the recipe
    def __init__(self, print_flag_port, print_flag_starboard, print_flag_both, rows_port, rows_starboard, ser_VCP, 
                 desired_vel_port, desired_vel_starboard, K_i_starboard, K_p_starboard, K_i_port, K_p_port, K_line_p, K_change_p, 
                 PERIOD_PORT, PERIOD_STARBOARD, PERIOD_TASKUSER, PERIOD_TASKLINE, RUNTIME, COLUMNS, line_following, 
                 change_lane, stop_continuous, end_check, base_velocity, collect_line_array, data_count_line, COLUMNS_LINE, ROWS_LINE, cup_start,
                 k_cup_p, garage_start, k_garage_p,cup_done, garage_done):

        #.................................................
        # General Attributes
        self._PERIOD_PORT = PERIOD_PORT
        self._PERIOD_STARBOARD = PERIOD_STARBOARD
        self._PERIOD_TASKUSER = PERIOD_TASKUSER
        self._PERIOD_TASKLINE = PERIOD_TASKLINE
        self._RUNTIME = RUNTIME
        self._stop_continuous = stop_continuous
        self._base_velocity = base_velocity
        self._desired_vel_port = desired_vel_port 
        self._desired_vel_starboard = desired_vel_starboard 
        self._ser_VCP = ser_VCP 

        #.................................................
        # Gain Attributes
        self._K_i_port = K_i_port
        self._K_p_port = K_p_port
        self._K_i_starboard = K_i_starboard
        self._K_p_starboard = K_p_starboard
        self._K_line_p = K_line_p
        self._K_change_p = K_change_p
        self._k_cup_p = k_cup_p
        self._k_garage_p = k_garage_p

        #.................................................
        # Data Collection Attributes
        self._print_flag_port = print_flag_port
        self._print_flag_starboard = print_flag_starboard
        self._rows_port = rows_port
        self._rows_starboard = rows_starboard
        self._print_flag_both = print_flag_both
        self._COLUMNS = COLUMNS
        self._collect_line_array = collect_line_array
        self._data_count_line = data_count_line
        self._COLUMNS_LINE = COLUMNS_LINE
        self._ROWS_LINE = ROWS_LINE

        #.................................................
        # Line Following/Lane Change Attributes
        self._line_following = line_following
        self._change_lane = change_lane
        self._end_check = end_check

        #.................................................
        # Cup/Garage Attributes
        self._cup_start = cup_start
        self._cup_done = cup_done
        self._garage_start = garage_start
        self._garage_done = garage_done

        #.................................................
        # Identify States with their Values
        self._S0_init = 0
        self._S1_wait = 1
        self._S2_print_help_menu = 2
        self._S5_print_to_PuTTY = 5
        self._S6_exit = 6
        self._S7_desired_velocity = 7
        self._S8_print_gain_menu = 8
        self._S9_set_gain = 9
        self._S10_both_motors = 10

        # Start in state 0 (Init)
        self._state = self._S0_init

    def run(self):

        # this makes it a generator function with the yield at the end yeilding the state
        while True:     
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
                    "e": (self._S6_exit, 0, 0),
                    "E": (self._S6_exit, 0, 0),
                    "v": (self._S7_desired_velocity, 0, 0),
                    "V": (self._S7_desired_velocity, 0, 0),
                    "k": (self._S8_print_gain_menu, 0, 0),
                    "K": (self._S8_print_gain_menu,0, 0),
                    "c": (self._S10_both_motors, 0, 0),
                    "C": (self._S10_both_motors, 0, 0),
                }

                # Create an echo digit dictionary
                # This echo map should be able to be used for all single digit entry (p and P are each used twice but within their own contexts so having each
                # here to echo out of this should be fine)
                self._echo_map = {
                    "h": ">: h",
                    "H": ">: H",
                    "p": ">: p",
                    "P": ">: P",
                    "e": ">: e",
                    "E": ">: E",
                    "k": ">: k",
                    "K": ">: K",
                    "i": ">: i",
                    "I": ">: I",
                    "v": ">: v",
                    "V": ">: V",
                    "c": ">: c",
                    "C": ">: C",
                    "x": ">: x",
                    "X": ">: X",
                    "f": ">: f",
                    "F": ">: F",
                    "g": ">: g",
                    "G": ">: G"
                }

                # Make the print help menu list
                self._help_list = ["+------------------------------------------------------------------------------+",
                                   "| ME 4305 Romi Closed-Loop Interface                                           |",
                                   "+-----+------------------------------------------------------------------------+",
                                   "| h/H | Print help menu                                                        |",
                                   "| v/V | Enter the desired base velocity                                        |",
                                   "| k/K | Go to gain menu to enter proportional or interal gain                  |",
                                   "| c/C | Enter Continuous Control Menu to run a trial using both motors         |",
                                   "| e/E | Exit the program safely                                                |",
                                   "+-----+------------------------------------------------------------------------+"
                                   ]

                # Make the print gain menu list
                self._gain_menu_list = ["Select p or P to enter proportional gain value      ",
                                        "Select i or I to enter integral gain value          ",
                                        "Select l or L to enter line following gain value    ",
                                        "Select c or C to enter change lane gain value       ",
                                        "Select f or F to enter cup heading gain value       ",
                                        "Select g or G to enter garage gain value            "]

                # Make the both menu list
                self._both_menu_list = ["Continuous Control Menu                             ",
                                        "Select l or L to go into line following mode        ",
                                        "Select c or C to go into change lane mode           ",
                                        "Select g or G to go into garage mode                ",
                                        "Select f or F to go into cup pushing mode           ",
                                        "Select x or X to terminate the program              ",]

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

                # Set the run flag to zero which tracks whether or not a run has 
                # been asked to be performed within state 10
                self._state_10_run = 0

                # Set the User Input: flag
                self._user_input_printed = False

                # Set the desired velocity input print flag
                self._desired_vel_input_printed = False
                self._velocity_invalid = False

                # Gain entry variables
                self._selected_gain = None
                self._gain_input_printed = False
                self._gain_invalid = False

                # Both motor printing flags for printing both port and starboard, the names of these are a little confusing
                self._starboard_header_print = 0
                self._port_both_print = 0
                
                # Header Print super boolean to break up the chunk of printing
                self._header_print = 0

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
                    
                    # First value is the state, second value is what to set the port flag 
                    # to and the third is what to set the third flag to
                    # (self._S1_wait, 0, 0) says if self._char_in isn't a key, then make
                    # self._get a tuple thats (self._S1_wait, 0, 0)
                    self._get = self._cmd_map.get(self._char_in, (self._S1_wait, 0, 0))    

                    # Set the next state  
                    self._state = self._get[0]
                    
                    self._user_input_printed = False

            #------------------------------------------------

            # State 2 (Print help menu)
            elif self._state == self._S2_print_help_menu:

                # Check to see if its done printing the help menu
                if self._help_count == len(self._help_list):
                    # Set the help count back to 0 so it can print again next time the user asks for it
                    self._help_count = 0 
                    # Change the state to state 1
                    self._state = self._S1_wait

                # Otherwise print the next row in the help menu
                else:
                    # Print one row of the help menu
                    print(self._help_list[self._help_count])
                    # Increment the help count to make it so the next row prints next time
                    self._help_count += 1 

            #------------------------------------------------

            # State 5 (Print to PuTTY)
            elif self._state == self._S5_print_to_PuTTY:

                #................................................
                # Check to see if need to print a header (the first print) and then setup for the correct motor
                if self._first_print == 1:

                    # Print all the header information thats not centroid or time
                    self._active_rows = self._ROWS_LINE

                    if self._header_print == 0:
                        
                        # Descriptive Header for starboard motor
                        print("Mode: Line Following")
                        # Use K_i being zero or not to signal the PI closed loop to be P or PI
                        if self._K_i_starboard.value == 0:
                            print("Control Structure: P Closed Loop")
                        else:
                            print("Control Structure: PI Closed Loop")
                        
                        self._header_print += 1
                        
                    elif self._header_print == 1:
                    
                        print("K_p [V/(rad/s)]:", self._K_p_starboard.value)
                        print("K_i [V/rad]:", self._K_i_starboard.value)
                        print("K_line_p [rad/s/mm]:", self._K_line_p.value)
                        self._header_print += 1

                    elif self._header_print == 2:

                        print(f"Base Speed [rad/s]: {self._base_velocity.value}")
                        print(f"Port TaskMotor Period [ms]: {self._PERIOD_PORT}")
                        print(f"Starboard TaskMotor Period [ms]: {self._PERIOD_STARBOARD}")
                        self._header_print += 1

                    elif self._header_print == 3:

                        print(f"TaskLine Period [ms]: {self._PERIOD_TASKLINE}")
                        print(f"TaskUser Period [ms]: {self._PERIOD_TASKUSER}")
                        print()
                        print(
                        "Time [ms]",
                        "Centroid [mm]",
                        sep=","
                        )
                        self._header_print += 1
                        
                        # Lower the first print flag
                        self._first_print = 0
                        # Reset the header print flag
                        self._header_print = 0
                 #................................................

                #................................................
                elif self._first_print == 0:

                    # This sets the index variable based off the current data_count
                    index = self._print_index * self._COLUMNS_LINE       # 6 is the amount of columns, and this offsets the index so every command starts at 0 +1 +2 +3 +4, 5 +1=6 +1=7 +1=8 +1=9, 10 +1=11, etc.
                    #/// Look into changing the 5 above^ into a self. var based off the constant COLUMNS in main that is based on how many data values we want.

                    # This section works
                    print(self._collect_line_array.value[index],
                        self._collect_line_array.value[index + 1],
                        sep=","
                        )

                    # Increment _print_index up to track printing
                    self._print_index += 1 
                #................................................

                #................................................
                # Check if trial is done
                if self._print_index == self._active_rows:

                    print("End of data")
                    print("Status: Completed")
  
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

            # State 7 (Enter desired base velocity)
            elif self._state == self._S7_desired_velocity:

                if not self._desired_vel_input_printed:

                    # if self._setting_base_velocity:
                    print("Approximate maximum velocity is 25 rad/s\nApproximate minimum velocity is -25 rad/s")
                    print("Input desired base velocity [rad/s]")

                    self._char_buf = []
                    self._velocity_invalid = False
                    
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
                            self._ser_VCP.write("Desired base velocity not changed\r\nUser Input:")
                            self._char_buf = []
                            
                        elif char_in in self._term:

                            self._ser_VCP.write("\r\n")

                            if len(self._char_buf) == 0:
                                print("Desired velocity not changed")

                            elif self._velocity_invalid:
                                print("Invalid velocity. Previous value preserved.")

                            else:
                                try:
                                    desired_vel_input = float("".join(self._char_buf))

                                    if not (-25 <= desired_vel_input <= 25):
                                        raise ValueError

                                except (ValueError, OverflowError):
                                    print("Invalid velocity. Previous value preserved.")

                                else:
                                    
                                    self._base_velocity.value = desired_vel_input
                                    print("Desired base velocity set to",
                                        desired_vel_input, "rad/s")

                            self._char_buf = []
                            self._velocity_invalid = False
                            self._desired_vel_input_printed = False
                            self._user_input_printed = False

                            self._both_menu_count = 0

                            self._state = self._S1_wait
            
                    # All other characters, including decimal points, are ignored.
                    # The flowchart shows the additional logic needed to accept them.
                    else:
                        self._velocity_invalid = True
                        print("Invalid character in velocity input")

            #------------------------------------------------
            
            # State 8 (Print gain menu)
            elif self._state == self._S8_print_gain_menu:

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

                        # Line Following gain selected
                        elif char_in in ("l", "L"):

                            self._selected_gain = "K_line_p"
                            self._state = self._S9_set_gain

                        # Change lane gain selected
                        elif char_in in ("c", "C"):

                            self._selected_gain = "K_change_p"
                            self._state = self._S9_set_gain

                        # Garage heading gain selected
                        elif char_in in ("g", "G"):

                            self._selected_gain = "k_garage_p"
                            self._state = self._S9_set_gain

                        # Cup heading gain selected
                        elif char_in in ("f", "F"):

                            self._selected_gain = "k_cup_p"
                            self._state = self._S9_set_gain

                        elif char_in in self._term:

                            pass

                        else:

                            print("Invalid selection. Enter P, I, L, C, G, or F.")

                        # Prepare numeric entry after a valid selection
                        if self._state == self._S9_set_gain:

                            self._gain_menu_count = 0
                            self._char_buf = []
                            self._gain_invalid = False
                            self._gain_input_printed = False

            #------------------------------------------------
            
            # State 9 (Set Gains)
            elif self._state == self._S9_set_gain:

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

                                # Update line following gains
                                elif self._selected_gain == "K_line_p":

                                    self._K_line_p.value = desired_gain_input

                                # Update lane change gains
                                elif self._selected_gain == "K_change_p":

                                    self._K_change_p.value = desired_gain_input

                                # Update garage heading gain
                                elif self._selected_gain == "k_garage_p":

                                    self._k_garage_p.value = desired_gain_input

                                # Update cup heading gain
                                elif self._selected_gain == "k_cup_p":

                                    self._k_cup_p.value = desired_gain_input
                        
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
                        # if self._line_following.value == 0:
                            self._stop_continuous.value = 0
                            self._line_following.value = 1
                            self._change_lane.value = 0
                            self._end_check.value = 0
                            self._cup_start.value = 0
                            self._state_10_run = 1

                    elif char_in in ("c", "C"):
                        self._stop_continuous.value = 0
                        self._line_following.value = 0
                        self._change_lane.value = 1
                        self._end_check.value = 0
                        self._cup_start.value = 0
                        self._state_10_run = 1

                    elif char_in in ("g", "G"):
                        self._stop_continuous.value = 0
                        self._line_following.value = 0
                        self._change_lane.value = 0
                        self._end_check.value = 0
                        self._cup_start.value = 0
                        self._garage_start.value = 1
                        self._state_10_run = 1

                    elif char_in in ("f", "F"):
                        self._stop_continuous.value = 0
                        self._line_following.value = 0
                        self._change_lane.value = 0
                        self._end_check.value = 0
                        self._cup_start.value = 1
                        self._state_10_run = 1

                    # elif char_in in ("x", "X") and self._state_10_run == 1:
                    #     self._stop_continuous.value = 1
                    #     self._line_following.value = 0
                    #     self._change_lane.value = 0
                    #     self._cup_start.value = 0
                    #     self._end_check.value = 0
                    #     self._garage_start.value = 0    

                    # elif char_in in ("x", "X") and self._state_10_run == 0:
                    #     print("No run commenced, going to back to State 1")
                    #     print("Press h for the help menu to see valid input options")
                    #     self._both_menu_count = 0
                    #     self._state = self._S1_wait
                    elif char_in in ("x", "X"):

                        # Stop all navigation tasks
                        self._stop_continuous.value = 1
                        self._line_following.value = 0
                        self._change_lane.value = 0
                        self._cup_start.value = 0
                        self._garage_start.value = 0
                        self._end_check.value = 0

                        # Clear motor velocity commands
                        self._desired_vel_port.value = 0
                        self._desired_vel_starboard.value = 0

                        # Exit program
                        self._state = self._S6_exit
                #................................................

                #................................................
                # Check to see if the pattern or mode is done and can print results
                if self._print_flag_port.value and self._print_flag_starboard.value == 1:
                    self._first_print = 1
                    self._both_menu_count = 0
                    self._state_10_run = 0
                    
                    self._state = self._S5_print_to_PuTTY
                #................................................

            #------------------------------------------------

            # Yield the value of the next state to run
            yield self._state
            

            