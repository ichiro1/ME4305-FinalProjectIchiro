# There are 8 states: Initialize, Wait for user input, Print help menu, Port motor step response, Starboard motor step response, 
# Print data to PuTTY, Exit program, and Wait for duty cycle entry
# 0 Initialize starts the entire sequence
# 1 Wait for user input waits for a character typed by the user to be read from the REPL
# 2 Print help menu prints the help menu line by line
# 3 Port motor step response triggers the step response sequence on the port motor and recieves the results
# 4 Starboard motor step response triggers the step response sequence on the starboard motor and recieves the results
# 5 Print data to PuTTY prints the recieved data to the PuTTY terminal line by line
# 6 Exit program raises a KeyboardInterrupt that gets seen in main and then goes into clean up and turn everything off mode
# 7 Wait for user to input the duty cycle

class TaskUser:

    # define the recipe
    def __init__(self, collect_flag_port, collect_flag_starboard, print_flag_port, print_flag_starboard, collect_array_port, collect_array_starboard, rows, ser_VCP):

        # Attributes
        self._collect_flag_port = collect_flag_port                # This tells port_task_mot to run its test
        self._collect_flag_starboard = collect_flag_starboard      # This tells starboard_task_mot to run its test
        self._print_flag_port = print_flag_port
        self._print_flag_starboard = print_flag_starboard
        self._collect_array_port = collect_array_port
        self._collect_array_starboard = collect_array_starboard
        self._rows = rows
        #self._collect_array = collect_array                        # not sure about this one and might have to get changed later
        self._ser_VCP = ser_VCP                                    # This is the serial port so that .ser can be used and read from

        # Identify States with their Values
        self._S0_init = 0
        self._S1_wait = 1
        self._S2_print_help_menu = 2
        self._S3_port_step_response = 3
        self._S4_starboard_step_response = 4
        self._S5_print_to_PuTTY = 5
        self._S6_exit = 6
        self._S7_duty_cycle = 7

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
                    "d": (self._S7_duty_cycle, 0, 0),
                    "D": (self._S7_duty_cycle, 0, 0)
                }

                # Create an echo digit dictionary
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
                    "D": ">: D"
                }

                # Make the print help menu list
                self._help_list = ["+------------------------------------------------------------------------------+",
                                   "| ME 4305 Romi Open-Loop Test Interface                                        |",
                                   "+-----+------------------------------------------------------------------------+",
                                   "| h/H | Print help menu                                                        |",
                                   "| d/D | Enter the duty cycle for the next open-loop test                       |",
                                   "| p/P | Collect and print a response from the port motor                       |",
                                   "| s/S | Collect and print a response from the starboard motor                  |",
                                   "| e/E | Exit the program safely                                                |",
                                   "+-----+------------------------------------------------------------------------+"
                                   ]

                # Set the print help menu count to start at the first row
                self._help_count = 0

                # Set the print index
                self._print_index = 0

                # A scalar variable where the completed integer is to be stored. The
                # value is left unchanged if the user presses Enter without typing a
                # number.
                self._value: float = 0

                # ///
                # Maybe need to make this a cross task variable, but will at least have to add it as an attribute for this class

                # A character buffer used to store incoming characters as they're
                # received by the command processor
                self._char_buf: list = []

                # ///

                # A set used to quickly check if a character entered by the user is
                # a numerical digit.
                self._digits: set = set(map(str, range(10)))

                # A set used to quickly check if a character entered by the user is
                # a terminator (a carriage return or newline)
                self._term: set = {"\r", "\n"}

                # # A flag used to track whether or not the command processing is
                # # still active.
                # self._duty_cycle_done = False

                # Change state to state 2
                self._state = self._S2_print_help_menu

            #------------------------------------------------

            # State 1 (Wait for user input)
            elif self._state == self._S1_wait:

                # Check if at least one byte is pending
                if self._ser_VCP.any():

                    # ///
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

                    # ///

            #------------------------------------------------

            # State 2 (Print help menu)
            elif self._state == self._S2_print_help_menu:

                # Read and ignore any user input when not in State 1
                # Read the user input (removes it from the buffer) and then do nothing with it
                self._ser_VCP.read(1)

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
                    if self._help_count == 8:
                        # Print the user input prompt 
                        print("User Input:")     

            #------------------------------------------------

            # State 3 (Port motor step response)
            elif self._state == self._S3_port_step_response:

                # Read and ignore any user input when not in State 1
                # Read the user input (removes it from the buffer) and then do nothing with it
                self._ser_VCP.read(1)

                # Wait for flag that port motor step response sequence is finished and then change state to printing state
                if self._print_flag_port.value == 1:
                    self._state = self._S5_print_to_PuTTY
                else:
                    self._state = self._S3_port_step_response

            #------------------------------------------------

            # State 4 (Starboard motor step response)
            elif self._state == self._S4_starboard_step_response:

                # Read and ignore any user input when not in State 1
                # Read the user input (removes it from the buffer) and then do nothing with it
                self._ser_VCP.read(1)
            
                # Wait for flag that starboard motor step response sequence is finished and then change state to printing state
                if self._print_flag_starboard.value == 1:
                    self._state = self._S5_print_to_PuTTY
                else:
                    self._state = self._S4_starboard_step_response


            #------------------------------------------------

            # State 5 (Print to PuTTY)
            elif self._state == self._S5_print_to_PuTTY:

                # Read and ignore any user input when not in State 1
                # Read the user input (removes it from the buffer) and then do nothing with it
                self._ser_VCP.read(1)

                # Check if port motor data is being printed
                if self._print_flag_port.value == 1:
                    self._active_collect_array = self._collect_array_port.value
                # Check if starboard motor data is being printed
                elif self._print_flag_starboard.value == 1:
                    self._active_collect_array = self._collect_array_starboard.value

                # This sets the index variable based off the current data_count
                index = self._print_index * 5       # 5 is the amount of columns, and this offsets the index so every command starts at 0 +1 +2 +3 +4, 5 +1=6 +1=7 +1=8 +1=9, 10 +1=11, etc.
                #/// Look into changin the 5 above^ into a self. var based off the constant COLUMNS in main that is based on how many data values we want.
                print(self._active_collect_array[index],
                      self._active_collect_array[index + 1],
                      self._active_collect_array[index + 2],
                      self._active_collect_array[index + 3],
                      self._active_collect_array[index + 4],
                    sep=","
                    )
                self._print_index += 1   # Increment _print_index up to track printing

                # Check if trial is done
                if self._print_index == self._rows:

                    # Print the user input prompt 
                    print("User Input:")     
                    # Lower both print flags
                    self._print_flag_port.value = 0
                    self._print_flag_starboard.value = 0
                    # Set print_index back to zero
                    self._print_index = 0
                    # Change state to state 1
                    self._state = self._S1_wait

            #------------------------------------------------

            # State 6 (Exit program)
            elif self._state == self._S6_exit:
                raise KeyboardInterrupt

            #------------------------------------------------

            # State 7 (Enter duty cycle)
            elif self._state == self._S7_duty_cycle:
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
                            self._ser_VCP.write("Value not changed\r\n")
                            self._char_buf = []
                            # Dont change state because it 
                            #self._duty_cycle_done = True
                            
                        # If the character buffer is not empty the termination
                        # character is interpreted as an end to the user input.
                        # However, if the buffer only contains a single dash, the
                        # termination key is ignored because no digits were entered.
                        elif self._char_buf != ["-"]:
                            self._ser_VCP.write("\r\n")
                            self._value = float("".join(self._char_buf))
                            self._ser_VCP.write(f"Value set to {self._value}\r\n")
                            self._char_buf = []
                            self._state = self._S1_wait
                            #self._duty_cylce_done = True
            
                    # All other characters, including decimal points, are ignored.
                    # The flowchart shows the additional logic needed to accept them.
                    else:
                        pass

            #------------------------------------------------

            # Yield the value of the next state to run
            yield self._state
            

            