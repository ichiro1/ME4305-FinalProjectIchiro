# There are 7 states: Initialize, Wait for user input, Print help menu, Port motor step response, Starboard motor step response, Print data to PuTTy, and Exit program
# 0 Initialize starts the entire sequence
# 1 Wait for user input waits for a character typed by the user to be read from the REPL
# 2 Print help menu prints the help menu line by line
# 3 Port motor step response triggers the step response sequence on the port motor and recieves the results
# 4 Starboard motor step response triggers the step response sequence on the starboard motor and recieves the results
# 5 Print data to PuTTy prints the recieved data to the PuTTy terminal line by line
# 6 Exit program raises a KeyboardInterrupt that gets seen in main and then goes into clean up and turn everything off mode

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
        self._S5_print_to_PuTTy = 5
        self._S6_exit = 6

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
                    "E": (self._S6_exit, 0, 0)
                }

                # Create an echo digit dictionary
                self._echo_map = {
                    "h": "h",
                    "H": "H",
                    "p": "p",
                    "P": "P",
                    "s": "s",
                    "S": "S",
                    "e": "e",
                    "E": "E"
                }

                # Set the print help menu count to start at the first row
                self._help_count = 0

                # Set the print index
                self._print_index = 0

                # Make the print help menu list
                self._help_list = ["+------------------------------------------------------------------------------+",
                                   "| ME 4305 Romi Tuning Interface Help Menu                                      |",
                                   "+-----+------------------------------------------------------------------------+",
                                   "| h/H | Print help menu                                                        |",
                                   "| p/P | Trigger step response sequence on port motor and print results         |",
                                   "| s/S | Trigger step response sequence on starboard motor and print results    |",
                                   "| e/E | Exit program                                                           |",
                                   "+-----+------------------------------------------------------------------------+"
                                   ]

                # Change state to state 2
                self._state = self._S2_print_help_menu

            #------------------------------------------------

            # State 1 (Wait for user input)
            elif self._state == self._S1_wait:

                # Check if at least one byte is pending
                if self._ser_VCP.any():
                    # Read the byte when ready and decode it into a single character string
                    self._char_in = self._ser_VCP.read(1).decode()
                    # Echo the digit to PuTTy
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

            #------------------------------------------------

            # State 2 (Print help menu)
            elif self._state == self._S2_print_help_menu:

                # Read and ignore any user input when not in State 1
                # Read the user input (removes it from the buffer) and then do nothing with it
                self._ser_VCP.read(1)

                # Check to see if its done printing the help menu
                if self._help_count == 8:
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
                    self._state = self._S5_print_to_PuTTy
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
                    self._state = self._S5_print_to_PuTTy
                else:
                    self._state = self._S4_starboard_step_response


            #------------------------------------------------

            # State 5 (Print to PuTTy)
            elif self._state == self._S5_print_to_PuTTy:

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

            # Yield the value of the next state to run
            yield self._state
            

            