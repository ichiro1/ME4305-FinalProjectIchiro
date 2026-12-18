class TaskGarage:

    # define the recipe
    def __init__(self, collect_flag_port, collect_flag_starboard, print_flag_port, print_flag_starboard, collect_array_port, 
                 collect_array_starboard, rows_port, rows_starboard, ser_VCP, desired_vel_port, desired_vel_starboard, K_i_starboard, K_p_starboard,
                 K_i_port, K_p_port, PERIOD_PORT, PERIOD_STARBOARD, PERIOD_TASKUSER, RUNTIME, COLUMNS, line_ready):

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

        # Gain variables
        self._K_i_port = K_i_port
        self._K_p_port = K_p_port
        self._K_i_starboard = K_i_starboard
        self._K_p_starboard = K_p_starboard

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

        self._line_ready = line_ready
        # Identify States with their Values
        self._S0_init = 0
        self._S1Line_Lost = 1
        self._S2Turn_Right_90 = 2
        self._S3_Move_Forward_flex = 3
        self._S4_Limit_Switch_Bump = 4
        self._S5_Turn_Left_90 = 5
        self._S6_Line_Detect = 6

        # Start in state 0 (Init)
        self._state = self._S0_init

    def run(self):

        while True:     # this makes it a generator function with the yield at the end yeilding the state
            #------------------------------------------------

            # State 0 (Init)
            if self._state == self._S0_init:

                # Follow where the previous task ends. Begins when the program detects that the given line is now
                #LOST, and to start moving a certain amount manually.
                


                #Evaluate setpoints. Reset both encoders to 0. Set both velocities based on setpoints, give request
                #To the motor tasks, and stop the program after the encoders detect a certain count value for both sides.
                self.leftTurnSpeed = 0
                self.rightTurnSpeed = 0

                if line_follow = 0:
                    self._state = self._S1LineLost


                # Set the desired velocity input print flag
                self._desired_vel_input_printed = False
                self._velocity_invalid = False

                # Gain entry variables
                self._selected_gain = None
                self._gain_input_printed = False
                self._gain_invalid = False

                # Change state to state 2
                self._state = self._S2_print_help_menu

            #------------------------------------------------

            # State 1 (Move a certain amount after line lost)
            elif self._state == self._S1_wait:
                #DETECT FLAG FOR LINE LOST
                if self._line_ready == 1:

                    self.leftTurnSpeed = 6      #Setting the velocity setpoints
                    self.rightTurnSpeed = 6
                    self.leftencoderposition.value(0) #Reset both encodedr values so that they have a fresh value to begin from.
                    self.rightencoderposition.value(0) 

                    while self.leftencoderposition < 100:                        #I'm just using 100 as a example value here.
                        #MOVE FORWARD AND TELL MOTOR TASK TO MOVE.
                        self.leftencoderposition = ser.read_VCP(0)            #read left encoder position through VCP.
                        self.rightencoderposition = ser.read_VCP(1)
                    
                    if self.leftencoderposition >= 100:
                        self.leftTurnSpeed = 0      #Setting the velocity setpoints
                        self.rightTurnSpeed = 0
                        self._state == self._S2Turn_Right_90
                                
            #------------------------------------------------

            # State 2 Turns right 90 degrees inside the garage.
            elif self._state == self._S2Turn_Right_90:

                self.leftencoderposition = 0        #Reset the value again.
                self.rightencoderposition = 0
                # Turns precisely right 90 degrees. 
                while self.leftencoderposition < 100: #100 IS ARBITRARY
                    self.leftTurnSpeed = 3
                    self.rightTurnSpeed = -3
                    self.leftTurnSpeed = self.read_VCP(0) #update the encoder position
                    self.rightTurnSpeed = self.read_VCP(1)


                if self.leftencoderposition >= 50:
                    self.leftTurnSpeed = 0
                    self.rightTurnSpeed = 0
                    self._state = self._S3_Move_Forward_flex

                
            #------------------------------------------------

            # State 3 (Move Forward (Flex))
            elif self._state == self._S3_Move_Forward_flex:

                #Program will inch forward until the black line is detected. Then gets ready to S4 where we turn left.

                #Use these setspeeds for this program.
                self.leftTurnSpeed = 6
                self.rightTurnSpeed = 6
                #Use modified line follow here.

                #if the black horizontal line is found:
                    self._state = self._S4_Limit_Switch_Bump

            #------------------------------------------------

            # State 4 (Starboard motor step response)
            elif self._state == self._S4_Limit_Switch_Bump
                #WRITE CODE WRITE CODE WRITE CODE
                #NEEDS THE LIMIT SWITCH TO BE WORKING.

                #if limit switch is hit:
                    self._state - self._S5_Turn_Left_90
                


            #------------------------------------------------

            # State 5 Turn Left 90 degrees.
            elif self._state == self._S5_Turn_Left_90:
                self.leftencoderposition = 0        #Reset the value again.
                self.rightencoderposition = 0
                # Turns precisely right 90 degrees. 
                while self.leftencoderposition < 100: #100 IS ARBITRARY
                    self.leftTurnSpeed = -3
                    self.rightTurnSpeed = 3
                    self.leftTurnSpeed = self.read_VCP(0) #update the encoder position
                    self.rightTurnSpeed = self.read_VCP(1)


                if self.leftencoderposition >= 100:
                    self.leftTurnSpeed = 0
                    self.rightTurnSpeed = 0
                    self._state = self._S6_Line_Detect
                        

            #------------------------------------------------

            # State 6 Line Detection
            elif self._state == self._S6_Line_Detect:
                while blackFlag != "Black":
                    self.leftTurnSpeed = 3
                    self.rightTurnSpeed = 3
                    blackFlag = self._ser_VCP()             #Read up the line follow
                    if blackFlag == "Black":
                        raise End of Task       #fix this up later.
                        pass
                    pass

            #------------------------------------------------

            # Yield the value of the next state to run
            yield self._state
            

            