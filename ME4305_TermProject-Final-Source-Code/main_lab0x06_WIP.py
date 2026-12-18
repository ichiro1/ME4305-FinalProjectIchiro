# Imports

# Import the Motor and Encoder driver files
from ME4305_Motor_Class_Stout_Gutierrez import MotorDriver
from ME4305_Encoder_Class_Stout_Gutierrez import Encoder
# Import the TaskMotor class file
from taskmotor import TaskMotor
# Import the TaskUser class file
from taskuser import TaskUser
# Import the shared variable (Cell) class file
from cell import Cell
# Import the closedloop class file
from closedloop import ClosedLoop
# Import the scheduler
import cotask
# Other imports
from pyb import Pin, Timer
from time import ticks_ms, ticks_diff, ticks_us, ticks_add
from pyb import USB_VCP
from array import array

# Setup/Initialization

# Inter-task flags
collect_flag_port = Cell(0)        # Initialize the flag as having a value of 0
collect_flag_starboard = Cell(0)   # Initialize the flag as having a value of 0
print_flag_port = Cell(0)
print_flag_starboard = Cell(0)

# Set period for port and starboard taskmotors to run at
PERIOD_PORT = 20   # ms
PERIOD_STARBOARD = 20   # ms

# Set period for taskuser to run at
PERIOD_TASKUSER = 0   # ms

# Finite runtime duration:
RUNTIME = 2000 # ms

#~~~
ROWS_PORT = (RUNTIME // PERIOD_PORT) + 1                               # Same as data_count but this is just a constant
ROWS_STARBOARD = (RUNTIME // PERIOD_STARBOARD) + 1
data_count_port = Cell(ROWS_PORT)             # Start with ROWS data points  # Not actually used as a shared task variable but keeping as a Cell variable for now
data_count_starboard = Cell(ROWS_STARBOARD)        # Start with ROWS data points  # Not actually used as a shared task variable but keeping as a Cell variable for now
#~~~
COLUMNS = 6                        # This is equal to the number of different data values wanted like position, velocity, etc.

# Finite array.array buffers that capture the response without exhausting memory
# These allocate a Cell array object that preallocates ROWS*COLUMNS amount of space and fills them with zeros
# Each element in the array object is a 32-bit floating-point number
collect_array_port = Cell(array('f', (0.0 for _ in range(ROWS_PORT * COLUMNS))))
collect_array_starboard = Cell(array('f', (0.0 for _ in range(ROWS_STARBOARD * COLUMNS))))

# Controller specific variables
# Max speed should be around 25 rad/s, so if it starts to drop then it might mean the 
# batteries are dying/need to be recharged BUT make sure to put them away after charging them
# Port
K_p_port = Cell(1)
K_i_port = Cell(1)
desired_vel_port = Cell(0)     # rad/s
actual_vel_port = Cell(0)
delta_t_port = Cell(0)
V_sat_port = Cell(0)
# Starboard
K_p_starboard = Cell(1)
K_i_starboard = Cell(1)
desired_vel_starboard = Cell(0)
actual_vel_starboard = Cell(0)
delta_t_starboard = Cell(0)
V_sat_starboard = Cell(0)

#///
# Line following variables
print_flag_both = Cell(0)
line_following = Cell(0)
K_line_p = Cell(0)
#COLUMNS_LINE = Cell(0)               # This is equal to the number of different data values wanted like position, velocity, etc. but for the line following
#^^ think this should instead just be COLUMNS but have something in main be able to be set thats the line following data types you want, and then in TaskUser
# when line following is selected it should set COLUMNS equal to the length of the Cell variable that was set in main that determines how many different data value
# types we want to collect for the test. This makes it much more streamlined and automated and not hardcoding different column values into the task objects
#///

# Set voltage max and min
V_MAX = 7.2    # V
V_MIN = -7.2   # V

# VCP Serial
ser_VCP = USB_VCP()

# Effort
# Port
effort_port = Cell(0)                       # This is the input duty cycle. It is initialized to 0 so that it can be automated using different efforts
# Starboard
effort_starboard = Cell(0)                       # This is the input duty cycle. It is initialized to 0 so that it can be automated using different efforts

# Motor timer
motor_tim = Timer(4, freq=20000)        # Timer 4 with a frequency of 20,000 Hz

# Encoder Timers and Channels
port_encoder_timer = 3
port_encoder_channel_A = 1
port_encoder_channel_B = 2
starboard_encoder_timer = 8
starboard_encoder_channel_A = 1
starboard_encoder_channel_B = 2

# Closed Loop control
# Port
closedloop_port = ClosedLoop()
# Starboard
closedloop_starboard = ClosedLoop()

# Port
port_motor = MotorDriver(Pin.cpu.B9, Pin.cpu.B8, Pin.cpu.C9, motor_tim, 4)       # the 4 in this means channel 4 (motor_tim already set the timer number)
port_encoder = Encoder(port_encoder_timer, Pin.cpu.B4, Pin.cpu.B5)                # uses timer number 3
port_task_mot = TaskMotor(port_encoder, port_motor, effort_port, closedloop_port, collect_flag_port, print_flag_port, 
                          data_count_port, collect_array_port, ROWS_PORT, COLUMNS, V_sat_port, K_p_port, K_i_port, desired_vel_port, actual_vel_port, 
                          V_MAX, V_MIN, PERIOD_PORT, line_following)

# Starboard
starboard_motor = MotorDriver(Pin.cpu.B6, Pin.cpu.B12, Pin.cpu.C8, motor_tim, 1)  # the 1 in this means channel 1 (motor_tim already se the timer number)
starboard_encoder = Encoder(starboard_encoder_timer, Pin.cpu.C6, Pin.cpu.C7)           # uses timer number 2
starboard_task_mot = TaskMotor(starboard_encoder, starboard_motor, effort_starboard, closedloop_starboard, collect_flag_starboard, 
                               print_flag_starboard, data_count_starboard, collect_array_starboard, ROWS_STARBOARD, COLUMNS, V_sat_starboard, K_p_starboard,
                               K_i_starboard, desired_vel_starboard, actual_vel_starboard, V_MAX, V_MIN, PERIOD_STARBOARD, line_following)

# TaskUser
task_user = TaskUser(collect_flag_port, collect_flag_starboard, print_flag_port, print_flag_starboard, print_flag_both, collect_array_port, 
                     collect_array_starboard, ROWS_PORT, ROWS_STARBOARD, ser_VCP, desired_vel_port, desired_vel_starboard, K_i_starboard, K_p_starboard,
                 K_i_port, K_p_port, K_line_p, PERIOD_PORT, PERIOD_STARBOARD, PERIOD_TASKUSER, RUNTIME, COLUMNS, line_following)

# Testing Different Cases
def main():

    # Create Generator objects
    port_gen_mot = port_task_mot.run()
    task_user_gen = task_user.run()
    starboard_gen_mot = starboard_task_mot.run()
    

    # Task Instance # 1
    # Add the task to the scheduler's task list so that it can be iterated
    cotask.task_list.append(cotask.Task(port_gen_mot, name="Port TaskMotor", priority=1, period=PERIOD_PORT, profile=True))     # the period is in ms

    # Task Instance # 2
    # Add the task to the scheduler's task list so that it can be iterated
    cotask.task_list.append(cotask.Task(task_user_gen, name="TaskUser", priority=0, period=PERIOD_TASKUSER, profile=True))     # the period is in ms

    # Task Instance # 3
    # Add the task to the scheduler's task list so that it can be iterated
    cotask.task_list.append(cotask.Task(starboard_gen_mot, name="Starboard TaskMotor", priority=2, period=PERIOD_STARBOARD, profile=True))     # the period is in ms

    try:
        while True:

            # Run the scheduler which will call 'next()' on each task when it
            #   needs to be dispatched
            cotask.task_list.pri_sched()
                
    except KeyboardInterrupt:
        # Cleanup/shutdown code
        port_motor.disable()
        starboard_motor.disable()
        print(cotask.task_list.profile())

    # cleanup code in case an error or something else other than KeyboardInterrupt happens
    # finally:
    #     # Cleanup/shutdown code
    #     port_motor.disable()
    #     starboard_motor.disable()
    #     print(cotask.task_list)

if __name__ == "__main__":                            # If the name of the file being run is main, then run the function main

     main()
