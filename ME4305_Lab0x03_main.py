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
#~~~
ROWS = 40                                # Same as data_count but this is just a constant
data_count_port = Cell(ROWS)             # Start with ROWS data points  # Not actually used as a shared task variable but keeping as a Cell variable for now
data_count_starboard = Cell(ROWS)        # Start with ROWS data points  # Not actually used as a shared task variable but keeping as a Cell variable for now
#~~~
COLUMNS = 5                        # This is equal to the number of different data values wanted like position, velocity, etc.

collect_array_port = Cell(array('f', (0.0 for _ in range(ROWS * COLUMNS))))
collect_array_starboard = Cell(array('f', (0.0 for _ in range(ROWS * COLUMNS))))

# VCP Serial
ser_VCP = USB_VCP()

# Effort trials
effort_trials = [40]

# Motor timer
motor_tim = Timer(4, freq=20000)        # Timer 4 with a frequency of 20,000 Hz

# Port
port_motor = MotorDriver(Pin.cpu.B9, Pin.cpu.B8, Pin.cpu.C9, motor_tim, 4)       # the 4 in this means channel 4 (motor_tim already set the timer number)
port_encoder = Encoder(3, Pin.cpu.B4, Pin.cpu.B5)                # uses timer number 3
port_task_mot = TaskMotor(port_encoder, port_motor, effort_trials, collect_flag_port, print_flag_port, data_count_port, collect_array_port, ROWS)

# Starboard
starboard_motor = MotorDriver(Pin.cpu.B6, Pin.cpu.A7, Pin.cpu.A6, motor_tim, 1)  # the 1 in this means channel 1 (motor_tim already se the timer number)
starboard_encoder = Encoder(2, Pin.cpu.A0, Pin.cpu.A1)           # uses timer number 2
starboard_task_mot = TaskMotor(starboard_encoder, starboard_motor, effort_trials, collect_flag_starboard, print_flag_starboard, data_count_starboard, collect_array_starboard, ROWS)

# TaskUser
task_user = TaskUser(collect_flag_port, collect_flag_starboard, print_flag_port, print_flag_starboard, collect_array_port, collect_array_starboard, ROWS, ser_VCP)

# Testing Different Cases
def main():

    # Create Generator objects
    port_gen_mot = port_task_mot.run()
    task_user_gen = task_user.run()
    starboard_gen_mot = starboard_task_mot.run()
    

    # Task Instance # 1
    # Add the task to the scheduler's task list so that it can be iterated
    cotask.task_list.append(cotask.Task(port_gen_mot, name="Port TaskMotor", priority=1, period=20, profile=True))     # the period is in ms

    # Task Instance # 2
    # Add the task to the scheduler's task list so that it can be iterated
    cotask.task_list.append(cotask.Task(task_user_gen, name="TaskUser", priority=0, period=0, profile=True))     # the period is in ms

    # Task Instance # 3
    # Add the task to the scheduler's task list so that it can be iterated
    cotask.task_list.append(cotask.Task(starboard_gen_mot, name="Starboard TaskMotor", priority=2, period=20, profile=True))     # the period is in ms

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
