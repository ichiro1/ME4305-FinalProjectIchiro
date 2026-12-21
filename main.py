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

#------------------------------------------------
# Imports

#................................................
# Drivers

from ME4305_Motor_Class import MotorDriver
from ME4305_Encoder_Class import Encoder
from linesensor import LineSensor
from IMU_driver import BNO055
from bumpsensor import BumpSensor
#................................................

#................................................
# Tasks

from taskmotor import TaskMotor
from taskline import taskline
from taskchangelane import TaskChangeLane
from taskcup import TaskCup
from taskgarage import TaskGarage
from taskauto import TaskAuto
#................................................

#................................................
# General Classes

from cell import Cell
from closedloop import DiscretePI
#from observer import Observer, Ao, Bo
#................................................

#................................................
# General Imports

# Import the scheduler
import cotask

# Import the ability to load the line calibrations
from line_calibration import load_calibration as load_line_calibration

# Import the ability to load the IMU calibrations
from IMU_calibration import load_calibration as load_imu_calibration

from pyb import Pin, Timer
from time import ticks_ms, ticks_diff, ticks_us, ticks_add
from pyb import USB_VCP
from array import array
from micropython import const
from pyb import I2C
#................................................
#------------------------------------------------


#------------------------------------------------
# Setup/Initialization

#................................................
# Periods

# Set period for port and starboard taskmotors to run at
PERIOD_PORT = 20   # ms
PERIOD_STARBOARD = 20   # ms
# Set period for taskuser to run at
PERIOD_TASKUSER = 0   # ms
# Set period for taskline
PERIOD_TASKLINE = 30   # ms
# Set period for taskchangelane
PERIOD_TASKCHANGELANE = 40  # ms
# Set period for TaskGarage
PERIOD_TASKGARAGE = 40  # ms
# Set period for TaskCup
PERIOD_TASKCUP = 40  # ms
PERIOD_TASKAUTO = 40 # ms
#................................................

#................................................
# Data collection/printing

# Finite runtime duration:
RUNTIME = 2000 # ms
# runtime for continuous data collection
RUNTIME_CONTINUOUS = 4000 # ms

# The ROWS vars are the same as data_count but just variable based on other things
ROWS_PORT = 0 #(RUNTIME // PERIOD_PORT) + 1                               
ROWS_STARBOARD = 0#(RUNTIME // PERIOD_STARBOARD) + 1
ROWS_CONTINUOUS_PORT = 0#(RUNTIME_CONTINUOUS // PERIOD_PORT) + 1
ROWS_CONTINUOUS_STARBOARD = 0#(RUNTIME_CONTINUOUS // PERIOD_STARBOARD) + 1

#///
# Start with ROWS data points  # Not actually used as a shared task variable but keeping as a Cell variable for now
data_count_port = Cell(ROWS_PORT) 
# Start with ROWS data points  # Not actually used as a shared task variable but keeping as a Cell variable for now            
data_count_starboard = Cell(ROWS_STARBOARD)    
#///    

# The COLUMNS vars are equal to the number of different data values wanted like position, velocity, etc.
COLUMNS = 6                       
COLUMNS_CONTINUOUS = 7

# Finite array.array buffers that capture the response without exhausting memory
# These allocate a Cell array object that preallocates ROWS*COLUMNS amount of space and fills them with zeros
# Each element in the array object is a 32-bit floating-point number
#///
# Don't think we need these two specific port and starboard collect arrays anymore but check with Hessem
# collect_array_port = Cell(array('f', (0.0 for _ in range(ROWS_PORT * COLUMNS))))
# collect_array_starboard = Cell(array('f', (0.0 for _ in range(ROWS_STARBOARD * COLUMNS))))
#///
collect_array_continuous_port = Cell(array('f', (0.0 for _ in range(ROWS_CONTINUOUS_PORT * COLUMNS_CONTINUOUS))))
collect_array_continuous_starboard = Cell(array('f', (0.0 for _ in range(ROWS_CONTINUOUS_STARBOARD * COLUMNS_CONTINUOUS))))

# Standalone operation parameters
STANDALONE = True
START_DELAY = 3000    # ms
START_VELOCITY = 4  # rad/s

if not STANDALONE:
    from taskuser import TaskUser
#................................................

#................................................
# Inter-task flags

print_flag_port = Cell(0)
print_flag_starboard = Cell(0)

# Effort

# These are the input duty cycles. They are initialized to 0 so that they can be automated using different efforts
effort_port = Cell(0)                       
effort_starboard = Cell(0)                       

# VCP Serial

ser_VCP = USB_VCP()

# Controller specific variables

# Max speed should be around 25 rad/s, so if it starts to drop then it might mean the 
# batteries are dying/need to be recharged BUT make sure to put them away after charging them
# Port
K_p_port = Cell(0.5)
K_i_port = Cell(0.5)
desired_vel_port = Cell(0)     # rad/s
actual_vel_port = Cell(0)
delta_t_port = Cell(0)
V_sat_port = Cell(0)
# Starboard
K_p_starboard = Cell(0.75)
K_i_starboard = Cell(0.5)
desired_vel_starboard = Cell(0)
actual_vel_starboard = Cell(0)
delta_t_starboard = Cell(0)
V_sat_starboard = Cell(0)

# Line following variables

print_flag_both = Cell(0)
line_following = Cell(0)
# This will be for taskline to communicate with taskmotor to start when initial velocities have been calculated
line_ready = Cell(0)
line_event = Cell(0)  # 0 = none, 1 = line lost, 2 = black bar
data_count_continuous_port = Cell(0)
data_count_continuous_starboard = Cell(0)
stop_continuous = Cell(0)
K_line_p = Cell(0.95)
base_velocity = Cell(0)      # rad/s
line_centroid = Cell(None)   # None means centroid unavailable
ROWS_LINE = 0 if STANDALONE else (RUNTIME // PERIOD_TASKLINE) + 1
COLUMNS_LINE = 2
data_count_line = Cell(0)
collect_line_array = Cell(
    array('f', (0.0 for _ in range(ROWS_LINE * COLUMNS_LINE)))
)

# Change lane variables

change_lane = Cell(0)
end_check = Cell(0)
K_change_p = Cell(1)

# Circular loop maneuver variables
loop_start = Cell(0)
loop_done = Cell(0)

# Steering ownership
# 0 = No active steering
# 1 = TaskLine
# 2 = TaskChangeLane
# 3 = TaskGarage
# 4 = TaskCup
# 5 = TaskAuto direct finish control
steering_mode = Cell(0)
auto_drive = Cell(0)
#COLUMNS_LINE = Cell(0)               # This is equal to the number of different data values wanted like position, velocity, etc. but for the line following
#^^ think this should instead just be COLUMNS but have something in main be able to be set thats the line following data types you want, and then in TaskUser
# when line following is selected it should set COLUMNS equal to the length of the Cell variable that was set in main that determines how many different data value
# types we want to collect for the test. This makes it much more streamlined and automated and not hardcoding different column values into the task objects

# Garage Maneuver Variables
garage_start = Cell(0)
garage_done = Cell(0)
k_garage_p = Cell(5)
ROMI_LENGTH = 163 # mm

# Cup Maneuver Variables
cup_start = Cell(0)
cup_done = Cell(0)
k_cup_p = Cell(3) 

#................................................

#................................................
# Constants

# Set voltage max and min
V_MAX = 7.2    # V
V_MIN = -7.2   # V

# Motor Controller Feedback Selection
# False means use encoder feedback, true means use obsever estimate feedback
USE_OBSERVER = False
#................................................

#................................................
# Motor and Encoder Timers and Channels

# Motor timer

# Timer 4 with a frequency of 20,000 Hz
motor_tim = Timer(4, freq=20000)        

# Encoder Timers and Channels

port_encoder_timer = 3
port_encoder_channel_A = 1
port_encoder_channel_B = 2
starboard_encoder_timer = 8
starboard_encoder_channel_A = 1
starboard_encoder_channel_B = 2
#................................................

#................................................
# Line Following Initialization

# This whole block is needed to essentially bring the stored calibration results for the sensor from before to initialize taskline

channels = list(range(1, 14))
min_span = 100

line_calibration = load_line_calibration(
    "line_calibration.json",
    channels,
    min_span
)

# Store the calibrated black and white readings
black = line_calibration["black"]
white = line_calibration["white"]
#................................................

#................................................
# IMU Initialization

# This whole block is used to initialize the IMU and make sure the imu_profile is stored on Romi

# Initialize the I2C
i2c = I2C(2, I2C.CONTROLLER, baudrate=100000)
# Create the IMU driver class object (an instance of the IMU driver class)
imu = BNO055(i2c)

# Configure the IMU's axes to align with Romi's and output units to be radians
imu.config_mode()
imu.configure_axes()
imu.set_units_rad()

# Load the calibration profile from the saved json file
imu_calibration_profile = load_imu_calibration("imu_calibration.json")

# Write the calibration profile to the memory of the IMU
# calibration_writing() automatically puts the IMU in IMU_MODE at the end of its call
imu.calibration_writing(imu_calibration_profile["profile"])
#................................................
#------------------------------------------------


#------------------------------------------------
# Class Instances (Class Objects)

# Temporary Placeholder until I get the updated taskmotor, taskline, and taskchangelane
REMOVE = Cell(0)

#................................................
# Closed Loop Motor Control

# Port
closedloop_port = DiscretePI()
actual_port_pos = Cell(0.0)
# Starboard
closedloop_starboard = DiscretePI()
actual_starboard_pos = Cell(0.0)
#................................................
# Motor State Observers

if USE_OBSERVER:

    from observer import Observer, Ao, Bo

    port_observer = Observer(Ao, Bo)
    starboard_observer = Observer(Ao, Bo)

else:

    port_observer = None
    starboard_observer = None
#................................................

#................................................
# Line Sensor/taskline

line_sensor = LineSensor(Pin.cpu.C5, Pin.cpu.C0, Pin.cpu.B1, Pin.cpu.C1, Pin.cpu.C4, Pin.cpu.B0, Pin.cpu.A7,
                         Pin.cpu.A4, Pin.cpu.A6, Pin.cpu.A1, Pin.cpu.C3, Pin.cpu.A0, Pin.cpu.C2)
task_line = taskline(line_sensor, line_following, stop_continuous, base_velocity, K_line_p, desired_vel_port, desired_vel_starboard,
                 line_centroid, collect_line_array, data_count_line, ROWS_LINE, COLUMNS_LINE, white, black, line_ready, end_check, steering_mode, loop_start, 
                 loop_done, imu, actual_port_pos, actual_starboard_pos, line_event)
#................................................

#................................................
# TaskChangeLane

task_change_lane = TaskChangeLane(imu, change_lane, line_following, end_check, steering_mode, stop_continuous, line_ready,
                                K_change_p, desired_vel_port, desired_vel_starboard, base_velocity, actual_vel_port, actual_vel_starboard)
#................................................

#................................................
# Bump Sensor/taskgarage
bump_starboard = BumpSensor(Pin.cpu.B7, Pin.cpu.H0, Pin.cpu.H1)
bump_port = BumpSensor(Pin.cpu.B15, Pin.cpu.B14, Pin.cpu.B13)
task_garage = TaskGarage(desired_vel_port, desired_vel_starboard, line_following, stop_continuous, steering_mode, garage_start, garage_done, base_velocity,
                         actual_port_pos, actual_starboard_pos, k_garage_p, imu, bump_port, bump_starboard, line_sensor, end_check, white, black, ROMI_LENGTH)
#................................................

#................................................
# TaskCup

task_cup = TaskCup(cup_start, imu, line_following, end_check, steering_mode, k_cup_p, desired_vel_port, desired_vel_starboard, base_velocity, actual_vel_port,
                    actual_vel_starboard, actual_port_pos, actual_starboard_pos, stop_continuous, cup_done)

#................................................

#................................................
# Motor drivers, Encoder drivers, and TaskMotors

# Port
port_motor = MotorDriver(Pin.cpu.B9, Pin.cpu.B8, Pin.cpu.C9, motor_tim, 4)
port_encoder = Encoder(port_encoder_timer, Pin.cpu.B4, Pin.cpu.B5)
port_task_mot = TaskMotor(port_encoder, port_motor, effort_port, closedloop_port, print_flag_port, data_count_port, data_count_continuous_port, 
                          collect_array_continuous_port, ROWS_CONTINUOUS_PORT, COLUMNS_CONTINUOUS, V_sat_port, K_p_port, K_i_port, desired_vel_port, actual_vel_port,
                          V_MAX, V_MIN, PERIOD_PORT, line_following, stop_continuous, line_ready, line_centroid, change_lane, port_observer, USE_OBSERVER,
                          actual_port_pos, cup_start, garage_start, auto_drive)

# Starboard
starboard_motor = MotorDriver(Pin.cpu.B6, Pin.cpu.B12, Pin.cpu.C8, motor_tim, 1)
starboard_encoder = Encoder(starboard_encoder_timer, Pin.cpu.C6, Pin.cpu.C7)
starboard_task_mot = TaskMotor(starboard_encoder, starboard_motor, effort_starboard, closedloop_starboard, print_flag_starboard, data_count_starboard,
                               data_count_continuous_starboard, collect_array_continuous_starboard, ROWS_CONTINUOUS_STARBOARD, COLUMNS_CONTINUOUS, V_sat_starboard,
                               K_p_starboard, K_i_starboard, desired_vel_starboard, actual_vel_starboard, V_MAX, V_MIN, PERIOD_STARBOARD, line_following,
                               stop_continuous, line_ready, line_centroid, change_lane, starboard_observer, USE_OBSERVER, actual_starboard_pos, cup_start, garage_start, auto_drive)
#................................................

#................................................
# TaskUser

if not STANDALONE:

    task_user = TaskUser(print_flag_port, print_flag_starboard, print_flag_both, ROWS_PORT, ROWS_STARBOARD, ser_VCP, desired_vel_port, desired_vel_starboard,
                         K_i_starboard, K_p_starboard, K_i_port, K_p_port, K_line_p, K_change_p, PERIOD_PORT, PERIOD_STARBOARD, PERIOD_TASKUSER, PERIOD_TASKLINE,
                         RUNTIME, COLUMNS, line_following, change_lane, stop_continuous, end_check, base_velocity, collect_line_array,
                         data_count_line, COLUMNS_LINE, ROWS_LINE, cup_start, k_cup_p, garage_start, k_garage_p, cup_done, garage_done)
#................................................
#------------------------------------------------


# Testing Different Cases
def main():

    # Create Generator objects
    port_gen_mot = port_task_mot.run()
    starboard_gen_mot = starboard_task_mot.run()
    taskline_gen = task_line.run()
    taskchangelane_gen = task_change_lane.run()
    taskgarage_gen = task_garage.run()
    taskcup_gen = task_cup.run()
    

    # Task Instance # 1
    # Add the task to the scheduler's task list so that it can be iterated
    cotask.task_list.append(cotask.Task(port_gen_mot, name="Port TaskMotor", priority=3, period=PERIOD_PORT, profile=False))     # the period is in ms

    # Task Instance # 2
    # Add the task to the scheduler's task list so that it can be iterated
    if not STANDALONE:

        task_user_gen = task_user.run()
        cotask.task_list.append(
        cotask.Task(
            task_user_gen,
            name="TaskUser",
            priority=0,
            period=PERIOD_TASKUSER,
            profile=False
        )
    )

    # Task Instance # 3
    # Add the task to the scheduler's task list so that it can be iterated
    cotask.task_list.append(cotask.Task(starboard_gen_mot, name="Starboard TaskMotor", priority=4, period=PERIOD_STARBOARD, profile=False))     # the period is in ms

    # Task Instance # 4
    # Add the task to the scheduler's task list so that it can be iterated
    cotask.task_list.append(cotask.Task(taskline_gen, name = "Taskline", priority = 2, period = PERIOD_TASKLINE, profile = False))

    # Task Instance # 5
    # Add the task to the scheduler's task list so that it can be iterated
    cotask.task_list.append(
    cotask.Task(taskchangelane_gen, name="TaskChangeLane", priority=1, period=PERIOD_TASKCHANGELANE, profile=False)
                            )
    # Task Instance # 6
    cotask.task_list.append(
    cotask.Task(taskgarage_gen, name="TaskGarage", priority = 1, period = PERIOD_TASKGARAGE, profile = False)
                            )
    # Task Instance # 7
    cotask.task_list.append(
    cotask.Task(taskcup_gen, name="TaskCup", priority=1, period=PERIOD_TASKCUP, profile=False)
                            )

    # try:
    #     while True:

    #         # Run the scheduler which will call 'next()' on each task when it
    #         #   needs to be dispatched
    #         cotask.task_list.pri_sched()
                
    # except KeyboardInterrupt:
    #     # Cleanup/shutdown code
    #     port_motor.disable()
    #     starboard_motor.disable()
    #     print(cotask.task_list.profile())

    # # cleanup code in case an error or something else other than KeyboardInterrupt happens
    # finally:
    #     # Cleanup/shutdown code
    #     port_motor.disable()
    #     starboard_motor.disable()
    #     print(cotask.task_list)

    # try:
    #     while True:
    #         cotask.task_list.pri_sched()

    # except KeyboardInterrupt:
    #     pass

    # finally:
    #     port_motor.disable()
    #     starboard_motor.disable()
    #     print("Motors disabled.")

    #................................................
    # Task Instance # 8: Autonomous Supervisor
    if STANDALONE:

        stop_continuous.value = 1
        task_auto = TaskAuto(line_following, line_ready, change_lane,
                             stop_continuous, end_check, steering_mode,
                             line_event, base_velocity, desired_vel_port,
                             desired_vel_starboard, actual_port_pos,
                             actual_starboard_pos, START_DELAY, START_VELOCITY,
                             garage_start, garage_done, cup_start, cup_done,
                             loop_start, loop_done, imu, auto_drive)

        cotask.task_list.append(
            cotask.Task(task_auto.run(), name="TaskAuto", priority=0,
                        period=PERIOD_TASKAUTO, profile=False)
        )

    try:

        while True:

            cotask.task_list.pri_sched()

    except KeyboardInterrupt:
        pass

    finally:

        port_motor.disable()
        starboard_motor.disable()

if __name__ == "__main__":                            # If the name of the file being run is main, then run the function main

     main()
