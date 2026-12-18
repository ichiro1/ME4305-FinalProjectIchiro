# Imports

# Import the Motor and Encoder driver files
from ME4305_Motor_Class_Stout_Gutierrez import MotorDriver
from ME4305_Encoder_Class_Stout_Gutierrez import Encoder
# Other imports
from pyb import Pin, Timer
from time import ticks_ms, ticks_diff

# Setup/Initialization

# Motors

# motor timer
motor_tim = Timer(4, freq=20000)        # Timer 4 with a frequency of 20,000 Hz

# Port Motor
port_motor = MotorDriver(Pin.cpu.B9, Pin.cpu.B8, Pin.cpu.C9, motor_tim, 4)       # the 4 in this means channel 4 (motor_tim already set the timer number)

# Starboard Motor
starboard_motor = MotorDriver(Pin.cpu.B6, Pin.cpu.A7, Pin.cpu.A6, motor_tim, 1)  # the 1 in this means channel 1 (motor_tim already se the timer number)

# Encoders

# Port Encoder
port_encoder = Encoder(3, Pin.cpu.B4, Pin.cpu.B5)                # uses timer number 3

# Starboard Encoder
starboard_encoder = Encoder(2, Pin.cpu.A0, Pin.cpu.A1)           # uses timer number 2

last_time = ticks_ms()                                           # initializes last_time() to whatever the current time is when the code first runs
                                                                 # ticks_ms() expresses the value in milliseconds

# Testing Different Cases

# Enable both motors
port_motor.enable()
starboard_motor.enable()

# Initialize end timer
end_timer_init = ticks_ms()                                      # gets the current ticks value of the end_timer



# Both motors forward and with varying speed
while True:
    full_timer = 3_000 # ms
    current_time = ticks_ms()
    
    # Update() Loop
        
    if ticks_diff(current_time, last_time) >= 100:         # value the time is compared to needs to be in milliseconds (1 sec = 1_000 milliseconds)
                                                                     # needs to run at least every 5.4 seconds, but do 1 second at first just to be safe
        last_time = current_time                                 # set last_time equal to the current time for the next update() call
    
        port_encoder.update()                                    # call update() so that it will run and check for encoder overflow or underflow on both the
        starboard_encoder.update()                               #    port and starboard encoders

    # Set effort
    port_motor.set_effort(10)
    starboard_motor.set_effort(25)

    # get position
    port_encoder_position = port_encoder.get_position()
    print("Port Encoder Position: ", port_encoder_position)

    starboard_encoder_position = starboard_encoder.get_position()
    print("Starboard Encoder Position: ", starboard_encoder_position)

    # get velocity
    port_encoder_velocity = port_encoder.get_velocity()
    print("Port Encoder Velocity: ", port_encoder_velocity)

    starboard_encoder_velocity = starboard_encoder.get_velocity()
    print("Starboard Encoder Velocity: ", starboard_encoder_velocity)

    end_timer = ticks_ms() - end_timer_init             # makes it so end_timer is the difference between the two timer ticks values
                                                            #   from when the while loop starts to when it needs to end
    if ticks_diff(full_timer, end_timer) <=0:
    
            end_timer_init += 3_000                        # add 3_000 ms to end timer so it is reset for next loop
            
            break                                           # exit while loop after turning both motors off

#------ Old method between dashes, keeping for notes
#port_motor.set_effort(20)
#starboard_motor.set_effort(40)

#pyb.delay(3_000)

#end_timer_init = ticks_ms()                                      # gets the current ticks value of the end_timer and then all the
                                                                  #   while loops would start
#------



# Port motor forward and Starboard motor reverse and with varying speed
while True:
    full_timer = 3_000 # ms
    current_time = ticks_ms()
    
    # Update() Loop
        
    if ticks_diff(current_time, last_time) >= 100:         # value the time is compared to needs to be in milliseconds (1 sec = 1_000 milliseconds)
                                                                     # needs to run at least every 5.4 seconds, but do 1 second at first just to be safe
        last_time = current_time                                 # set last_time equal to the current time for the next update() call
    
        port_encoder.update()                                    # call update() so that it will run and check for encoder overflow or underflow on both the
        starboard_encoder.update()                               #    port and starboard encoders

    # Set effort
    port_motor.set_effort(40)
    starboard_motor.set_effort(-15)

    # get position
    port_encoder_position = port_encoder.get_position()
    print("Port Encoder Position: ", port_encoder_position)

    starboard_encoder_position = starboard_encoder.get_position()
    print("Starboard Encoder Position: ", starboard_encoder_position)

    # get velocity
    port_encoder_velocity = port_encoder.get_velocity()
    print("Port Encoder Velocity: ", port_encoder_velocity)
    
    starboard_encoder_velocity = starboard_encoder.get_velocity()
    print("Starboard Encoder Velocity: ", starboard_encoder_velocity)

    end_timer = ticks_ms() - end_timer_init             # makes it so end_timer is the difference between the two timer ticks values
                                                            #   from when the while loop starts to when it needs to end
    if ticks_diff(full_timer, end_timer) <=0:
    
            end_timer_init += 3_000                        # add 3_000 ms to end timer so it is reset for next loop
            
            break                                           # exit while loop after turning both motors off



# Port motor reverse and Starboard motor forward and with varying speed
while True:
    full_timer = 3_000 # ms
    current_time = ticks_ms()
    
    # Update() Loop
        
    if ticks_diff(current_time, last_time) >= 1_000:         # value the time is compared to needs to be in milliseconds (1 sec = 1_000 milliseconds)
                                                                     # needs to run at least every 5.4 seconds, but do 1 second at first just to be safe
        last_time = current_time                                 # set last_time equal to the current time for the next update() call
    
        port_encoder.update()                                    # call update() so that it will run and check for encoder overflow or underflow on both the
        starboard_encoder.update()                               #    port and starboard encoders

    # Set effort
    port_motor.set_effort(-40)
    starboard_motor.set_effort(15)

    # get position
    port_encoder_position = port_encoder.get_position()
    print("Port Encoder Position: ", port_encoder_position)
    
    starboard_encoder_position = starboard_encoder.get_position()
    print("Starboard Encoder Position: ", starboard_encoder_position)

    # get velocity
    port_encoder_velocity = port_encoder.get_velocity()
    print("Port Encoder Velocity: ", port_encoder_velocity)
    
    starboard_encoder_velocity = starboard_encoder.get_velocity()
    print("Starboard Encoder Velocity: ", starboard_encoder_velocity)

    end_timer = ticks_ms() - end_timer_init             # makes it so end_timer is the difference between the two timer ticks values
                                                            #   from when the while loop starts to when it needs to end
    if ticks_diff(full_timer, end_timer) <=0:
    
            end_timer_init += 3_000                        # add 3_000 ms to end timer so it is reset for next loop
            
            break                                           # exit while loop after turning both motors off


    
# Both motors reverse and with varying speed
while True:
    full_timer = 10_000 # ms
    current_time = ticks_ms()
    
    # Update() Loop
        
    if ticks_diff(current_time, last_time) >= 1_000:         # value the time is compared to needs to be in milliseconds (1 sec = 1_000 milliseconds)
                                                                     # needs to run at least every 5.4 seconds, but do 1 second at first just to be safe
        last_time = current_time                                 # set last_time equal to the current time for the next update() call
    
        port_encoder.update()                                    # call update() so that it will run and check for encoder overflow or underflow on both the
        starboard_encoder.update()                               #    port and starboard encoders

    # Set effort
    port_motor.set_effort(-30)
    starboard_motor.set_effort(-55)

    # get position
    port_encoder_position = port_encoder.get_position()
    print("Port Encoder Position: ", port_encoder_position)
    
    starboard_encoder_position = starboard_encoder.get_position()
    print("Starboard Encoder Position: ", starboard_encoder_position)

    # get velocity
    port_encoder_velocity = port_encoder.get_velocity()
    print("Port Encoder Velocity: ", port_encoder_velocity)
    
    starboard_encoder_velocity = starboard_encoder.get_velocity()
    print("Starboard Encoder Velocity: ", starboard_encoder_velocity)

    end_timer = ticks_ms() - end_timer_init             # makes it so end_timer is the difference between the two timer ticks values
                                                            #   from when the while loop starts to when it needs to end
    if ticks_diff(full_timer, end_timer) <=0:
    
            end_timer_init += 10_000                        # add 3_000 ms to end timer so it is reset for next loop
            
            break                                           # exit while loop after turning both motors off


       
# Duty cycle is 0 when each motor is enabled after being disabled
while True:
    full_timer = 3_000 # ms
    current_time = ticks_ms()
    
    # Update() Loop
        
    if ticks_diff(current_time, last_time) >= 100:         # value the time is compared to needs to be in milliseconds (1 sec = 1_000 milliseconds)
                                                                     # needs to run at least every 5.4 seconds, but do 1 second at first just to be safe
        last_time = current_time                                 # set last_time equal to the current time for the next update() call
    
        port_encoder.update()                                    # call update() so that it will run and check for encoder overflow or underflow on both the
        starboard_encoder.update()                               #    port and starboard encoders

    # disable port motor
    port_motor.disable()

    # set Duty Cycle for port motor to 0
    port_motor.set_effort(0)

    pyb.delay(500)            # delay a quarter of a second

    # enable port motor to see if it starts spinning
    port_motor.enable()

    # disable starboard motor
    starboard_motor.disable()

    # set Duty Cyle for starboard motor to 0
    starboard_motor.set_effort(0)

    pyb.delay(500)            # delay for a quarter of a second

    # enable starboard motor to see if it starts spinning
    starboard_motor.enable()

    # get position
    port_encoder_position = port_encoder.get_position()
    print("Port Encoder Position: ", port_encoder_position)
    
    starboard_encoder_position = starboard_encoder.get_position()
    print("Starboard Encoder Position: ", starboard_encoder_position)

    # get velocity
    port_encoder_velocity = port_encoder.get_velocity()
    print("Port Encoder Velocity: ", port_encoder_velocity)
    
    starboard_encoder_velocity = starboard_encoder.get_velocity()
    print("Starboard Encoder Velocity: ", starboard_encoder_velocity)

    end_timer = ticks_ms() - end_timer_init             # makes it so end_timer is the difference between the two timer ticks values
                                                            #   from when the while loop starts to when it needs to end
    if ticks_diff(full_timer, end_timer) <=0:
    
            end_timer_init += 3_000                        # add 3_000 ms to end timer so it is reset for next loop
            
            break                                           # exit while loop after turning both motors off


# Turn off both motors
while True:
    port_motor.disable()
    starboard_motor.disable()
