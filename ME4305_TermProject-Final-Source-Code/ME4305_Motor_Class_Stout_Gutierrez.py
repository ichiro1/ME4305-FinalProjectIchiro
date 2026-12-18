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

from pyb import Pin, Timer, delay  
# imports Pin and Timer so that Pin and Timer objects can be created                                     

class MotorDriver:

    def __init__(self, pwm_pin: Pin, dir_pin: Pin,                 
                 enable_pin: Pin, tim: Timer, chan: int):  
    # def defines a function, and in this case __init__ always runs whenerver the MotorDriver class
    # is called which makes all the things inside __init__() "real" or like exist as the options for
    # the recipes        
    # all of the pwm_pin: Pin , etc. are saying create a Pin object named pwm_pin to be used inside of
    # this recipe, and the same goes with the tim: Timer being a Timer object
    # chan: int means that the channel input is expecting an integer, and this is making it so that we
    # can't accidentally put a number in that isn't an integer and then its a bug we can't find because
    # it's not technically wrong, but a non-integer channel doesn't exist, so its calling a channel that
    # doesn't exist

        # Store a copy of each input parameter as an attribute
        # Makes it so that there is an attribute for each of the input parameters
        self._dir_pin = Pin(dir_pin, mode=Pin.OUT_PP)             
        self._enable_pin = Pin(enable_pin, mode=Pin.OUT_PP)
        self._pwm_chan = tim.channel(chan,
                                     pin=pwm_pin,
                                     mode=Timer.PWM,
                                     pulse_width_percent=0)
                                              
    def enable(self):
        self._enable_pin.high()
        
    def disable(self):
        self._enable_pin.low()
        
    def set_effort(self, effort: float):                           
        # it doesn't need :float, that is just a hint for the user

        # the sign of the effort should be used to choose the direciton and set the dir_pin low() or high()
        # Low for the direction pin is forward and high for the direction pin is reverse because we are using the Option 2 motor driver modulation settings from
         
        if effort >= 0:
            # Effort is positive therefore is commanding to go forwards, so dir Pin should be set low
            self._dir_pin.low()                                    

        else:
            # Effort is negative therefore is commanding to go backwards, so dir Pin should be set high
            self._dir_pin.high()                                   

        # then the _pwm_chan should use the absolute value of that effort (that could be negative or positive) to set the pulse width percent

        self._pwm_chan.pulse_width_percent(abs(effort))          

#------------------------------------------------
# What is below is just to test that these are working

# Code in the following block will run when this file is run as a script, but not when used as a module in other files.
if __name__ == "__main__":

    # Both motors can use the same timer but different channels
    # sets the timer object and the frequency
    pwm_tim = Timer(4, freq=20_000)                                
    port_motor = MotorDriver(Pin.cpu.B9, Pin.cpu.B8, Pin.cpu.C9, pwm_tim, 4)
    # each of the order of the things inside MotorDriver() define the ingredients
    # that are actually used in these recipe places. So maybe one time for the
    # chocolate it's vanilla and another time its dark or regular chocolate; you
    # would specify that here in it's corresponding place inside MotorDriver()     
    #       
    starboard_motor = MotorDriver(Pin.cpu.B6, Pin.cpu.A7, Pin.cpu.A6, pwm_tim, 1)
    
    port_motor.enable()
    starboard_motor.enable()
    
    port_motor.set_effort(10)
    starboard_motor.set_effort(-10)

    # delay for 5 seconds
    delay(5000)                                                                        

    # then add the thing that turns the motors off so that they don't just stay running forever

    port_motor.disable()
    starboard_motor.disable()
#------------------------------------------------


