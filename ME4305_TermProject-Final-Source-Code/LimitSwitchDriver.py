from pyb import Pin, Timer                                         # imports Pin and Timer so that Pin and Timer objects can be created
# maybe need to add an import pyb for the pyb.delay()

class LimitSwitchDriver:

    def __init__(self, pwm_pin: Pin, dir_pin: Pin, leftSideHit, rightSideHit, limitHit,                 # def defines a function, and in this case __init__ always runs whenerver the MotorDriver class
                                                                   #   is called which makes all the things inside __init__() "real" or like exist as the options for
                                                                   #   the recipes
                 enable_pin: Pin, tim: Timer, chan: int):          # all of the pwm_pin: Pin , etc. are saying create a Pin object named pwm_pin to be used inside of
                                                                   #   this recipe, and the same goes with the tim: Timer being a Timer object
                                                                   # chan: int means that the channel input is expecting an integer, and this is making it so that we
                                                                   #   can't accidentally put a number in that isn't an integer and then its a bug we can't find because
                                                                   #   it's not technically wrong, but a non-integer channel doesn't exist, so its calling a channel that
                                                                   #   doesn't exist

        # Store a copy of each input parameter as an attribute
        self._dir_pin = Pin(dir_pin, mode=Pin.OUT_PP)              # Makes it so that there is an attribute for each of the input parameters

        self.leftSideHit = leftSideHit
        self.rightSideHit = rightSideHit
        
#---------------------------------------------------
        #EDIT LATER. Use this def enable and disable?
        self.limit_hit = limit_hit
                                              
    def enable(self):
        self._enable_pin.low()
        self.limit_hit - True
        
    def disable(self):
        self._enable_pin.high()
        self.limit_hit = False     
        

# Code in the following block will run when this file is run as a script, but not when used as a module in other files.
if __name__ == "__main__":
    # Both motors can use the same timer but different channels
    pwm_tim = Timer(3, freq=20_000)                                # sets the timer object and the frequency
               # each of the order of the things inside MotorDriver() define the ingredients
                                                                                       #   that are actually used in these recipe places. So maybe one time for the
                                                                                       #   chocolate it's vanilla and another time its dark or regular chocolate; you
                                                                                       #   would specify that here in it's corresponding place inside MotorDriver()
    bumpDetectionLeft = LimitSwitchDriver(Pin.cpu.B13, Pin.cpu.B14, Pin.cpu.B15)
    bumpDetectionRight = LimitSwitchDriver(Pin.cpu.H1, Pin.cpu.H0, Pin.cpu.B7)
    
    
    bumpDetectionRight.enable()
    bumpDetectionLeft.enable()
    
    pyb.delay(5000)                                                                        # delay for 5 seconds

    # then add the thing that turns the motors off so that they don't just stay running forever

    bumpDetectionRight.disable()
    bumpDetectionLeft.disable()



    if BMP1 == True or BMP2 == True or BMP3 == True:
        self.leftSideHit == True
    else
        self.leftSideHit == False

    if BMP4 == True or BMP4 == True or BMP5 == True:
        self.rightSideHit == True
    else
        self.rightSideHit == False