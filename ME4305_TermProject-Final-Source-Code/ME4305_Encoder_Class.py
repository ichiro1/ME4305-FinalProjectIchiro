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

from time import ticks_ms, ticks_diff   # Use to get dt value in update() - this is a build in method in python where for the timer that counts the time, it
                                        #   automatically fixes that wrap around by using ticks_diff(end, start) when start = ticks_ms() and then code runs and then
                                        #   end = ticks_ms() and then code runs
from pyb import Pin, Timer              # imports Pin and Timer so that Pin and Timer objects can be created
#------------------------------------------------

# NOTES:
#   - if you write self. before a variable, it will stay logged/survive after that function call runs. i.e. if you do update() then the values for self.something
#      will stay in self.something until its changed (so you could use it again in the next update), but if you just make a variable called delta inside the
#      function, then once the function is done running (one the update that was called runs), then that value will no longer be stored for next time in t a variable
#      called delta
#   - Its good to use underscores _ in front of variables inside classes so you know that they stay in the class/are only for what's inside the class

class Encoder:
    '''A quadrature encoder decoding interface encapsulated in a Python class'''

    def __init__(self, tim_number: int, chA_pin: Pin, chB_pin: Pin):  
    # ^^ Makes it so timer number is passed in because the period number will be set inside the
    # class  
    # Also makes it so that the channel A and B pins can be passed in so the Timer object will
    # know what pins to use as the inputs so it knows when to set each channel high or low       
    
    #................................................
    # Below was all old notes from my understanding but I think it's good to keep as a reference (at least for now) - 9/15/2026
    #def __init__(self, tim: Timer, chA_pin: Pin, chB_pin: Pin):              # tim will be set by a enc_tim = Timer(channel number, period=number) that is the hardware 
                                                                             #   timer that will go up, down, or stay the same based on the outputs from channel A and B,
                                                                             #   and then the period value will determine how high it counts (the AR value) before it 
                                                                             #   resets (in this case the period is the max value (AR value)) and not necessarily the
                                                                             #   amount of time that passes inbetween each identical waveform (and in this case the 
                                                                             #   waveforms aren't even necessarily consistent anyways because it's tracking movement)
                                                                             #   and then in the Encoder() call it will have to be
                                                                             #   Encoder(pmw_timer, Pin.cpu.XY (for channel A), Pin.cpu.XY (for channel B)) where
                                                                             #   each of the channel output pins will be the ones the encoder wires are plugged into
    # Old notes ^ finish
    #................................................
        
        #................................................
        ''' Encoder Specific Attributes''' 

        #    ^ these will work for both the Port and Starbaord Encoders

        # Make attributes
        # ^ need to add attributes that can be the mini variables inside this class that can be set to different values and then those values used between the
        #   different funciton definitions in the class    
        # ^ The timer number and Pin.cpu.XY passed in will be used in the attributes
        
        # initialize the AR 
        self._AR = 65535 
        #65535     for some reason it's saying 65535 is too large a period even though it's 2^16 - 1                    
        # period of a 16 bit counter and also works for a 32 bit counter, so this should always work for the microcontrollers
        #   we'll use and therefore it can be hardcoded in

        # The first line is defining the attribute (self._enc_tim) that stores the micropython timer object defined by Timer(tim_number, period=self._AR)
        self._enc_tim = Timer(tim_number, period=self._AR, prescaler = 0)   
        # build the timer with the timer number that was passed in and period that is preset inside this class
        # Also added a prescaler = 0 so that my period of 65535 would work
        # ^^ don't need to do pyb.Timer() because you aleady did "from pyb import Timer" above and not just "import pyb"
              
        # Once this is created, the channels of that timer need to be configured so that they can be used to read the encoder output (the input to the two pins is
        # the output of each respective encoder channel)
        # ^ this happens by the next two lines which say that the channel A pin (chA_pin) is encoder channel 1 that functions as an AB input, and the channel B pin
        # (chB_pin) is encoder channel 2 that also functions as AB input and they are both part of the micropython timer object stored in the attribute self._enc_tim
        self._enc_tim.channel(1, pin=chA_pin, mode=Timer.ENC_AB)      
        # now the Timer object knows to set the channel 1 timer high or low based on the output from this channel 1 pin
        self._enc_tim.channel(2, pin=chB_pin, mode=Timer.ENC_AB)      
        # same as above but for channel 2
        #................................................

        #................................................
        '''Initializes an Encoder object'''
        
        # initialize all the count and delta variables to be zero 
        self._count = 0    
        # I don't think self._count will really have to be initialized to 0 because the first thing update() does is go get this value, so even on
        # startup, before anything else is done, this value will be found
        
        # self._delta is the change in encoder count between last two updates in encoder ticks
        self._delta = 0  

        # self._delta_rad is the change in encoder count between the last two updates in radians
        self._delta_rad = 0        

        # sets the self._last_count to whatever conter position the encoder is currently at so that the first delta will be correct
        self._last_count = self._enc_tim.counter()        
                                                          
        # initialize the position variables

        # self._position is the total accumulated position of the encoder in encoder ticks
        self._position = 0                               
        self._position_rad = 0       
        # ^^the total accumulated position of the encoder in radians                      

        # initilize the change in time variables 
        # Added an if self._dt = 0 return 0 so the divide by zero error will be handled that way

        # self._dt is the amount of time between last two updates (the change in time)
        self._dt = 0

        # same initialization as self._dt but just the units are seconds
        self._dt_sec = 0

        # gets the "previous" time as the current time for when ticks_diff() is used in the update() def
        self._last_time = ticks_ms()                      
        #................................................

    #------------------------------------------------
    def update(self):
        '''Runs one update step on the encoder's timer counter to keep
           track of the change in count and check for counter reload'''
        
        # One for current hardware timer count
        # gets the current encoder timer (hardware timer) counter value
        self._count = self._enc_tim.counter()             

        # One for delta = count - last_count
        # this does the delta calulation
        self._delta = self._count - self._last_count      

        # One for last hardware timer count
        # sets the last count value to be the same as what was just recorded so its ready to go for the next update
        # and this order of the last count being stored after the current count makes it so on initialization when
        # last count will be equal to zero, the delta will be the same as the current count       
        self._last_count = self._count     

        # check for overflow (when the counter will go above AR and drop to zero + however much it would have gone over
        # AR by, so self._delta will be -(AR+1) + that small overflow, which means that if the self._delta value will
        # be less than half of -(AR+1) then we know that it overflowed and need to fix the self._delta value by adding
        # AR+1 back to it so that all that is left in self._delta is however much it increased by before hitting the
        # AR value + whatever that small overflow was. And now the delta ix fixed and it can keep going forward and 
        # adapting to new self._delta values)
        if self._delta < -(self._AR+1)/2:    

            self._delta += self._AR+1

        # check for underflow (basically the same thing as above but it will go under and all the signs from above will
        #   be flipped)
        elif self._delta > (self._AR+1)/2:                

            self._delta -= self._AR+1

        self._delta = -self._delta #Added to theoretically reverse encoder direction

        # adds the fixed or already good delta value to the position value
        self._position += self._delta   
                          

        # Find the change in time
        self._current_time = ticks_ms()                   # gets current time in msec

        # does self._current_time - self._last_time and then handles any wrap around within the function
        # ticks_diff(), and then self._last_time is intitialized with ticks_ms() so that there is a 
        # starting value to the time (although maybe that can just be 0)
        self._dt = ticks_diff(self._current_time, self._last_time)   

        # This sets self._last_time to be equal to what was just self._current_time so that that is the new end value
        # I don't know, but I think there's a small enough gap inbetween when this code runs that the small amount of
        # time that passes between self._current_time = ticks_ms() and self._last_time = self._current_time is 
        # insignificant
        self._last_time = self._current_time  
    #------------------------------------------------            
            
    #------------------------------------------------
    def get_position(self):
        '''Returns the most recently updated value of position as determined
           within the update() method'''

        # 1440 encoder ticks = 1 revolution of the wheel
        # self.position is already in total encoder ticks of travel when get_position uses it
        # wheel outside diameter is 70 mm 
        # Plots look like they want to output position in radians
        # 2*pi radians = 1 revolution
        
        # converts self._position from encoder ticks to radians and the stores it in self._position_rad
        self._position_rad = (self._position / 1440) * 2 * 3.141592653589793             
        #     rad          = encoder ticks * (1 rev / 1440 encoder ticks) *(2* pi rad / 1 rev)
        
        # returns the angular position of the encoder in radians
        return self._position_rad  
    #------------------------------------------------                           
    
    #------------------------------------------------
    def get_velocity(self):
        '''Returns a measure of velocity using the the most recently updated
           value of delta as determined within the update() method'''

        # Check and prevent divide by zero error (when get_velocity is called but update() hasn't been called yet so self._dt = 0)
        if self._dt == 0:
            # return zero angular velocity if a change in time hasn't been recoreded yet
            # return immediately exits the function, so if this case happens none of the
            #   code below return 0 will run this time around
            return 0                                                                   

        # self._delta is in encoder ticks
        # Convert units from encoder ticks to radians
        self._delta_rad = (self._delta / 1440) * 2 * 3.141592653589793       

        # Convert units from msec to sec (the time on plots is recored in ms but the angular velocity is recorded in rad/s)
        self._dt_sec = self._dt / 1000       

        # returns the angular velocity of the encoder in rad/s
        return self._delta_rad/self._dt_sec 
    #------------------------------------------------                                           
    
    #------------------------------------------------
    def zero(self):
        '''Sets the present encoder position to zero and causes future updates
           to measure with respect to the new zero position'''

        # Does not set self._delta or self._delta_rad to zero because then that would mess up the first new velocity reading if Romi was zeroed while moving and
        #   then if delta was set to zero, it would return a slower velocity than how fast Romi is actually moving

        # sets current encoder position to zero
        self._position = 0           

        #???
        # self._position is independent of the count and last_count, so does it matter if those get reset or not if they're good to go and just keep calculating the 
        #   delta correctly?
        #???
        #~~~
        # Yes, this is because we also want the velocity reading to be zeroed, and if last_count isn't reset then it could be using a wrong time value
        # for the first velocity measurement
        #~~~

        # make it so that the delta's will now be zero'd to the same position and the delta's will be referenced to
        #   this new self._last_count
        self._last_count = self._enc_tim.counter()     
    #------------------------------------------------    

#------------------------------------------------
# What is below is just to test that these are working

# Code in the following block will run when this file is run as a script, but not when used as a module in other files.
if __name__ == "__main__":

    tim_num_port = 3                                             # set the timer number so that only the timer number is passed in and the period is already set to be
    tim_num_star = 2                                                       
                                                            #   65535
    port_encoder = Encoder(tim_num_port, Pin.cpu.B4, Pin.cpu.B5)
    starboard_encoder = Encoder(tim_num_star, Pin.cpu.A0, Pin.cpu.A1)

    #enc_tim = Timer(2, period=65535)                       # sets the timer number and AR value (the period)
    #port_encoder = Encoder(enc_tim, Pin.cpu.B4, Pin.cpu.B5)
    #starboard_encoder = Encoder(enc_tim, Pin.cpu.A0, Pin.cpu.A1)

    # add the update() loop that counts faster than some proportion of the AR value
    # !!!

    # !!!

    # get position
    port_encoder_position = port_encoder.get_position()
    print(port_encoder_position)

    star_encoder_position = starboard_encoder.get_position()
    print(star_encoder_position)

    # get velocity
    port_encoder.get_velocity()
    starboard_encoder.get_velocity()
#------------------------------------------------