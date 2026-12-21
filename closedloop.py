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

class ClosedLoop:

    #------------------------------------------------
    def __init__(self):

        #................................................
        # Attributes          
        self._accumulated_error = 0        # rad/s
        self._I_k = 0                      # rad        

    #------------------------------------------------
    def compare(self, setpoint: float, actual_measurement: float):

        #................................................
        # Attributes
        self._setpoint = setpoint    
        self._actual_measurement = actual_measurement  
        self._error = self._setpoint - self._actual_measurement

    #------------------------------------------------
    def proportional_control(self, K_p: float):

        self._K_p = K_p
        self._a_p = self._error * self._K_p

    #------------------------------------------------
    def integral_control(self, K_i: float, V_MAX: float, V_MIN: float, PERIOD: float):

        #................................................
        # Integral Attributes
        self._K_i = K_i
        self._V_MAX = V_MAX                 # V
        self._V_MIN = V_MIN                 # V
        self._PERIOD = PERIOD               # ms 

        #................................................
        # Anti Wind-up

        error = self._error
        accumulated_error = self._accumulated_error
        a_p = self._a_p

        accumulated_error += error
        I_k = accumulated_error * self._PERIOD * (1/1000)
        a_i = I_k * self._K_i
        a = a_i + a_p

        #................................................
        # Check for Voltage Saturation (MAX)
        if a > self._V_MAX:

            if error < 0:
                self._accumulated_error += self._error

        #................................................    
        # Check for Voltage Saturaiton (MIN)
        elif a < self._V_MIN:

            if error > 0:
                self._accumulated_error += self._error

        #................................................
        # Check for Voltage Within Limit
        else:
            self._accumulated_error += self._error

        #................................................    
        self._I_k = self._accumulated_error * self._PERIOD * (1/1000)

        self._a_i = self._I_k * self._K_i

    #------------------------------------------------
    def sum_PID_output(self, V_MAX: float, V_MIN: float):

        self._V_MAX = V_MAX                 # V
        self._V_MIN = V_MIN                 # V

        self._a = self._a_p + self._a_i

        self._V_sat = min(self._V_MAX, max(self._V_MIN, self._a))   # V
        
        return self._V_sat   # V  

    #------------------------------------------------
    def reset(self):
        self._accumulated_error = 0
        self._I_k = 0
        self._a_i = 0

#------------------------------------------------
class DiscretePI:

    #------------------------------------------------
    def __init__(self):

        #................................................
        # Initialize Variables
        self._I_k = 0.0
        self._error = 0.0
        self._u_req = 0.0
        self._u_sat = 0.0
        self._residual = 0.0

    #------------------------------------------------
    def reset(self):

        #................................................
        # Reset Variables
        self._I_k = 0.0
        self._error = 0.0
        self._u_req = 0.0
        self._u_sat = 0.0
        self._residual = 0.0

    #------------------------------------------------
    def update(self, setpoint, observer_vel, K_p, K_i_descrete, V_MAX, V_MIN):
        
        #................................................
        # Controller Attributes
        self._desired_vel = setpoint
        self._observer_vel = observer_vel
        self._K_p = K_p
        self._K_i_descrete = K_i_descrete
        self._V_MAX = V_MAX
        self._V_MIN = V_MIN

        #................................................
        # Observer Equations
        self._error = setpoint - observer_vel
        self._u_req = (K_p * self._error+ K_i_descrete * self._I_k)
        self._u_sat = min(self._V_MAX, max(self._V_MIN, self._u_req))
        self._residual = self._u_req - self._u_sat

        #................................................
        if self._residual * self._error <= 0.0:
            self._I_k += self._error

        return self._u_sat

    #------------------------------------------------
    def get_integral(self):
        return self._I_k

    #------------------------------------------------
    def get_residual(self):
        return self._residual
        