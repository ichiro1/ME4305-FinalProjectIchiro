

class ClosedLoop:

    def __init__(self):

        # Attributes                 
        self._accumulated_error = 0        # rad/s
        self._I_k = 0                      # rad        

    # Compare the setpoint (reference value) and the actual value and calculate the error
    def compare(self, setpoint: float, actual_measurement: float):

        self._setpoint = setpoint    # Units
        self._actual_measurement = actual_measurement      # Units

        # Units
        self._error = self._setpoint - self._actual_measurement

    # Run proportional control
    def proportional_control(self, K_p: float):

        self._K_p = K_p

        # V       = Units       * V/(Units)
        self._a_p = self._error * self._K_p

    # Run integral control
    def integral_control(self, K_i: float, V_MAX: float, V_MIN: float, PERIOD: float):

        self._K_i = K_i
        self._V_MAX = V_MAX                 # V
        self._V_MIN = V_MIN                 # V
        self._PERIOD = PERIOD               # ms (this is the period that the tasks run at and then this can be used instead of delta t from 
                                            # the photo on 10/12 at 6:27pm)

        #................................................
        # Anti-windup
        # Check what integral error would be

        # Set dummy variables
        error = self._error
        accumulated_error = self._accumulated_error
        a_p = self._a_p

        # Run dummy integral error check
        accumulated_error += error
        I_k = accumulated_error * self._PERIOD * (1/1000)
        a_i = I_k * self._K_i
        a = a_i + a_p

        # Check if voltage that would be requested is above the maximum
        if a > self._V_MAX:

            # Check if the error is negative, and if so add the error to accumulated error
            if error < 0:
                self._accumulated_error += self._error

            # If its negative don't integrate because it would be adding error that would make the 
            # accumulated error more than the voltage could continue to increase
            
        # Check if voltage that would be requested is below the minimum
        elif a < self._V_MIN:

            # Check if the error is positive, and if so add the error to accumulated error
            if error > 0:
                self._accumulated_error += self._error

            # If its positive don't integrate because it would be adding error that would make the 
            # accumulated error less than the voltage could continue to decrease
        
        # Otherwise the voltage that would be requested is within the limits
        else:
            # Add the error to the accumulated error because its within limits
            self._accumulated_error += self._error
        #................................................

        # Units * s = (   Units             *   ms         * (s/ms)  )
        self._I_k = self._accumulated_error * self._PERIOD * (1/1000)

        # V       = rad *  V/rad
        self._a_i = self._I_k * self._K_i

    # Sums the voltages called by each of P, I, and D and then perform a saturation check on that value
    def sum_PID_output(self, V_MAX: float, V_MIN: float):

        self._V_MAX = V_MAX                 # V
        self._V_MIN = V_MIN                 # V

        #  V    =   V       +    V
        self._a = self._a_p + self._a_i

        self._V_sat = min(self._V_MAX, max(self._V_MIN, self._a))   # V
        
        return self._V_sat   # V  

    # Reset the controller so that the accumulated error is reset
    def reset(self):
        self._accumulated_error = 0
        self._I_k = 0
        self._a_i = 0

class DiscretePI:

    def __init__(self):

        self._I_k = 0.0
        self._error = 0.0
        self._u_req = 0.0
        self._u_sat = 0.0
        self._residual = 0.0

    def reset(self):

        self._I_k = 0.0
        self._error = 0.0
        self._u_req = 0.0
        self._u_sat = 0.0
        self._residual = 0.0

    def update(self, setpoint, observer_vel, K_p,
               K_i_descrete, V_MAX, V_MIN):

        self._desired_vel = setpoint
        self._observer_vel = observer_vel
        self._K_p = K_p
        self._K_i_descrete = K_i_descrete
        self._V_MAX = V_MAX
        self._V_MIN = V_MIN

        self._error = setpoint - observer_vel

        self._u_req = (
            K_p * self._error
            + K_i_descrete * self._I_k
        )

        self._u_sat = min(
            self._V_MAX,
            max(self._V_MIN, self._u_req)
        )

        self._residual = self._u_req - self._u_sat

        if self._residual * self._error <= 0.0:
            self._I_k += self._error

        return self._u_sat

    def get_integral(self):
        return self._I_k

    def get_residual(self):
        return self._residual