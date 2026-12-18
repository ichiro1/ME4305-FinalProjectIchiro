from pyb import Pin, Timer                                         # imports Pin and Timer so that Pin and Timer objects can be created
# maybe need to add an import pyb for the pyb.delay()

class BumpSensor:

    def __init__(self, switch_1: Pin, switch_2: Pin, switch_3: Pin):

        #................................................
        # Driver attributes for pins

        self._switch_1 = Pin(switch_1, mode = Pin.IN, pull = Pin.PULL_UP)
        self._switch_2 = Pin(switch_2, mode = Pin.IN, pull = Pin.PULL_UP)
        self._switch_3 = Pin(switch_3, mode = Pin.IN, pull = Pin.PULL_UP)

        #................................................

        # Initialize switch variables

        self._switch_1_status = False
        self._switch_2_status = False
        self._switch_3_status = False

        self.limit_hit = False

        self.update()

    #------------------------------------------------
    def update(self):

        # Invert active-low GPIO readings
        self._switch_1_status = not self._switch_1.value()
        self._switch_2_status = not self._switch_2.value()
        self._switch_3_status = not self._switch_3.value()

        # Determine if any limit switch has been pressed
        self.limit_hit = (
            self._switch_1_status
            or self._switch_2_status
            or self._switch_3_status
        )

    #------------------------------------------------
    # Return individual limit switch statuses

    def get_switch_1(self):

        return self._switch_1_status

    def get_switch_2(self):

        return self._switch_2_status

    def get_switch_3(self):

        return self._switch_3_status

    #------------------------------------------------
    # Return all limit switch statuses

    def get_all(self):

        return (
            self._switch_1_status,
            self._switch_2_status,
            self._switch_3_status
        )

    #------------------------------------------------
    # Return combined limit switch status

    def get_limit_hit(self):

        return self.limit_hit

    #------------------------------------------------

  