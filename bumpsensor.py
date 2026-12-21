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

from pyb import Pin, Timer                                         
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

        self._switch_1_status = not self._switch_1.value()
        self._switch_2_status = not self._switch_2.value()
        self._switch_3_status = not self._switch_3.value()

        self.limit_hit = (
            self._switch_1_status
            or self._switch_2_status
            or self._switch_3_status
        )

    #------------------------------------------------
    def get_switch_1(self):

        return self._switch_1_status

    def get_switch_2(self):

        return self._switch_2_status

    def get_switch_3(self):

        return self._switch_3_status

    #------------------------------------------------
    def get_all(self):

        return (
            self._switch_1_status,
            self._switch_2_status,
            self._switch_3_status
        )

    #------------------------------------------------
    def get_limit_hit(self):

        return self.limit_hit

    #------------------------------------------------

  