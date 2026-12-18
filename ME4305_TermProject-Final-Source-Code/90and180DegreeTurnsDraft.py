### Marks Pseudocode to properly write down later.

from ME4305_Encoder_Class import Encoder

def setMotors90degTurn(leftTurn, rightTurn, left_speed, right_speed):
    #Turns 90 degrees left OR right.
    position_rad.counter(0) #I DONT THINK THIS WORKS. Trying to se encoder positions to 0 when this happens.
    leftTurn.value(left_speed < 0) #For left turn
    rightTurn.value(left_speed > 0) #For right turn
    pwm_L.pulse_width_percent(min(abs(left_speed),100))

    leftTurn.value(right_speed > 0) #For left turn
    rightTurn.value(right_speed < 0) #For right turn
    pwm_L.pulse_width_percent(min(abs(right_speed),100))

def setMotors180degTurn(left_speed, right_speed):
    #Turns 180 degrees left OR right. To be used at the CP3 cup push and CP7 converging line.
    position_rad.counter(0) #I DONT THINK THIS WORKS. Trying to se encoder positions to 0 when this happens.

    while True:
###        #have the current ticks = position_rad.counter()
###        if current_ticks > 65356:
###             current_ticks -= 65536
###             error = target - abs(current_ticks)

        speed = error*kp
        time.delay(10)
    set_motors(0,0)

setMotors180degTurn(target_ticks = Insert target revolutions to do a complete 180, find by trial and error)
                    