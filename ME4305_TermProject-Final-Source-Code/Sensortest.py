from pyb import Pin, ADC
from time import sleep_ms

SENSOR_PINS = (
    Pin.cpu.C5,
    Pin.cpu.C0,
    Pin.cpu.B1,
    Pin.cpu.C1,
    Pin.cpu.C4,
    Pin.cpu.B0,
    Pin.cpu.A7,
    Pin.cpu.A4,
    Pin.cpu.A6,
    Pin.cpu.A1,
    Pin.cpu.C3,
    Pin.cpu.A0,
    Pin.cpu.C2
)

sensors = [ADC(pin) for pin in SENSOR_PINS]

print("QTR-HD-13A Sensor Test")
print("Motors must remain disabled.")

while True:

    # Read all 13 sensor channels
    readings = [sensor.read() for sensor in sensors]

    # Print readings in sensor order
    print(readings)

    sleep_ms(250)