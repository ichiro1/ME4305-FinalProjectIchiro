# Step 3.1 - Standalone Line Sensor Calibration

from linesensor import LineSensor
from pyb import Pin
from line_calibration import validate_calibration, save_calibration, load_calibration
import os


def main():

    print("ME 4305 - Line Sensor Calibration")
    print("Keep both Romi motors disabled.")

    # Initialize all 13 ADC channels
    # Line Sensor
    line_sensor = LineSensor(Pin.cpu.C5, Pin.cpu.C0, Pin.cpu.B1, Pin.cpu.C1, Pin.cpu.C4, Pin.cpu.B0, Pin.cpu.A7,
                             Pin.cpu.A4, Pin.cpu.A6, Pin.cpu.A1, Pin.cpu.C3, Pin.cpu.A0, Pin.cpu.C2)

    # Set min_span which sets the minimum difference between the white and black readings on the same channel
    min_span = 100

    # Set channels
    channels = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13]

    print("Line sensor initialized.")

    # Capture black and white calibration readings
    # Called black_averages and white_averages because each value was gotten from oversampling which takes averages
    black_averages, white_averages = line_sensor.calibrate()

    # Display calibration results
    print()
    print("Black calibration readings:")
    print(black_averages)

    print()
    print("White calibration readings:")
    print(white_averages)

    print()
    print("Calibration capture complete.")

    # Check calibration contrast
    print("Black - White ADC differences:")

    for i in range(13):
        difference = black_averages[i] - white_averages[i]
        print("Sensor", i + 1, ":", difference)

    # black_averages and white_averages each contain 13 measured numbers, ordered
    # exactly like channels; they come from your captures, not from this helper.
    calibration = {
        "channels": channels,
        "black": list(black_averages),
        "white": list(white_averages),
    }

    # Save the calibration data so we have it moving forward
    save_calibration("line_calibration.json", calibration, channels, min_span)
    print("Calibration saved successfully")   
    print(os.listdir())

    # At a later startup, reuse the file only if sensing conditions are unchanged:
    # calibration = load_calibration("line_calibration.json", channels, min_span)
    # white = calibration["white"]  # white[i] belongs to channels[i].
    # black = calibration["black"]  # black[i] belongs to that same channels[i].


if __name__ == "__main__":
    main()
