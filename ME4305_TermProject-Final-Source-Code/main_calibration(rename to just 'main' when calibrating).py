
# Step 3.1 - Standalone Line Sensor Calibration

from ME4305_line_sensor_Class_Stout_Gutierrez import LineSensor


def main():

    print("ME 4305 - Line Sensor Calibration")
    print("Keep both Romi motors disabled.")

    # Initialize all 13 ADC channels
    line_sensor = LineSensor()

    print("Line sensor initialized.")

    # Capture black and white calibration readings
    black, white = line_sensor.calibrate()

    # Display calibration results
    print()
    print("Black calibration readings:")
    print(black)

    print()
    print("White calibration readings:")
    print(white)

    print()
    print("Calibration capture complete.")

    # Check calibration contrast
    print("Black - White ADC differences:")

    for i in range(13):
        difference = black[i] - white[i]
        print("Sensor", i + 1, ":", difference)


if __name__ == "__main__":
    main()
