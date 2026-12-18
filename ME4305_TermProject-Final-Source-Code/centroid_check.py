from pyb import Pin, USB_VCP, delay
from linesensor import LineSensor
from line_calibration import load_calibration

def main():

    # Initialize sensor
    line_sensor = LineSensor(Pin.cpu.C5, Pin.cpu.C0, Pin.cpu.B1, Pin.cpu.C1, Pin.cpu.C4, Pin.cpu.B0, Pin.cpu.A7,
                             Pin.cpu.A4, Pin.cpu.A6, Pin.cpu.A1, Pin.cpu.C3, Pin.cpu.A0, Pin.cpu.C2)

    # Load saved calibration
    min_span = 100
    channels = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13]

    calibration = load_calibration(
        "line_calibration.json",
        channels,
        min_span
    )

    black = calibration["black"]
    white = calibration["white"]

    vcp = USB_VCP()

    print("Centroid test running. Press q to quit.")

    while True:

        # Check for user input
        if vcp.any():
            char_in = vcp.read(1).decode()

            if char_in in ("q", "Q"):
                break

        # Normalize the sensor readings
        line_sensor.normalize_all(white, black)

        # Calculate centroid
        y_hat = line_sensor.centroid()

        if y_hat is None:
            print("Centroid undefined")
        else:
            print("Centroid [mm]:", y_hat)

        delay(200)

    print("Centroid test stopped.")


if __name__ == "__main__":
    main()