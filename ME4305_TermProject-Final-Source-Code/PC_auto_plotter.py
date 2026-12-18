"""Collect one serial dataset, save it as CSV, and create a plot.

This is starter code rather than a complete Lab 0x04 solution. It shows a
robust pattern for one command and one dataset. Students will need to adapt the
command sequence, expected messages, and test loop to match their firmware.
"""

from datetime import datetime
from time import monotonic
import time

from matplotlib import pyplot
from serial import Serial, SerialException
from pathlib import Path

# Then define the path somewhere and it says where to save the file in the path


# Serial-port settings. Change SERIAL_PORT to the VCP assigned by the computer.
SERIAL_PORT = "COM6"
BAUDRATE = 115_200
SERIAL_TIMEOUT = 0.25

# This example requests one left-motor dataset using the required Lab 0x04 menu.
# Single-character commands are sent as soon as they are chosen; they do not
# need a line ending. Students will extend this into the duty-cycle and
# two-motor command sequence. A multicharacter numeric value does need the line
# ending expected by the firmware so that it knows when entry is complete.
# DUTY_COMMAND = "d"
# PORT_COMMAND = "p"
# STARBOARD_COMMAND = "s"
# START_COMMAND = ["p", "p", "p", "s", "s", "s"]
# DESIRED_VELOCITIES = [10, 10, 10, 15, 15, 15]
# K_P = [0.05, 0.2, 0.5, 0.05, 0.2, 0.5]
# K_I = [0, 0, 1, 0, 0, 1]

# START_INDEX = len(START_COMMAND)

# Line Following Vars
START_INDEX = [1]
K_P = [0.5]
K_I = [0.5]
K_LINE_P = [0.5]
BASE_VELOCITY = [8]   # rad/s

START_INDEX = 1
K_P = 0.5
K_I = 0.5
K_LINE_P = 0.5
K_CHANGE_P = 1.5
BASE_VELOCITY = 4   # rad/s, changed from 8 rad/s

# Duty cycle is set to 40 ahead of time in main before this script runs

NUMERIC_LINE_ENDING = "\r\n"

#///
# Firmware commands
VELOCITY_COMMAND = "d"
GAIN_MENU_COMMAND = "k"
KP_COMMAND = "p"
KI_COMMAND = "i"
K_LINE_P_COMMAND = "l"
K_CHANGE_P_COMMAND = "c"
BOTH_MOTORS_COMMAND = "b"
SET_BASE_VELOCITY_COMMAND = "v"
LINE_FOLLOWING_COMMAND = "l"
LANE_CHANGE_COMMAND = "c"
TURN_OFF_LINE_FOLLOWING_COMMAND = "x"
# Might not need this anymore
#///

# Firmware output markers
VELOCITY_PROMPT = "Input desired velocity [rad/s]:"
#GAIN_SELECTION_PROMPT = "Select l or L to enter line following gain value"
GAIN_INPUT_PROMPT = "Input desired"
VELOCITY_ACK = "Desired velocity set to"
GAIN_ACK = "for both motors set to"
BOTH_MOTORS_PROMPT = "Select x or X to terminate the program"
SET_BASE_VELOCITY_PROMPT = "Input desired base velocity [rad/s]"


GAIN_SELECTION_PROMPT = "Select l or L to enter line following gain value"

LINE_MENU_PROMPT = "Select x or X to terminate the program"

BASE_VELOCITY_PROMPT = "Input desired base velocity [rad/s]"

BASE_VELOCITY_ACK = "Desired base velocity set to"



CSV_HEADER_MARKER = "Command [%]"
END_MARKER = "End of data"
STATUS_MARKER = "Status: Completed"
READY_PROMPT = "User input:"

# The firmware should print this marker on its own line after the last data row.
# Using an explicit marker is more reliable than assuming that a quiet serial
# port means the dataset is complete.
END_MARKER = "End of data"

# Stop waiting and report an error instead of hanging forever if the firmware
# does not respond or stops transmitting partway through a dataset.
#
# monotonic() returns a steadily increasing time in seconds. Its starting value
# is arbitrary, so it is not used as a date or time of day. Subtracting an old
# reading from a new reading gives the elapsed time without being affected if
# the computer's clock is adjusted while the program is running.
FIRST_RESPONSE_TIMEOUT = 30.0
BETWEEN_LINES_TIMEOUT = 5.0

# The run name becomes part of each output filename. Students may replace this
# with a motor name, duty cycle, or another useful test identifier.
# Add an if START_COMMAND == "p" RUN_NAME = something "p" something etc.
#RUN_NAME = "serial_response"

# Need one RUN_NAME for the plot that gets set up here and another for the datafile naming that is iterated through
AXIS_TITLE = "Motor Response Plot"


def cleaned_fields(line):
    """Return stripped comma-separated fields after removing a comment."""
    content = line.split("#", 1)[0].strip()
    if not content:
        return []

    fields = []
    for field in content.split(","):
        fields.append(field.strip())

    return fields


def collect_dataset(ser):
    """Read one headed numeric dataset, ending at END_MARKER.

    Status and prompt lines before the CSV header are displayed and ignored.
    After the header is found, malformed rows are reported and skipped rather
    than terminating the whole collection.
    """
    headers = None
    columns = None
    #///
    descriptive_header = []
    recording_header = False
    #///
    serial_line_number = 0
    # Save one reading from the monotonic clock. Later readings are compared
    # with this one to determine how many seconds have elapsed.
    waiting_since = monotonic()

    while True:
        raw_line = ser.readline()

        # readline() returns b"" when its short serial timeout expires. Keep
        # polling until the longer application timeout has also expired.
        if not raw_line:
            timeout = (FIRST_RESPONSE_TIMEOUT if headers is None
                       else BETWEEN_LINES_TIMEOUT)
            if monotonic() - waiting_since >= timeout:
                if headers is None:
                    raise TimeoutError("No CSV header was received.")
                raise TimeoutError("Serial data stopped before the end marker.")
            continue

        waiting_since = monotonic()
        serial_line_number += 1
        line = raw_line.decode("utf-8", errors="replace").strip()

        if line == END_MARKER:
            break

        fields = cleaned_fields(line)
        if not fields:
            continue

        # The first comma-separated line is treated as the CSV header. Lines
        # printed before it may contain prompts, acknowledgements, or metadata.
        if headers is None:
            if len(fields) < 2:
                print(f"Serial message: {line}")
                
                #///
                if line.startswith("Motor:"):
                    recording_header = True

                if recording_header:
                    descriptive_header.append(line)
                #///

                continue

            headers = fields
            columns = []
            for header in headers:
                columns.append([])
            print(f"CSV header received: {', '.join(headers)}")
            continue

        # Ignore extra fields, as in HW 0, but reject rows that do not contain
        # enough values for every named column.
        if len(fields) < len(headers):
            print(f"Rejected serial line {serial_line_number}: "
                  f"expected {len(headers)} values, received {len(fields)}")
            continue

        try:
            values = []
            for field in fields[:len(headers)]:
                values.append(float(field))
        except ValueError:
            print(f"Rejected serial line {serial_line_number}: "
                  "one or more fields are not numeric")
            continue

        for column, value in zip(columns, values):
            column.append(value)

    if headers is None:
        raise ValueError("The end marker arrived before a CSV header.")
    if not columns[0]:
        raise ValueError("The dataset did not contain any valid numeric rows.")

    return descriptive_header, headers, columns


def save_csv(filename, headers, columns):
    """Save the collected columns using the received header labels."""
    with open(filename, "w", encoding="utf-8", newline="") as csv_file:
        csv_file.write(",".join(headers) + "\n")
        for row in zip(*columns):
            formatted_values = []
            for value in row:
                formatted_values.append(f"{value:.12g}")
            csv_file.write(",".join(formatted_values) + "\n")


#def save_plot(filename, headers, columns, motor_name, duty_cycle):
def save_plot(filename, headers, columns, K_p, K_i, K_line_p, base_velocity):
    """Plot every response column against the first collected column."""
    figure, axes = pyplot.subplots()

    # for index in range(1, len(headers)):
    #     # axes.plot(columns[0], columns[index], label=headers[index])
    #     axes.plot(columns[2], columns[4], label=headers[index])
    # #axes.plot(columns[2], columns[4])

    # axes.set_xlabel(headers[0])
    # if len(headers) == 2:
    #     axes.set_ylabel(headers[1])
    # else:
    #     axes.set_ylabel("Measured response")
    #     axes.legend()

    axes.plot(columns[0], columns[1], label=headers[1])

    axes.set_xlabel(headers[0])
    axes.set_ylabel(headers[1])
    axes.legend(loc="lower right")

    #axes.set_title(AXIS_TITLE.replace("_", " ").title())
    #axes.set_title(f"{motor_name} Motor Response Plot\n{duty_cycle}% Duty Cycle")
    #axes.set_title(
    #f"{motor_name} Motor Response Plot\n{duty_cycle}% Duty Cycle"
    axes.set_title(
        f"Line Following Response Plot\nK_p = {K_p}V/(rad/s), K_i = {K_i}V/rad, K_line_p = {K_line_p}rad/s/mm\nBase Velocity = {base_velocity}rad/s"
)
    axes.grid(True)
    figure.tight_layout()
    figure.savefig(filename, dpi=200)
    pyplot.close(figure)

def wait_for_message(ser, expected_text, timeout=10.0):

    start_time = monotonic()

    while monotonic() - start_time < timeout:

        line = ser.readline().decode(
            "utf-8", errors="replace"
        ).strip()

        if line:
            print(f"Serial message: {line}")

        if expected_text in line:
            return line

    raise TimeoutError(
        f"Timed out waiting for: {expected_text}"
    )

def save_motor_plot(filename, headers, columns, motor_name, desired_velocity, K_p, K_i):

                    # Extract data from the six recorded columns
                    time = columns[2]
                    voltage = columns[1]
                    measured_velocity = columns[4]
                    setpoint = columns[5]

                    # Convert milliseconds to seconds
                    time_seconds = [t / 1000 for t in time]

                    # Two vertically stacked plots
                    figure, axes = pyplot.subplots(
                        2, 1, figsize=(9, 7), sharex=True
                    )

                    # Velocity response
                    axes[0].plot(
                        time_seconds,
                        measured_velocity,
                        label="Measured Velocity"
                    )

                    axes[0].plot(
                        time_seconds,
                        setpoint,
                        "--",
                        label="Desired Velocity"
                    )

                    axes[0].set_ylabel("Angular Velocity [rad/s]")
                    axes[0].legend()
                    axes[0].grid(True)

                    # Voltage response
                    axes[1].plot(
                        time_seconds,
                        voltage,
                        label="Limited Voltage Command"
                    )

                    axes[1].set_xlabel("Elapsed Time [s]")
                    axes[1].set_ylabel("Voltage Command [V]")
                    axes[1].legend()
                    axes[1].grid(True)

                    figure.suptitle(
                        f"{motor_name} Motor Closed-Loop Response\n"
                        f"Setpoint = {desired_velocity} rad/s | "
                        f"K_p = {K_p} | K_i = {K_i} | "
                        f"Period = 20 ms"
                    )

                    figure.tight_layout()
                    figure.savefig(filename, dpi=200)
                    pyplot.close(figure)

# Saves the descriptive header separately so that it isn't a bunch of jumbly cells in the excell sheet and the excell headers and columns still look nice
def save_descriptive_header(filename, descriptive_header):
    """Save the descriptive test settings received from Romi."""

    with open(filename, "w", encoding="utf-8") as file:
        for line in descriptive_header:
            file.write(line + "\n")

def main():
    """Collect, save, and plot one response from the configured serial port."""

    print(f"Opening {SERIAL_PORT} at {BAUDRATE} baud")

    try:
        # The context manager closes the port even if collection raises an
        # exception or the user interrupts the program.
        with Serial(SERIAL_PORT,
                    baudrate=BAUDRATE,
                    timeout=SERIAL_TIMEOUT) as ser:
            # print("Discarding any unread serial data")
            # ser.reset_input_buffer()

            #for i in range(START_INDEX):

                # if START_COMMAND[i] == "p":
                #     RUN_NAME = "port_motor_serial_response"
                #     motor_name = "Port"

                # elif START_COMMAND[i] == "s":
                #     RUN_NAME = "starboard_motor_serial_response"
                #     motor_name = "Starboard"

                RUN_NAME = "line_following_response"
                
                timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
                data_filename = f"{timestamp}_{RUN_NAME}.csv"
                plot_filename = f"{timestamp}_{RUN_NAME}.png"
                header_filename = f"{timestamp}_{RUN_NAME}.txt"   # saves the header file as a txt file

                # --------------------------------------------------
                # Configure K_p
                # --------------------------------------------------

                # Wait for TaskUser to finish initializing

                print("Opening gain menu for K_p")
                ser.write(GAIN_MENU_COMMAND.encode("utf-8"))

                wait_for_message(ser, GAIN_SELECTION_PROMPT)

                time.sleep(0.2)

                print("Selecting proportional gain")
                ser.write(KP_COMMAND.encode("utf-8"))

                wait_for_message(ser, "Input desired K_p gain:")

                K_p_command = str(K_P) + NUMERIC_LINE_ENDING
                print(f"Sending K_p gain: {K_P}")
                ser.write(K_p_command.encode("utf-8"))

                # --------------------------------------------------
                # Configure K_i
                # --------------------------------------------------

                wait_for_message(ser, "K_p for both motors set to")

                print("Opening gain menu for K_i")
                ser.write(GAIN_MENU_COMMAND.encode("utf-8"))

                wait_for_message(ser, GAIN_SELECTION_PROMPT)

                time.sleep(0.2)

                print("Selecting integral gain")
                ser.write(KI_COMMAND.encode("utf-8"))

                wait_for_message(ser, "Input desired K_i gain:")

                K_i_command = str(K_I) + NUMERIC_LINE_ENDING
                print(f"Sending K_i gain: {K_I}")
                ser.write(K_i_command.encode("utf-8"))

                # --------------------------------------------------
                # Configure K_line_p
                # --------------------------------------------------

                wait_for_message(ser, "K_i for both motors set to")

                print("Opening gain menu for K_line_p")
                ser.write(GAIN_MENU_COMMAND.encode("utf-8"))

                wait_for_message(ser, GAIN_SELECTION_PROMPT)

                time.sleep(0.2)

                print("Selecting line following proportional gain")
                ser.write(K_LINE_P_COMMAND.encode("utf-8"))

                wait_for_message(ser, "Input desired K_line_p gain:")

                K_line_p_command = str(K_LINE_P) + NUMERIC_LINE_ENDING
                print(f"Sending K_line_p gain: {K_LINE_P}")
                ser.write(K_line_p_command.encode("utf-8"))

                # --------------------------------------------------
                # Configure K_change_p
                # --------------------------------------------------

                wait_for_message(ser, "K_change_p for both motors set to")

                print("Opening gain menu for K_change_p")
                ser.write(GAIN_MENU_COMMAND.encode("utf-8"))

                wait_for_message(ser, GAIN_SELECTION_PROMPT)

                time.sleep(0.2)

                print("Selecting line following proportional gain")
                ser.write(K_CHANGE_P_COMMAND.encode("utf-8"))

                wait_for_message(ser, "Input desired K_change_p gain:")

                K_change_p_command = str(K_CHANGE_P) + NUMERIC_LINE_ENDING
                print(f"Sending K_change_p gain: {K_CHANGE_P}")
                ser.write(K_change_p_command.encode("utf-8"))

                # --------------------------------------------------
                # Go to both motors state
                # --------------------------------------------------

                wait_for_message(ser, "User Input:")

                print("Sending both motors command")
                ser.write(BOTH_MOTORS_COMMAND.encode("utf-8"))

                # --------------------------------------------------
                # Configure base velocity 
                # --------------------------------------------------

                # Enter the line-following menu
                print("Opening line-following menu")
                ser.write(BOTH_MOTORS_COMMAND.encode("utf-8"))

                wait_for_message(ser, LINE_MENU_PROMPT)

                # Select base velocity
                print("Selecting base velocity")
                ser.write(SET_BASE_VELOCITY_COMMAND.encode("utf-8"))

                wait_for_message(ser, BASE_VELOCITY_PROMPT)

                # Enter base velocity
                base_velocity_command = str(BASE_VELOCITY) + NUMERIC_LINE_ENDING

                print(f"Sending base velocity: {BASE_VELOCITY} rad/s")
                ser.write(base_velocity_command.encode("utf-8"))

                # Wait for confirmation
                wait_for_message(ser, BASE_VELOCITY_ACK)

                # Wait until the line-following menu is printed again
                wait_for_message(ser, LINE_MENU_PROMPT)

                # Start line following
                print("Starting line following")
                ser.write(LINE_FOLLOWING_COMMAND.encode("utf-8"))
                
                # --------------------------------------------------
                # Tell it to start line following
                # --------------------------------------------------

                print("Starting line following")
                ser.write(LINE_FOLLOWING_COMMAND.encode("utf-8"))
                ser.flush()

                # --------------------------------------------------
                # Changing Lanes
                # --------------------------------------------------

                time.sleep(3)
                print("Changing Lanes")
                ser.write(LANE_CHANGE_COMMAND.encode("utf-8"))
                ser.flush()

                # --------------------------------------------------
                # Continue line following
                # --------------------------------------------------

                # print("Line following active")

                # try:
                #     time.sleep(5)

                # finally:
                #     # Request motor shutdown even if interrupted
                #     print("Sending stop command: x")
                #     ser.write(TURN_OFF_LINE_FOLLOWING_COMMAND.encode("utf-8"))
                #     ser.flush()

                # --------------------------------------------------
                # Collect data
                # --------------------------------------------------

                print("Waiting for CSV header and data")
                descriptive_header, headers, columns = collect_dataset(ser)

                # print("Waiting for a CSV header and data")
                # headers, columns = collect_dataset(ser)

                save_csv(data_filename, headers, columns)
                save_descriptive_header(header_filename, descriptive_header)
                save_plot(
                    plot_filename,
                    headers,
                    columns,
                    K_P,
                    K_I,
                    K_LINE_P,
                    BASE_VELOCITY
                )

                print(f"Saved {len(columns[0])} valid data rows to {data_filename}")
                print(f"Saved plot to {plot_filename}")

            # for i in range(START_INDEX):

            #     # if START_COMMAND[i] == "p":
            #     #     RUN_NAME = "port_motor_serial_response"
            #     #     motor_name = "Port"

            #     # elif START_COMMAND[i] == "s":
            #     #     RUN_NAME = "starboard_motor_serial_response"
            #     #     motor_name = "Starboard"

            #     RUN_NAME = "line_following_response"
                
            #     timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
            #     data_filename = f"{timestamp}_{RUN_NAME}.csv"
            #     plot_filename = f"{timestamp}_{RUN_NAME}.png"
            #     header_filename = f"{timestamp}_{RUN_NAME}.txt"   # saves the header file as a txt file

            #     # --------------------------------------------------
            #     # Configure K_p
            #     # --------------------------------------------------

            #     print("Opening gain menu for K_p")
            #     ser.write(GAIN_MENU_COMMAND.encode("utf-8"))

            #     wait_for_message(ser, GAIN_SELECTION_PROMPT)

            #     print("Selecting proportional gain")
            #     ser.write(KP_COMMAND.encode("utf-8"))

            #     wait_for_message(ser, "Input desired K_p gain:")

            #     K_p_command = str(K_P[i]) + NUMERIC_LINE_ENDING
            #     print(f"Sending K_p gain: {K_P[i]}")
            #     ser.write(K_p_command.encode("utf-8"))

            #     # --------------------------------------------------
            #     # Configure K_i
            #     # --------------------------------------------------

            #     wait_for_message(ser, "K_p for both motors set to")

            #     print("Opening gain menu for K_i")
            #     ser.write(GAIN_MENU_COMMAND.encode("utf-8"))

            #     wait_for_message(ser, GAIN_SELECTION_PROMPT)

            #     print("Selecting integral gain")
            #     ser.write(KI_COMMAND.encode("utf-8"))

            #     wait_for_message(ser, "Input desired K_i gain:")

            #     K_i_command = str(K_I[i]) + NUMERIC_LINE_ENDING
            #     print(f"Sending K_i gain: {K_I[i]}")
            #     ser.write(K_i_command.encode("utf-8"))

            #     # --------------------------------------------------
            #     # Configure K_line_p
            #     # --------------------------------------------------

            #     wait_for_message(ser, "K_i for both motors set to")

            #     print("Opening gain menu for K_line_p")
            #     ser.write(GAIN_MENU_COMMAND.encode("utf-8"))

            #     wait_for_message(ser, GAIN_SELECTION_PROMPT)

            #     print("Selecting line following proportional gain")
            #     ser.write(K_LINE_P_COMMAND.encode("utf-8"))

            #     wait_for_message(ser, "Input desired K_line_p gain:")

            #     K_line_p_command = str(K_LINE_P[i]) + NUMERIC_LINE_ENDING
            #     print(f"Sending K_line_p gain: {K_LINE_P[i]}")
            #     ser.write(K_line_p_command.encode("utf-8"))

            #     # --------------------------------------------------
            #     # Go to both motors state
            #     # --------------------------------------------------

            #     wait_for_message(ser, "K_line_p for both motors set to")

            #     print("Sending both motors command")
            #     ser.write(BOTH_MOTORS_COMMAND.encode("utf-8"))

            #     # --------------------------------------------------
            #     # Configure base velocity 
            #     # --------------------------------------------------

            #     wait_for_message(ser, BOTH_MOTORS_PROMPT)

            #     print("Going to state to set base velocity")
            #     ser.write(SET_BASE_VELOCITY_COMMAND.encode("utf-8"))

            #     wait_for_message(ser, SET_BASE_VELOCITY_PROMPT)

            #     base_velocity_command = str(BASE_VELOCITY[i]) + NUMERIC_LINE_ENDING
            #     print(f"Sending base velocity: {BASE_VELOCITY[i]} rad/s")
            #     ser.write(base_velocity_command.encode("utf-8"))

            #     # --------------------------------------------------
            #     # Tell it to start line following
            #     # --------------------------------------------------

            #     wait_for_message(ser, BOTH_MOTORS_PROMPT)

            #     #motor_command = LINE_FOLLOWING_COMMAND

            #     print(f"Starting line following: {LINE_FOLLOWING_COMMAND}")
            #     ser.write(LINE_FOLLOWING_COMMAND.encode("utf-8"))

            #     # Wait for 14 seconds for it to do 2 laps
            #     time.sleep(14)

            #     # --------------------------------------------------
            #     # Tell it to stop line following
            #     # --------------------------------------------------

            #     print(f"Stopping line following: {TURN_OFF_LINE_FOLLOWING_COMMAND}")
            #     ser.write(TURN_OFF_LINE_FOLLOWING_COMMAND.encode("utf-8"))

            #     print("Waiting for CSV header and data")
            #     descriptive_header, headers, columns = collect_dataset(ser)

            #     # print("Waiting for a CSV header and data")
            #     # headers, columns = collect_dataset(ser)

            #     save_csv(data_filename, headers, columns)
            #     save_descriptive_header(header_filename, descriptive_header)
            #     save_plot(
            #         plot_filename,
            #         headers,
            #         columns,
            #         K_P[i],
            #         K_I[i],
            #         K_LINE_P[i],
            #         BASE_VELOCITY[i]
            #     )

                
            #     print(f"Saved {len(columns[0])} valid data rows to {data_filename}")
            #     print(f"Saved plot to {plot_filename}")

    except SerialException as error:
            raise SystemExit(f"Serial-port error: {error}") from error


if __name__ == "__main__":
    main()
