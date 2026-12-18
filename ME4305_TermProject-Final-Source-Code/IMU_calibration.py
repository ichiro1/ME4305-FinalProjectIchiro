# Lab 0x06: JSON storage used at startup, before the scheduler starts.
# Motors remain disabled during calibration. Startup code handles file errors.
# calibration is a dictionary with three lists or tuples of length 13:
#   "channels": printed sensor numbers in driver order (not MCU pin names).
#   "black": measured average ADC counts on black, in that same order.
#   "white": measured average ADC counts on white, in that same order.
# Store ADC counts (0-4095), not normalized weights. Convert ulab arrays to
# ordinary lists with .tolist() before storing them. JSON loads arrays as lists.

import json


# def validate_calibration(calibration, channels, min_span, adc_max=4095):
#     white, black = calibration["white"], calibration["black"]
#     if len(channels) != 13 or list(calibration["channels"]) != list(channels):
#         raise ValueError("Calibration must match all 13 configured channels")
#     if len(white) != 13 or len(black) != 13 or not 0 < min_span <= adc_max:
#         raise ValueError("Invalid calibration lengths or minimum span")
#     for w, b in zip(white, black):
#         if not 0 <= w < b <= adc_max or b - w < min_span:
#             raise ValueError("Invalid black/white values or insufficient contrast")
#     return calibration


# def save_calibration(filename, calibration, channels, min_span, adc_max=4095):
#     # Validate before opening the destination, then write the JSON file.
#     validate_calibration(calibration, channels, min_span, adc_max)
#     with open(filename, "w") as file:
#         json.dump(calibration, file)


# def load_calibration(filename, channels, min_span, adc_max=4095):
#     # Read and validate; startup code reports errors or repeats calibration.
#     with open(filename, "r") as file:
#         calibration = json.load(file)
#     validate_calibration(calibration, channels, min_span, adc_max)
#     return calibration


# Usage in your startup code, AFTER measuring all channels on black, then white:
# from line_calibration import save_calibration, load_calibration
# channels = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13]
# Reorder channels if your driver reads them in a different order.
# black_averages and white_averages each contain 13 measured numbers, ordered
# exactly like channels; they come from your captures, not from this helper.
# calibration = {
#     "channels": channels,
#     "black": list(black_averages),
#     "white": list(white_averages),
# }
# min_span = 10  # Example ADC-count threshold; choose for your contrast/noise.
# save_calibration("line_calibration.json", calibration, channels, min_span)
# At a later startup, reuse the file only if sensing conditions are unchanged:
# calibration = load_calibration("line_calibration.json", channels, min_span)
# white = calibration["white"]  # white[i] belongs to channels[i].
# black = calibration["black"]  # black[i] belongs to that same channels[i].

def validate_calibration(calibration):

    if type(calibration) is not dict:
        raise ValueError("Calibration data must be a dictionary")   # checking if the calibration is a dictionary
    
    needed_for_calibration = (          # these should be the required things we need to calibration the IMU, we are checking to see which ones are being 
        "mode",                         # stored so they can go into the Driver and then the IMU. Some of these fields may not be needed or we may need to 
        "axis_map_config",              # add fields for successful calibration.
        "axis_map_sign", 
        "unit_sel", 
        "mounting", 
        "profile"
        )   

    for field in needed_for_calibration:
        if field not in calibration:
            raise ValueError(f" Missing calibration fields: {field}")   # checks which of the fields is in the calibration set

    if calibration["mode"] != 0x08:
        # The value for IMU_MODE that we wrote was 0x08, so this is checking to make sure
        # that the IMU was in IMU mode when the calibration profile was performed
        raise ValueError("Incorrect IMU operating mode")                # checks for the correct IMU operating mode

   
    if calibration["axis_map_config"] != 0b00100001:
        # This is 0x21 because that is equal to what we wrote to AXIS_MAP_CONFIG
        # when we configured the axes to switch how we wanted them to
    
        raise ValueError("Incorrect axis mapping configuration")        # checks for IMU axis mapping

    
    if calibration["axis_map_sign"] != 0b00000001:  
        # This is 0x03 because that is equal to what we wrote to AXIS_MAP_SIGN
        # when we configured the axes to flip signs how we wanted them to 

        raise ValueError("Incorrect axis sign configuration")           # checks for the signs of the mapping to be correct

    
    if calibration["unit_sel"] != 0x06:
        # This is 0x06 because that is equal to what we wrote to UNIT_SEL to make it
        # so that the output of heading and yaw rate was in radians
    
        raise ValueError("Incorrect IMU unit configuration")            # checks for the IMU units being stored

    
    if calibration["mounting"] != "romi_mount_v1":
        raise ValueError("Incorrect IMU mounting configuration")        # checks fot the IMU mounting

    
    profile = calibration["profile"]

    
    if type(profile) is not list:                                       # this portion is doing what the driver does just as a sanity check.
        raise ValueError("Calibration profile must be a list")

    
    if len(profile) != 22:
        raise ValueError("Incorrect calibration profile size")

    
    for index, value in enumerate(profile):
        if type(value) is not int or not (0 <= value <= 255):
            raise ValueError(
                f"Invalid calibration byte at index {index}: {value}"
            )

    return calibration  
    

def save_calibration(filename, calibration):
    # Validate before opening the desitination, then write the JSON file
    validate_calibration(calibration)

    with open(filename, "w") as file:
        json.dump(calibration, file)


def load_calibration(filename):
    # Read and validate; the startup code reports errors or repeats calibration
    with open(filename, "r") as file:
        calibration = json.load(file)
    validate_calibration(calibration)

    return calibration
