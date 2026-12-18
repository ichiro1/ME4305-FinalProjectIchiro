# Lab 0x08 Code Audit Checkpoint
By Jacob Stout  
Created: 11/3/2026  
Modified: 11/3/2026

## Important Notes:
#### Romi's directions are defined as:  
Forward = Front of Romi (the side with the line sensor)  
Aft = Back of Romi (the side where the micro-USB is plugged into the Shoe of Brian)  
Starboard = Romi's right side wheel relative to its forward and aft orientation  
Port = Romi's left side wheel relative to its forward and aft orientation  

#### Units:
Wheel velocities are in rad/s  
Units are commented within the code below most of the relevant variables and values

#### Misc:

Currently Romi can only change lanes to the left, but the code should be structured in a way that this can be easily modified for this to be a variable.

It would still be good if a better data collection system was implemented.

## Task Mapping:

TaskUser: This tasks owns all serial communication through the VCP. It is what prompts the user to input commands or values and prints messages and data to the PuTTY or the terminal.  
TaskMotor: This task owns the motor and encoder drivers. This is where the motor control loops are, where the motors are commanded to move, and where data is collected.  
TaskLine: This task owns the line sensor driver. This is where the line sensor control loop is, and where all line-following operations are carried out.  
TaskChangeLane: This task owns the IMU driver. This is where the IMU sensor control loop is, and where all IMU and dead-reckoning operations are carried out.  

## Drivers:

Motor driver: This can be called to enable, disable, and set the effort of the motor.  
Encoder driver: This can be called to update the encoder, get the position, get the velocity and zero the encoder.  
Line sensor driver: This can be called to read the raw data, average the read data, implement normalization and clipping for an individual channel, normalize all the channels, find the centroid, and calibrate the sensors.  
IMU driver: This can be called to read the register, configure the axes, get the euler angles, get the yaw rate, set the mode to IMU mode or configuration mode, set the output units to be in radians, get the calibration status, get the calibration reading, and get the calibration writing.  

## Supporting Files:

PC auto plotter: An automation script that can be run to call a specific sequence on Romi and save the data to .csv's, metadata to a .txt file, and plots as .png's.  
Closed Loop: A general PI controller class that can be used to implement P and/or PI control.  
Cell: A class that allows for a variable to be changed by different tasks and communicated across tasks.  
Line calibration: These functions can be called to validate the calibration, save the calibration as a .json file, and load the calibration.  
Line calibration main: This is the code that is copy and pasted onto Romi's main when a line calibration needs to be run.  
IMU calibration: These functions can be called to validate the calibration, save the calibration as a .json file, and load the calibration.  
IMU calibration main: This is the code that is copy and pasted onto Romi's main when a IMU calibration needs to be run.  

## Startup
1. Upon turning Romi on and plugging it from its Shoe of Brian to a computer, PuTTY should be opened on COM6
2. Ctrl + c and Ctrl + d should then be pressed in that order. This will restart the code so that a the code starts with reset initialization variables.
3. The Closed-Loop Interface will appear, and for a line-following or change-lane test the gains and base velocities should be set in this order with ` ` denoting what should be entered on the keyboard:
    1. Set K_p (proportional motor gain) `K` `p` `0.5` Press Enter Key
    2. Set K_i (integral motor gain) `K` `i` `0.5` Press Enter Key
    3. Set K_line_p (proportional line-following gain) `K` `L` `0.5` Press Enter Key
    4. Set K_change_p (proportional change-lane gain) `K` `c` `1.5` Press Enter Key
    5. Set the base velocity (the possible range is -25 to 25) `v` `4` Press Enter Key
4. Press `h` to see the Closed-Loop Interface again

## Run a trial

1. Press `c` to go to the Continuous Control Menu

Note: From this menu line following and/or a change lane can be commanded. The trial run can also be commanded to stop at any time during the runs by pressing `x`. Before any run has been commenced an `x` can also be pressed to go back to the Closed-Loop Interface menu without doing a run.

#### To run Line-following:
1. Press `L` to command Romi to indefinitey follow a line until an `x` is pressed by the user

Once `x` has been pressed, the metadata will print above the data from the trial run, and the user will be back in the wait for user input state (Closed-Loop Interface entry) again. Press `h` to see the menu options.

#### To run Change lane:
1. Either immediately press `c` to command a change lane to the left or press `L` to follow a line and then press `c` when desired to make it change lanes at that point.
2. The lane change will end and Romi will stop when Romi hits a black bar at the end of the line or an `x` is pressed.

Once this happens the metadata will print above the data from the trial run, and the user will be back in the wait for user input state (Closed-Loop Interface entry) again. Press `h` to see the menu options.

## How to Run a Calibration:
For line following or IMU calibration, each of the respective calibration and calibration_main files for each of those should be used on Romi.

## Values Specific to this Robot:
All pins are specific to how the ones on this Romi were configured.  
The known velocity range with these batteries is -25 rad/s to 25 rad/s.  
The Show of Brian VCP port is working on this Romi. 

## Verification Checks
When the steps are followed above for both a line-following and change lane request, Romi should function as described above, and stop when it hits the black bar or an `x` is pressed. This is essentially the meeting of both the Lab 0x06 test and Lab 0x07 test.

## Current Points of Failure:
The most frequent point of failure is data collection not having the RAM storage to accumulate the amount of data intended to be collected. The amount of data that is able to be collected was hopefully improved by refactoring the code and getting rid of unneeded sections to increase total RAM.
