---
layout: default
title: Autonomous Romi
---

<div class="hero-gallery" aria-label="Three views of the Romi robot">
  <img src="{{ '/assets/images/romi1.webp' | relative_url }}" alt="Romi robot with its controller and wiring">
  <img src="{{ '/assets/images/romi2.webp' | relative_url }}" alt="Romi robot showing its bump sensor assembly">
  <img src="{{ '/assets/images/romi3.webp' | relative_url }}" alt="Romi robot showing its chassis and sensors">

</div>

  Final Code Project for Mechatronics 2 (ME4305)
  By ichiro Suzuki  
  Modified: 12/17/2026

[View the project repository and source code](https://github.com/ichiro1/ME4305-FinalProjectIchiro)

  <img src="{{ '/assets/images/gametrack.png' | relative_url }}" alt="TRACK">

## Important Notes:
Romi's directions are defined as:  
Forward = Front of Romi (the side with the line sensor)  
Aft = Back of Romi (the side where the micro-USB is plugged into the Shoe of Brian)  
Starboard = Romi's right side wheel relative to its forward and aft orientation  
Port = Romi's left side wheel relative to its forward and aft orientation  

## Units:
Wheel velocities are in rad/s  
Units are commented within the code below most of the relevant variables and values

## Misc:
Main precedes TaskAuto, and the program officially "starts" 5 seconds after turning on. 

## Task Mapping:

TaskUser: This tasks owns all serial communication through the VCP. It is what prompts the user to input commands or values and prints messages and data to the PuTTY or the terminal.  
TaskMotor: This task owns the motor and encoder drivers. This is where the motor control loops are, where the motors are commanded to move, and where data is collected.  
TaskLine: This task owns the line sensor driver. This is where the line sensor control loop is, and where all line-following operations are carried out.  
TaskChangeLane: This task owns the IMU driver. This is where the IMU sensor control loop is, and where all IMU and dead-reckoning operations are carried out.  

## New Tasks:
TaskGarage: Comes after losing the linefollow, wwns the specific combination of steps required to navigate through the metal garage area after CP#2. Includes encoder-based 90 degree turns, and a Limit Switch Bump.
TaskCup: Task comes sequentially after TaskGarage. Includes sensing to detect lines, push cup to certain amount, back up, and return back to line follow for slalom.
TaskAuto: Task owns several different booleans (flags) that are set and cleared in succession to tell the robot which part of the course they are in, and what other taskstate to run after main. 

<img src="{{ '/assets/images/FSM1.png' | relative_url }}" alt="FSM1">
<img src="{{ '/assets/images/FSM2.png' | relative_url }}" alt="FSM2">

## Drivers:

Motor driver: This can be called to enable, disable, and set the effort of the motor.  
Encoder driver: This can be called to update the encoder, get the position, get the velocity and zero the encoder.  
Line sensor driver: This can be called to read the raw data, average the read data, implement normalization and clipping for an individual channel, normalize all the channels, find the centroid, and calibrate the sensors.  
IMU driver: This can be called to read the register, configure the axis, get the euler angles, get the yaw rate, set the mode to IMU mode or configuration mode, set the output units to be in radians, get the calibration status, get the calibration reading, and get the calibration writing.  

The sequence describes the team's documented strategy. The official recording and timing record are needed to establish which objectives were completed during the demonstration.

The application separates communication, sensing, motor control, and course behaviors into tasks. The project README describes `TaskAuto` as coordinating behaviors through flags, while the motor tasks handle motor and encoder access. Line following, lane changes, garage navigation, and the cup maneuver each have their own task responsibilities.

<img src="{{ '/assets/images/ClosedLoopDiagram.png' | relative_url }}" alt="CLD">


| Component | Role described in the project README |
| --- | --- |
| Motor tasks | Read encoders and control the motors. |
| Line task | Reads the line sensor and performs line following. |
| Lane-change task | Uses IMU information for lane-change behavior. |
| Garage and cup tasks | Sequence the respective obstacle maneuvers. |
| Task Auto coordinator | Sets and clears flags to advance through course behaviors. |

## Supporting Files:

PC auto plotter: An automation script that can be run to call a specific sequence on Romi and save the data to .csv's, metadata to a .txt file, and plots as .png's. 
Closed Loop: A general PI controller class that can be used to implement P and/or PI control.  
Cell: A class that allows for a variable to be changed by different tasks and communicated across tasks.  
Line calibration: These functions can be called to validate the calibration, save the calibration as a .json file, and load the calibration.  
Line calibration main: This is the code that is copy and pasted onto Romi's main when a line calibration needs to be run.  
IMU calibration: These functions can be called to validate the calibration, save the calibration as a .json file, and load the calibration.  
IMU calibration main: This is the code that is copy and pasted onto Romi's main when a IMU calibration needs to be run.  

## Design Strategy and Implementation
Before programming, pseudocode and new FSM diagrams were created to create a basic schematic for the necessary steps required to finish the program.

Two of the tasks, TaskGarage and TaskCup are procedures for the new obstacles in the main course. The TaskAuto acts as a MasterMind after main.py is executed to make sure the right programs work.
From CP#0 to #1, runs the line-follow and lane_change to the right. #1 to #2 finishes with the lane changes and continues to follow the line.
After #2, a Task for the Garage runs, after the line is lost. Reculculate using the encoder and IMU sensing to make sure that we are parallel with the garage. 
Turn 90 degrees, and run into the wall. Once the limit switches are bumped and clicked, stop moving forward. Move slightly back, do another 90 deg turn to the left in conjunction with the IMU.
The program continues to move forward until the black bar is detected. Task Garage should end here, and Task Cup should begin.
Task Cup begins with another left 90deg, after which it moves a set amount forward. The idea is to have the cup catch in between the limit switches for a straight push.
The robot will move backwards, turn right, line_follow and then turn another right to get towards CP#4. Task Cup should end here.
Use the line_follow setup once again to revolve once completely through CP#4A-D. Use the encoder to detect when the heading gets back to the original value at the beginning CP#A, and should end this task.
Move forward a small set amount. Begin the slalom with an altered Ki, Kp, Kd, and setpoint values. Proceed all the way to CP#7.
After CP#7 is reached, move backwards. Have a slightly left inclination to ensure that the robot returns to the right way. 

## Startup
1. Place the robot in the designated beginning point CP#0. Find the black switch on the bottom left-hand corner to start whenever.
2. Upon turning Romi on, we are using the serial button for the program to start. This is due to the fact that the standard switch that is being used is not on this version of the Romi robot
3. After a 5000ms delay within main, commands the TaskAuto to begin running any other important tasks to begin to the first CP#1 with an adjusted right lane change. 

## Run a trial
When running a trial, DO NOT use the switch to power the Robot on, due to differences in this Romi robot and to prevent code issues. Use the on/off input button instead. The program will execute through main, and then segway into TaskAuto after a certain time period.

## Program Sequence:
1. After the 5sec delay after turning on, program begins with a right-lane change within the **taskauto**.
2. program continues to follow the line, until a certain point at which the line is LOST. Clear flag for line follow, set the flag to begin **TaskGarage**.
3. **TaskGarage** readjusts heading of Romi to be a 90 degree perpindicularly with IMU sensing. Turn a right 90deg until the robot hits the limit switches in the wall program runs slowly to ensure lower innacuracies.
3. Program backs up, turns left, and continues following the black line until a point. **TaskGarage** flag cleared, **TaskCup** set.
4. **TaskCup** runs: Turns left 90 deg, moves forward certain # of revolutions. The limit switches create a natural blockade to push the cup forward to desired looction, then backs up to line.
5. Turns another right 90 degrees. Before the CP#3 is reached, program turns line following flag on and off momentarily. 90 degree turns with encoder checks are done in between this sequence.
6. **TaskCup** cleared, Revolving line_follow is used for a 360 circle. 
7. A complete revolution is detected with IMU sensing. After which, for 100ms, Romi moves forward and sets slalom sequence without line-following to begin the slalom.
8. Ending turns veer slightly to the left at the end, to help find the correct line to follow at the end. After the Romi robot first reaches #7, the Robot moves forward, then moves backwards to return to CP#8/0.


## How to Run a Calibration:
For line following and IMU calibration, each of the respective calibration procedures is done at the very beginning within main. 
The files for the IMU and line do not need to be run separately, and should work just fine unless testing is wanted for one specific area. 

## Values Specific to this Robot:
Different parts of the program run at different speeds. Ki, Kp, and Kd values are set accordingly to what should be appropriate to the program.
TaskGarage requires extra precision to make sure that Romi does not get stuck anywhere. 
Any of the 90deg rotations are done with left and right motors at half speed, (3) or (-3).


## Verification Checks, Controllability and Observer
When the steps are followed above for both a line-following and change lane request, Romi should function as described above, and stop when it hits the black bar. 
The program runs with an integrated observe to double-check and verify that the velocity values match to what is expected. The observer predicts (based on current values and velocity setpoints) how quickly program
is moving. Total values are changed. 

## Points of Unpredictability or Failure Points
The program currently has some trouble when two parts of a line converges, namely at the line_folloowing for the CP#4 circle, and the converging backend at the CP#7.
As can be seen within the recordings and during testing, it can be noticed that the program quickly oscillates back and forth while sensing both lines as they come together. 
A more elegant solution for this problem (if given more time to make the program work better) is to have the program with reduced gain values (Kp or Kd) to reduce the speed at which the wheels are switching back and forth. 
Additionally, this program takes its time to run and ensure that the program works correctly. At the very end, the program has a natural left-learning priority while the wheels move backwards from CP#7 to #8.

At those locations, the sensor can encounter more than one line, making the steering decision less consistent. Reducing controller gains was identified as a possible improvement; its effect would need to be confirmed through testing. We also noticed that those adjustments being very exaggerated were mostly probably due to the Kp values being very high, and much too sensitive to enacting those directional changes, so lowering the natural K would improve the precision. 

The line sensor helps guide the robot along marked sections, while the encoders and IMU provide motion information for turns and maneuvers away from the line. The bump switches provide a physical event for detecting the garage wall. Wheel velocities are expressed in radians per second in the repository documentation.

The repository also describes a closed-loop controller, an observer, and separate calibration files for the line sensor and IMU. For exact feedback equations, gains, task timing, and state transitions, consult the firmware version used for the run.

Lastly, we noticed that whenever the line was lost after CP#2, that the program sometimes does not detect any change, and continued to move forward, bumping directly into the wall of the garage. This may be explained by not having the sufficient thresholds required for read.VCP() to run properly, preventing the program from ever switching to the next task at hand. This can also be explained by the lighting differences during the time of day, which may have reduced the overall reflectivity of the line sensor. Lastly, these issues can also be pertaining to the strength and lifespan of the batteries, which may have caused the programs to run more sluggishly, or not have the necessary power to ensure that everything worked. 


## Demonstration and evidence
With these particular videos, pay particular attention to the driving movements of the robots whenever the line is lost, or whenever lines converge.
It can be observed that the robot moves back and forth extremely quickly whenever the lines converge near the circle, and toward CP#7. 
Additionally, the slalom portion around CP#6 is rather jittery, which could mean that better tuning could solve this issue. 

Trial Runs:

Trial 1:
<div style="aspect-ratio: 16 / 9; width: 100%;">
  <iframe width="560" height="315" src="https://www.youtube.com/embed/Vb5yWLjpk84?si=CWkZnVkI_F0ek9QJ" title="YouTube video player" frameborder="0" allow="accelerometer; autoplay; clipboard-write; encrypted-media; gyroscope; picture-in-picture; web-share" referrerpolicy="strict-origin-when-cross-origin" allowfullscreen></iframe>
</div>

Trial 2:
<div style="aspect-ratio: 16 / 9; width: 100%;">
  <iframe width="560" height="315" src="https://www.youtube.com/embed/6O93HktvjyI?si=pC-90Tt26xW2sK07" title="YouTube video player" frameborder="0" allow="accelerometer; autoplay; clipboard-write; encrypted-media; gyroscope; picture-in-picture; web-share" referrerpolicy="strict-origin-when-cross-origin" allowfullscreen></iframe>
</div>

Trial 3:
<div style="aspect-ratio: 16 / 9; width: 100%;">
  <iframe width="560" height="315" src="https://www.youtube.com/embed/W8_pO1VIoEE?si=HTgEWBuXOYTTYTk2" title="YouTube video player" frameborder="0" allow="accelerometer; autoplay; clipboard-write; encrypted-media; gyroscope; picture-in-picture; web-share" referrerpolicy="strict-origin-when-cross-origin" allowfullscreen></iframe>
</div>

## Project files

The [repository](https://github.com/ichiro1/ME4305-FinalProjectIchiro) contains the robot code, sensor and motor drivers, calibration files, and earlier lab diagrams. The README includes the team's hardware, startup, and calibration notes; verify the startup procedure against the final robot configuration before operating it.
