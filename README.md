**[ME 4305 project portfolio](https://ichiro1.github.io/ME4305-FinalProjectIchiro/)**

# Final Code Project for Mechatronics 2 (ME4305)
By Ichiro Suzuki  
Modified: 12/17/2026

This README has the basic documentation for the programs required in the repository to run the Romi Robot through a test track successfully. 
PLEASE look at the finalTestBranch fork for the most up-to-date files to use to execute the code. 


##Code Running Procedure

To run the programs, the robot must have these files to be flashed onto it:

  ME4305_Encoder_Class.py
  ME4305_Motor_class.py
  bumpsensor.py
  closedloop.py
  main.py
  observer.py
  taskauto.py
  taskchangelane.py
  taskcup.py
  taskgarage.py
  taskline.pytaskmotor.py
  taskuser.py

Ensure that all of these programs are in the same file directory, and flash the programs. The aside from the files in finalTestBranch directly required to run the program, the remaining files are those that have accumulated from the testing and different assignments necessary for other lab portions or to troubleshoot and test specific parts.

In the case that someone wants to test specific parts of the program or revisit parts of labs, there are several things that need to be set up. In particular, it may be good to recalibrate the encoder drivers as needed. 

# Set Up Procedures

Make sure that you have the firmware.hex files, in conjunction to setting it up with the STM32CubeProgrammer program with USB-Link enabled.
Code does not immediately need to be flashed, and does not work in the same conventional way as other pieces of hardware. 

You can use the PuTTy program to run specific pieces of code that is inserted via the USB to the Romi Robot, and creates a serial inferface that allows user inputs and step-by-step functions. Make sure that the jumper on the physical STM is in the correct orientation of U5V on the physical top-part of the hardware.

Before letting PuTTy execute, once the USB is plugged into the Nucleo board (topmost board), check which COM port is being used to connect the device (COM3 was originally used). 

The wiring diagram for the Encoders, Motor Drivers, IMU Sensors, and Limit Switches are provided in the main branch. Use this as a reference on how to wire up the rest of the program. Shown below (and found in docs/assets/images) is the Pinout diagram for all of the necessary wires required to get the program up and running.

<img src="{{ '/docs/assets/images/pinoutDiagram.png' | relative_url }}" alt="Pinout">
