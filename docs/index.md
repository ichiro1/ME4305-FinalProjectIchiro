---
layout: default
title: Autonomous Romi
---

<div class="hero-gallery" aria-label="Three views of the Romi robot">
  <img src="{{ '/assets/images/romi1.webp' | relative_url }}" alt="Romi robot with its controller and wiring">
  <img src="{{ '/assets/images/romi2.webp' | relative_url }}" alt="Romi robot showing its bump sensor assembly">
  <img src="{{ '/assets/images/romi3.webp' | relative_url }}" alt="Romi robot showing its chassis and sensors">
</div>

# Autonomous Romi Robot

**ME 4305 · Mechatronics final project · Ichiro Suzuki**

Our team programmed a Romi robot to navigate a multi-stage course using line sensing, wheel encoders, an inertial measurement unit (IMU), and bump switches. The project brings together embedded programming, feedback control, sensor calibration, and coordinated task-based behavior.

[View the project repository and source code](https://github.com/ichiro1/ME4305-FinalProjectIchiro)

## The challenge

The course required Romi to change lanes, enter a garage and interact with a wall, move a cup, navigate a loop and slalom, and return toward the starting point in reverse. Each section called for a different combination of sensing and motion control.

## Navigation strategy

The project README describes the following sequence:

1. **Start and lane change:** Follow the starting line, change lanes to the right, and continue toward CP#2.
2. **Garage:** After losing the line, use heading and encoder information to navigate the garage. Turn toward the wall and stop forward motion when the bump switches detect contact.
3. **Cup:** Back away from the wall, navigate toward the cup, and push it before returning to the line.
4. **Loop and slalom:** Follow the line through the CP#4 loop, then transition to the slalom sequence.
5. **Reverse finish:** Continue toward CP#7, then reverse toward CP#8, which coincides with the starting checkpoint.

The sequence describes the team's documented strategy. The official recording and timing record are needed to establish which objectives were completed during the demonstration.

## How the system works

The application separates communication, sensing, motor control, and course behaviors into tasks. The project README describes `TaskAuto` as coordinating behaviors through flags, while the motor tasks handle motor and encoder access. Line following, lane changes, garage navigation, and the cup maneuver each have their own task responsibilities.

| Component | Role described in the project README |
| --- | --- |
| User task | Handles serial commands and messages. |
| Motor tasks | Read encoders and control the motors. |
| Line task | Reads the line sensor and performs line following. |
| Lane-change task | Uses IMU information for lane-change behavior. |
| Garage and cup tasks | Sequence the respective obstacle maneuvers. |
| Autonomous coordinator | Sets and clears flags to advance through course behaviors. |

The line sensor helps guide the robot along marked sections, while the encoders and IMU provide motion information for turns and maneuvers away from the line. The bump switches provide a physical event for detecting the garage wall. Wheel velocities are expressed in radians per second in the repository documentation.

The repository also describes a closed-loop controller, an observer, and separate calibration files for the line sensor and IMU. For exact feedback equations, gains, task timing, and state transitions, consult the firmware version used for the run.

## Development challenge

The team reported oscillation when two lines converged near the loop and the approach to the finish. At those locations, the sensor can encounter more than one line, making the steering decision less consistent. Reducing controller gains was identified as a possible improvement; its effect would need to be confirmed through testing.

## Demonstration and evidence

Add the official run and additional trial recordings here, with captions identifying the completed checkpoints, cup result, penalties, and any observed limitations. Updated task diagrams, state diagrams, and plots can also be added to show how the final firmware operated.

## Project files

The [repository](https://github.com/ichiro1/ME4305-FinalProjectIchiro) contains the robot code, sensor and motor drivers, calibration files, and earlier lab diagrams. The README includes the team's hardware, startup, and calibration notes; verify the startup procedure against the final robot configuration before operating it.
