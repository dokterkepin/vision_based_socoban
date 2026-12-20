# Assignment 3: Vision-Based Sokoban with Petoi and Pocketbot

# Introduction

The goal of this project is to develop a camera-based system for a physical Sokoban-style task. The Petoi robot must autonomously approach a cylinder, grip it, and carry it to a designated target position. The system combines fiducial marker detection (e.g., ArUco or AprilTag), workspace mapping, path planning, and robot control.

The project involves a Petoi robot and a Pocketbot. The Taiwanese team is responsible is responsible for programming the Pocketbot. The vision system must support the detection of the Pocketbot so that it can be included in the shared workspace map.

Unlike traditional Sokoban, the Petoi robot does not have to follow a fixed grid. It may move freely within the workspace. Path planning must therefore account for the actual positions of both robots, cylinders, and obstacles.

# Robot Detection and Mapping

Use a global vision camera to observe the workspace. Attach a fiducial marker (e.g., ArUco or AprilTag) to the Petoi robot, the Pocketbot, and each cylinder to identify them and estimate their positions and orientations.


# Path Planning and Robot Control

In this assignment, the Petoi robot must autonomously navigate to a suitable position next to a cylinder and then grip the cylinder and place it on top of the target cylinder.

Your approach must address the following steps:

1. Determine the positions of the Petoi robot, the cylinder, and the target in the workspace map.
2. Plan a collision-free path to a suitable gripping position next to the cylinder.
3. Plan the movements required to grip the cylinder, carry it to the target, and place it on top of the target cylinder, taking the robot's size and movement constraints into account.
4. Execute the planned movements, use camera observations to monitor progress, and replan if execution deviates from the plan.
5. Determine whether the cylinder has reached its designated target position.

# Pocketbot Integration

The Taiwanese team is responsible for implementing the Pocketbot. 

The Petoi's path planning must take the space occupied by the Pocketbot into account. 

# Output

Your system must provide:

- A camera-based visualization showing the detected robots and cylinders, their identifiers, and their positions.
- The planned route for approaching, gripping, and carrying the cylinder to the target location.
- Autonomous control of the Petoi robot during task execution.
- A final task status indicating whether the cylinder has reached its target position.

# Evaluation

Carefully evaluate the performance of your system. Discuss the reliability of the marker detection and the success of path planning and robot control.

Demonstrate the complete sequence from initial detection to placing a cylinder at its target position. Evaluate different starting positions and describe situations in which the system fails or requires replanning. Include evidence that the Pocketbot is detected and considered during path planning.

# Report

Prepare a report describing your approach to detection, mapping, path planning, and robot control. Explain how you structured your code, which major issues you encountered, and how you evaluated the system.

Clearly distinguish your work on the Petoi and the shared vision system from the Pocketbot implementation carried out by the Taiwanese team. Document the interfaces agreed with that team and include convincing evidence of the complete system running.
