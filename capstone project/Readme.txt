README: CoppeliaSim YouBot Mobile Manipulator Capstone Project
Project Overview
This software implements a trajectory planning and feedback control system for the youBot mobile manipulator in CoppeliaSim. The system plans a trajectory for the end-effector to pick up a block from a specified location, carry it to a desired location, and put it down, while performing odometry and feedback control throughout the motion.

Software Architecture
Main Components
Trajectory Generation (TrajectoryGenerator.m)

Generates a complete trajectory for the pick-and-place task

Combines multiple trajectory segments:

Approach the block

Grasp the block

Lift the block

Transport to goal position

Place the block

Manages gripper state transitions (open/closed)

Feedback Control (FeedbackControl.m)

Implements a PI controller for trajectory tracking

Calculates the required wheel and joint velocities

Includes singularity avoidance using damped least squares

Uses body Jacobian for manipulator control

Next State Calculation (NextState.m)

Performs odometry to update robot configuration

Applies velocity limits for safety

Updates chassis pose, arm joint angles, and wheel angles

Main Simulation (full_program.m)

Orchestrates the complete simulation

Integrates all components

Records configuration data for CoppeliaSim playback

Key Features
Trajectory Planning
Uses screw trajectory and Cartesian trajectory methods

Smooth transitions between trajectory segments

Proper timing for gripper operations

Feedback Control System
Proportional-Integral (PI) Control: Kp = 100×I₆, Ki = 0.0001×I₆

Singularity Avoidance: Damped least squares method with λ = 0.2 when singular values < 0.1

Velocity Limiting: Maximum speed limit of 0.8 rad/s

Odometry and Kinematics
Wheel Configuration: 4 mecanum wheels with parameters:

Wheel radius: 0.0475 m

Chassis parameters: l = 0.235 m, w = 0.15 m

Arm Kinematics: 5R manipulator with body Jacobian

Implementation Details
Configuration Representation
The robot configuration is represented as a 12-element vector:

[φ, x, y, θ₁, θ₂, θ₃, θ₄, θ₅, γ₁, γ₂, γ₃, γ₄, gripper_state]

φ, x, y: Chassis pose

θ₁-θ₅: Arm joint angles

γ₁-γ₄: Wheel angles

gripper_state: 0 (open) or 1 (closed)

Trajectory Segments
Initial Approach: Move to standoff above block (5 seconds)

Grasp Descent: Lower to grasp position (2 seconds)

Grasp: Close gripper (0.65 seconds)

Lift: Return to standoff (2 seconds)

Transport: Move to goal standoff (5 seconds)

Place Descent: Lower to placement position (2 seconds)

Release: Open gripper (0.65 seconds)

Final Lift: Return to final standoff (2 seconds)

Usage
Run the simulation:

matlab
full_program
Output:

The simulation generates configuration data in variable Tsim

This data can be exported to CSV format for CoppeliaSim playback

Each row contains: [φ, x, y, θ₁, θ₂, θ₃, θ₄, θ₅, γ₁, γ₂, γ₃, γ₄, gripper_state]

Visualization:

The code includes plotting of trajectory tracking error

Monitor maximum configuration error over time

Enhancements
Singularity Avoidance
Implemented damped least squares method in the pseudoinverse calculation:

Regularization parameter λ = 0.2 activates when smallest singular value < 0.1

Prevents excessive joint velocities near singular configurations

Velocity Limiting
All joint and wheel velocities limited to ±0.8 rad/s

Ensures physically realistic motions and prevents actuator saturation

Challenges and Solutions
Initialization
The initial configuration of the arm joints is set to 0.5 radians to avoid starting at joint limits, which could cause control issues.

Integration Method
Used forward Euler integration for state propagation, which provides sufficient accuracy for the given time step (0.01 seconds).

Error Handling
The feedback control system accumulates error to improve steady-state performance, though the integral gain is kept small to prevent windup.

Results
The system successfully generates smooth trajectories that can be executed in CoppeliaSim. The feedback control maintains tracking accuracy throughout the pick-and-place operation, with the singularity avoidance ensuring stable manipulator motion.

Files
full_program.m: Main simulation file

TrajectoryGenerator.m: Trajectory planning

FeedbackControl.m: Control law implementation

NextState.m: Odometry and state propagation

Supporting functions: FKinBody.m, JacobianBody.m, MatrixLog6.m, etc