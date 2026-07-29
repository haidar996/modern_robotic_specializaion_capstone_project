# youBot Mobile Manipulation Capstone (Modern Robotics Specialization)

MATLAB implementation of the final capstone project for Northwestern's **Modern Robotics Specialization**: trajectory generation, odometry, and task-space feedback control for a KUKA youBot mobile manipulator, driving it through a full pick-and-place task in CoppeliaSim.

The robot has to autonomously drive to a block, pick it up, carry it to a goal location, and set it down — while a feedback controller keeps the end-effector tracking the reference trajectory despite the initial pose being deliberately off-target.

---

## Table of Contents

- [Overview](#overview)
- [Configuration Representation](#configuration-representation)
- [The Three Milestones](#the-three-milestones)
  - [1. NextState.m — Odometry](#1-nextstatem--odometry)
  - [2. TrajectoryGenerator.m — Reference Trajectory](#2-trajectorygeneratorm--reference-trajectory)
  - [3. FeedbackControl.m — Task-Space Control](#3-feedbackcontrolm--task-space-control)
  - [full_program.m — Putting It Together](#full_programm--putting-it-together)
- [Repository Structure](#repository-structure)
- [Experiments](#experiments)
- [Running This Project](#running-this-project)
- [Known Issues](#known-issues)
- [Author](#author)

---

## Overview

Three components, each independently testable, are chained into one simulation loop:

```
TrajectoryGenerator.m  →  reference end-effector trajectory (screw + Cartesian segments)
        │
        ▼
FeedbackControl.m  →  feedforward + PI control law → wheel/joint velocities
        │
        ▼
NextState.m  →  first-order Euler integration → next robot configuration
        │
        └──────────────► fed back into FeedbackControl.m next iteration
```

`full_program.m` runs this loop for 1929 steps (0.01 s each, ≈19.3 s of simulated motion) and produces a configuration log that CoppeliaSim's Scene 6 (`CSV Mobile Manipulation youBot`) plays back as an animation.

## Configuration Representation

The robot state is a 12-element vector (13 with the gripper command appended for CoppeliaSim):

```
[φ, x, y, θ1, θ2, θ3, θ4, θ5, w1, w2, w3, w4, gripper]
```

| Symbol | Meaning |
|---|---|
| `φ, x, y` | Chassis planar pose |
| `θ1..θ5` | 5R arm joint angles |
| `w1..w4` | Mecanum wheel angles |
| `gripper` | 0 = open, 1 = closed |

## The Three Milestones

### 1. NextState.m — Odometry

Simple first-order Euler integrator. Given the current 12-vector, a 9-element control vector `u = [u_wheels(4); θ̇_arm(5)]`, a timestep, and a speed limit:

1. Clamps every control to `±speed_limit`.
2. Integrates arm and wheel angles directly (`θ_new = θ_old + θ̇·dt`).
3. Computes the chassis's body twist from wheel speeds via the mecanum-wheel `H(0)` matrix, exponentiates it (`MatrixExp6`/`VecTose3`), and composes it with the current chassis pose to get the next one.

Wheel/chassis geometry: wheel radius `r = 0.0475 m`, half-length `l = 0.235 m`, half-width `w = 0.15 m`.

### 2. TrajectoryGenerator.m — Reference Trajectory

Builds the full end-effector reference trajectory as eight concatenated segments (approach → descend → grasp → lift → transport → descend → release → lift), using `ScrewTrajectory` for the initial approach and `CartesianTrajectory` for the rest, at 100 Hz (`k=1`). Each output row is a flattened `Tse` (9 rotation + 3 position entries) plus a gripper state bit.

### 3. FeedbackControl.m — Task-Space Control

Feedforward-plus-PI control in the end-effector frame:

```
V(t) = [Ad_(X⁻¹Xd)] Vd(t) + Kp·Xerr + Ki·∫Xerr dt
```

- `Xerr` is the twist error `se3ToVec(MatrixLog6(X⁻¹Xd))` between actual and reference end-effector pose.
- `Vd` is the feedforward reference twist, numerically differentiated between consecutive reference poses.
- The task-space velocity `V` is mapped to wheel/joint rates through the combined mobile-manipulator Jacobian `Je = [Jbase  Jarm]`.
- **Singularity handling:** when `Je`'s smallest singular value drops below `0.1`, a damped least-squares pseudoinverse (`λ = 0.2`) is used instead of the plain pseudoinverse, keeping joint velocity commands from blowing up near singular arm configurations.

### full_program.m — Putting It Together

Wires the three pieces into a 1929-step loop starting from a deliberately offset initial pose (`φ = π/6`, `x = y = 0.2`) so the plots actually show the controller correcting an initial error, not just tracking a trajectory it started on. Produces:
- `Tsim` — full configuration log for CoppeliaSim playback
- `Xee`/`Xerr` history — plotted at the end as the tracking-error curve

The version of `full_program.m` currently at the repo root uses a different cube pose and a tighter `0.8 rad/s` speed limit than any of the three archived experiments below (see [Known Issues](#known-issues) for exactly how they differ). `full_program2.m` is a further exploratory variant (yet another cube pose, `speed_limit = 5,000,000` i.e. effectively unlimited) used during development.

## Repository Structure

```
modern_robotic_specializaion_capstone_project/
├── README.md
└── capstone_project/
    ├── NextState.m              # Milestone 1
    ├── TrajectoryGenerator.m    # Milestone 2
    ├── FeedbackControl.m        # Milestone 3
    ├── full_program.m           # integrates all three (differs from all archived runs below — see Known Issues)
    ├── full_program2.m          # exploratory variant, unbounded speed limit
    ├── Next_state.m             # earlier, broken draft of NextState.m — see Known Issues
    ├── test1.m / test2.m / test3.m   # per-milestone unit tests from development
    ├── Readme.txt               # original project write-up
    ├── best/                    # tuned feedforward + PI, no overshoot
    ├── overshoot/                # low Kp / higher Ki — visibly oscillatory
    └── newtask/                 # different cube start/goal configuration
```

Each experiment folder contains a snapshot of the exact scripts used for that run (`full_program.txt`, `FeedbackController.txt`, `NextState.txt`, `TrajectoryGenerator.txt`), the CoppeliaSim playback log (`best.csv`/`overshoot.csv`), a `.fig` of the tracking-error plot, a `.avi` recording of the CoppeliaSim animation, and a short `Readme.txt` describing the gains used.

## Experiments

Three gain/task configurations were run and recorded, each demonstrating a different aspect of the controller:

| Experiment | Gains | Speed limit | Behavior |
|---|---|---|---|
| `best/` | Kp = 100·I₆, Ki = 0.0001·I₆ | 500 rad/s (effectively unconstrained here) | Fast, smooth convergence, negligible overshoot |
| `overshoot/` | Kp = 1·I₆, Ki = 0.01·I₆ | 500 rad/s | Low proportional gain + integral action → visible, sustained oscillation |
| `newtask/` | Kp = 100·I₆, Ki = 0.0001·I₆ | 500 rad/s | Archived script is byte-for-byte identical to `best/`'s — see [Known Issues](#known-issues) |

The plots below (`tracking_error.png` in each folder) were recreated from the archived `.fig` files by extracting the underlying line data — the original plots are MATLAB figure files, not images, and don't render on GitHub — so what you see is the actual recorded twist-error data, re-plotted rather than reproduced:

<table>
<tr>
<td align="center"><b>best</b><br><img src="capstone_project/best/tracking_error.png" width="320"></td>
<td align="center"><b>overshoot</b><br><img src="capstone_project/overshoot/tracking_error.png" width="320"></td>
</tr>
<tr>
<td align="center" colspan="2"><b>newtask</b><br><img src="capstone_project/newtask/tracking_error.png" width="320"></td>
</tr>
</table>

Each series is one component of the 6D twist error `Xerr = [ωx, ωy, ωz, vx, vy, vz]` between the actual and reference end-effector pose. `best` and `newtask` converge to near-zero error within the first ~2.5 seconds; `overshoot`'s weaker proportional gain and larger integral gain produce the sustained oscillation the experiment is named for.

## Running This Project

You'll need:
- **MATLAB** (R2016b+ recommended for the `.m` scripts)
- The **Modern Robotics library** functions this code depends on but does not include — see [Known Issues](#known-issues)
- **CoppeliaSim** with Scene 6 (`Scene6_youBot_cube.ttt`) from the Modern Robotics course package, to play back the generated CSV

```matlab
cd capstone_project
full_program              % runs the loop end-to-end
% generates Tsim (config log) and plots the tracking error
csvwrite('your_output.csv', Tsim)   % load this file into CoppeliaSim Scene 6
```

`full_program.m` as currently checked in doesn't reproduce any of the three archived experiments exactly (see [Known Issues](#known-issues)). To reproduce `best/`, `overshoot/`, or `newtask/` precisely, use the corresponding `full_program.txt` snapshot in that folder as your starting point instead — copy it into `full_program.m` and run.

## Known Issues

Documented rather than silently patched, so the repo remains an accurate record of its own state:

- **Missing library dependency.** None of the three scripts run standalone — they call `FKinBody`, `JacobianBody`, `MatrixLog6`, `MatrixExp6`, `VecTose3`, `se3ToVec`, `Adjoint`, `ScrewTrajectory`, and `CartesianTrajectory`, none of which are included in this repository. These come from the Modern Robotics course's own MATLAB library (`mr` package) and must be added to your MATLAB path separately.
- **`Next_state.m`** is an earlier, broken draft of `NextState.m` left in the repo. It has a real syntax error (a trailing comma in the function signature) and references an undefined variable (`current_configuration` where the parameter is actually named `current_configuraton`), so it cannot run as-is. `NextState.m` is the correct, working version.
- **Gain mismatch in `best/`.** `best/Readme.txt` states `Kp = 80·I₆, Ki = 0`, but the archived `best/full_program.txt` (the actual script snapshot for that run) uses `Kp = 100·I₆, Ki = 0.0001·I₆`. The plot and CSV in `best/` reflect the code snapshot, not the Readme text — the Readme appears to describe an earlier or intended configuration rather than the one actually recorded.
- **`newtask/` doesn't archive a new task.** `newtask/full_program.txt` is byte-for-byte identical to `best/full_program.txt` — same cube pose, same gains, same speed limit. `newtask/Readme.txt` separately lists a different cube configuration (`2,1,0` / `0,-2,π/4`), which matches the cube pose actually used in the top-level `full_program.m` at the repo root, not the script archived in `newtask/`. It looks like the intended new-task run was done using what's now the root `full_program.m`, but the snapshot saved into `newtask/` was accidentally a copy of the `best/` script instead.
- **Root `full_program.m` matches none of the three archived runs exactly.** It shares `best/`'s and `newtask/`'s gains (`Kp = 100·I₆, Ki = 0.0001·I₆`) and uses the cube pose described in `newtask/Readme.txt`, but its speed limit is `0.8 rad/s` — none of the three archived experiments used anything below `500 rad/s`. Treat the root script as a later, further-tweaked iteration rather than the source of any of the three recorded results.
- **Dead code** in `TrajectoryGenerator.m`: the final line computes `FF = T(1:1465,:)` but the function returns `T` (the full, longer matrix), so `FF` has no effect. Harmless, but worth knowing if you're extending the trajectory length logic.
- `test1.m`, `test2.m`, and `test3.m` are per-milestone scratch/validation scripts from development (matching the course's own unit-test examples) — they're not part of the final pipeline and aren't meant to be run as part of `full_program.m`.

## Author

**Haidar Saad**
