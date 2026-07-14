# C.L.E.A.R. — Clearing Local Environment Assistant for Residence

An autonomous indoor robot designed to guide visually impaired users between rooms in a single-level home while clearing small obstacles from the walking path. Built entirely with VEX IQ components for the University of Waterloo MTE 100/121 course.

## Demo

[Watch C.L.E.A.R. in action on YouTube](https://youtu.be/dp0__scX9JY)



## Overview

C.L.E.A.R. performs two core tasks autonomously after a single button press:

**Path guidance** — follows preset routes between rooms using encoder-based odometry and a gyro sensor for heading correction. When an immovable obstacle is detected, the robot reroutes along the next best path while keeping the user at a safe following distance.

**Obstacle clearing** — a motor-driven sweeper arm clears small lightweight objects (under 1 kg) from the path. A bumper sensor triggers the arm; an oscillating optical sensor detects larger obstacles that require rerouting.

## System Architecture

### Software
The program is divided into four phases: startup, sensor detection, autonomous navigation, and shutdown.

Navigation uses a **naïve goal point** algorithm — the robot travels in straight lines and 90° turns toward intermediate waypoints. If an obstacle blocks the straight-line path, it turns to minimize distance to the final goal and periodically checks whether the obstacle has cleared before resuming the original path.

Key functions:

| Function | Description |
|---|---|
| `localizeInSpace` | Updates (x, y, θ) position using encoder odometry and gyro heading |
| `arcMoveToPoint` | Arc-based motor correction to track toward goal point |
| `rotateRobot` | Proportional controller for precise 90° turns |
| `optimalTurn` | Computes left/right turn direction based on current position and goal |
| `updateNaiveGoal` | Advances the waypoint when goal is reached or path is clear |
| `updateBlockedGoal` | Reroutes when the straight-line path is obstructed |
| `sweepArm` | Activates/returns sweeper arm on obstacle detection |
| `opticalScanner` | Oscillates the optical sensor through its detection arc |

### Hardware

| Component | Purpose |
|---|---|
| VEX IQ Brain | Main controller |
| 2x Drive Motors | Forward/reverse movement + odometry |
| Sweeper Arm Motor | Obstacle clearing |
| Optical Scanner Motor | Vertical oscillation of optical sensor |
| Bumper Sensor | Detects small floor-level objects |
| Optical Distance Sensor | Detects larger obstacles requiring rerouting |
| Rear Distance Sensor | Tracks user following distance |
| Inertial (Gyro) Sensor | Heading stabilization and drift correction |
| VEX IQ Controller | Path selection at startup |

## Getting Started

This project runs on the **VEX IQ platform** using the VEX IQ C++ library.

### Requirements
- VEX IQ Brain (2nd gen recommended)
- VEX IQ C++ project environment (VEXcode IQ)

### Setup
1. Open `src/clear_main.cpp` in VEXcode IQ
2. Configure your device ports to match your physical build (motors, sensors)
3. Download to the VEX IQ Brain
4. On startup, select a path using the controller buttons:
   - `ButtonEDown` → Bedroom to Bathroom
   - `ButtonEUp` → Bathroom to Bedroom
   - `ButtonFUp` → Kitchen to Bathroom
   - `ButtonFDown` → Bathroom to Kitchen
   - `ButtonLUp` → Bedroom to Kitchen
   - `ButtonLDown` → Kitchen to Bedroom
5. Press `ButtonRDown` to start. Press `ButtonRUp` at any time to stop.

### Preset Path Coordinates
Paths are defined as (x, y) offsets in inches from the starting position. Positive x/y is forward-left. Edit the `goal[]` values in `main()` to match your home layout.

## Project Report

The full design report (mechanical design, software architecture, flowcharts, verification) is in [`docs/final_report.pdf`](docs/final_report.pdf).

## Project Status

All demo day tasks completed successfully:
- Sweeper arm activates and returns on object detection
- User tracking via rear distance sensor
- Preset path navigation with 90° turns
- Immovable obstacle rerouting
- Remote start/stop via controller

## Tech Stack

C++, VEX IQ C++ Library, PID/Proportional Control, Encoder Odometry, Sensor Fusion (gyro + encoders + optical + bumper + distance)

## Authors

Ayaan Salim, Rehan Faisal, Jack Nguyen, Saagar Desai — University of Waterloo, MTE 100/121 (December 2025)
