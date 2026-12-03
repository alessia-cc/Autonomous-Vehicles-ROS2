# Autonomous Vehicles — ROS 2, MATLAB & Simulink

Collection of MATLAB scripts, Simulink/Stateflow models, and ROS 2 post-processing tools for autonomous vehicle navigation, path planning, trajectory reconstruction, control, and perception, developed for the *Autonomous Vehicles* course at Politecnico di Milano.

## Project Overview

The repository covers simulation, sensor/bag analysis, and algorithmic workflows across five main modules:
* **Path Reconstruction (`1_PathReconstruction`):** Extraction of `/odom` trajectories from ROS 2 bags, heading and motion phase segmentation (left/right turns, straight, stopped), signal filtering (Butterworth, Savitzky–Golay, Gaussian, moving mean/median, Kalman filter), and unicycle trajectory reconstruction[cite: 1, 9].
* **Waypoints (`2_WayPoints`):** Waypoint-related scripts and utilities for autonomous navigation[cite: 1].
* **Path Planning Algorithms (`3_Algorithms`):** Grid-based path planning on 300×300 maps downsampled to 30×30 using bicubic interpolation and obstacle/constraint masking, comparing Dijkstra (4-connected and 8-connected), A* (Euclidean, Manhattan, Chebyshev, and Octile heuristics), and Weighted A* ($\varepsilon \in \{1.5, 2, 3\}$) with automated figure export[cite: 1, 2, 3, 4, 5, 6].
* **Parking Control (`4_ParkingControl`):** Simulink and Stateflow modeling of a parking gate and approaching vehicle (`Vehicle`, `Gate controller`, `Gate motion`), automated signal/state logging, motion profile analysis, waiting-time evaluation, and initial-position sensitivity runs[cite: 1, 8, 10].
* **Coloured Objective Identification (`5_ColouredObjectiveIdentification`):** TurtleBot3 (`waffle_pi`) Gazebo/ROS 2 (`ROS_DOMAIN_ID=30`) sphere-spawning and bag/Simulink log post-processing combining `/odom`, `/cmd_vel`, `/scan` lidar point transformations, and blob-analysis area/range/angle evaluation[cite: 1, 7].

## Repository Structure

* `scripts/1_PathReconstruction/` — MATLAB scripts for ROS 2 bag `/odom` trajectory analysis, filtering, and control sequence generation (`PathReconstruction_1.m`)[cite: 1, 9].
* `scripts/2_WayPoints/` — MATLAB scripts for waypoint handling and navigation[cite: 1].
* `scripts/3_Algorithms/` — MATLAB scripts for map preprocessing and graph-search path planning across multiple maps (`Algorithms_3_image_1.m` – `Algorithms_3_image_5.m`)[cite: 1, 2, 3, 4, 5, 6].
* `scripts/4_ParkingControl/` — Simulink models (`ParkingControl_4.slx`, `Assignment_4_FINALE.slx`) and simulation/plotting scripts (`Plot_ParkingControl_4.m`)[cite: 1, 8, 10].
* `scripts/5_ColouredObjectiveIdentification/` — MATLAB scripts and SDF sphere models for Gazebo/ROS 2 simulation and post-processing (`ColouredObjectiveIdentification_5.m`)[cite: 1, 7].
* `LICENSE` — Project license[cite: 1].
* `README.md` — Repository documentation[cite: 1].

## Usage

1. Clone the repository (`Autonomous-Vehicles-ROS2`)[cite: 1].
2. For ROS 2 / Gazebo workflows, source your ROS 2 environment (e.g., `/opt/ros/jazzy/setup.bash`), set `ROS_DOMAIN_ID=30` and `TURTLEBOT3_MODEL=waffle_pi` as required, and record or point to the target ROS 2 bag folder[cite: 7, 9].
3. Open MATLAB (with Simulink, Stateflow, and ROS 2 bag/Simulink support packages as needed), update local bag/image paths where applicable, and run the desired script in `scripts/`[cite: 1, 2, 7, 9, 10].
4. Inspect the generated figures, CSV summaries, and Command Window tables for algorithm comparisons, motion profiles, and error metrics[cite: 2, 7, 9, 10].
