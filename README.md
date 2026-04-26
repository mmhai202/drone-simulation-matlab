# Drone Simulation MATLAB

This repository contains small MATLAB/Simulink experiments for drone-related motion planning and control.

## Contents

- `pid_simulation/`: a Simulink model for PID-based control experiments.
- `rrt_algorithm/`: 3D path-planning scripts based on Rapidly-exploring Random Trees (RRT), including path reconstruction and smoothing.

![Demo](./images/image.png)
## Requirements

- MATLAB
- Simulink for `pid_simulation/pid_simulink.slx`
- Robotics System Toolbox for `occupancyMap3D`, map visualization, and collision checking used by the RRT scripts

## Notes

- Main RRT examples are in `rrt_algorithm/rrt_1di.m`, `rrt_algorithm/rrt_2di.m`, and `rrt_algorithm/all_path.m`.
- Some scripts expect pre-generated occupancy-map `.mat` files in the RRT workspace.
