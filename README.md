# Robotteknologi-7.-semester
AAU ROB7 - Group 761

This repository contains our 7th semester robotics project on vision-aided attitude estimation for fixed-wing UAVs. The goal of the project is to estimate roll and pitch without relying on GPS by using a downward-facing stereo camera setup together with IMU measurements.

The system uses stereo vision to estimate the orientation of the aircraft relative to the ground plane. These measurements are fused with gyroscope data in an Extended Kalman Filter (EKF), which also estimates and compensates for gyro bias over time.

## Repository layout

```
Robotteknologi-7.-semester/
├── Simulation/       PX4 SITL + Gazebo + ROS 2 simulation (Docker): the EKF, stereo vision,
│                     attitude flight and dead reckoning, Foxglove cockpit -> Simulation/README.md
└── Physical_setup/   code for the Raspberry Pi 5 on the rotating camera platform
                      -> Physical_setup/README.md
```

## Quick start (simulation)
```bash
git clone --recurse-submodules <your repo url>
cd Robotteknologi-7.-semester/Simulation
./run.sh              # Linux, or double-click run.cmd on Windows (WSL 2)
./run.sh --headless   # without the Gazebo window
```
Then open Foxglove (`ws://localhost:8765`) with `Simulation/foxglove/stereo_attitude_layout.json`.
On Windows, run `git config --global core.longpaths true` first: PX4's nested
submodules have paths longer than Windows' default 260-character limit.
