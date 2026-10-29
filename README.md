# Robotteknologi-7.-semester
AAU ROB7 - Group 761

This repository contains our 7th semester robotics project on vision-aided attitude estimation for fixed-wing UAVs. The goal of the project is to estimate roll and pitch without relying on GPS by using a downward-facing stereo camera setup together with IMU measurements.

The system uses stereo vision to estimate the orientation of the aircraft relative to the ground plane. These measurements are fused with gyroscope data in an Extended Kalman Filter (EKF), which also estimates and compensates for gyro bias over time.

## Repository layout

```
Robotteknologi-7.-semester/
├── Simulation/       PX4 SITL + Gazebo + ROS 2 simulation (Docker), the EKF and stereo vision
│                     -> see Simulation/README.md
└── Physical_setup/   code for the Raspberry Pi 5 on the rotating camera platform
                      -> see Physical_setup/README.md
```

## First time
```bash
git clone --recurse-submodules <your repo url>
```
On Windows, run `git config --global core.longpaths true` first: PX4's nested
submodules have paths longer than Windows' default 260-character limit.
See [Simulation/README.md](Simulation/README.md) for building and running the simulator.
