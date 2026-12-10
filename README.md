# Vision-aided attitude estimation for fixed-wing UAVs

AAU Robotics, 7th semester, group 761.

Two downward-facing cameras measure the tilt of the ground, which gives roll and pitch without GNSS. An extended Kalman filter fuses this with the gyroscope and estimates the gyro bias.

- [Simulation/](Simulation): PX4, Gazebo and ROS 2 in Docker
- [Physical_setup/](Physical_setup): Raspberry Pi 5 test rig

```bash
git clone --recurse-submodules https://github.com/Andr465m/Robotteknologi-7.-semester.git
cd Robotteknologi-7.-semester/Simulation
./run.sh              # run.cmd on Windows (WSL 2)
```
