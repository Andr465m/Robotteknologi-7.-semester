# Simulation

PX4 SITL + Gazebo Harmonic + ROS 2 Jazzy simulation of the stereo attitude
estimator. Everything runs in Docker. The repo root is mounted as `/workspace`
in the container (PX4's build needs the repo's `.git`), so this folder is
`/workspace/Simulation`.

## Overview

```
Simulation/
├── docker/, docker-compose*.yml          the container (ROS 2 Jazzy + Gazebo Harmonic)
├── PX4-Autopilot/                        PX4 (git submodule)
├── airframes/40031_gz_rc_cessna_stereo   PX4 airframe (uses the stereo_field world)
├── models/rc_cessna_stereo/              Cessna + 2 down-looking cameras (baseline 0.7 m)
├── models/stereo_field_ground/           4 km textured ground (texture generated at start)
├── worlds/stereo_field.sdf               flight world  (PX4 default world + textured ground)
├── worlds/vision_bench.sdf               static stereo rig, for testing the vision alone
├── scripts/                              start.sh, setup.sh, plot_log.py, make_ground_texture.py
├── gz_plugins/FollowOrbit/               Gazebo GUI camera: follows the Cessna,
│                                         left drag = rotate around it, scroll = zoom (C++)
└── ros2_ws/src/stereo_attitude/          our ROS 2 package (Python)
    ├── stereo_attitude/
    │   ├── frames.py              Gazebo ENU/FLU  <->  report NED/FRD
    │   ├── disparity_plane.py     ORB/SIFT matching + disparity-plane fit   (5.1, 5.4.3)
    │   ├── attitude_ekf.py        the 9-state EKF: roll/pitch/yaw, gyro bias, magnetometer bias
    │   ├── imu_drift_node.py      gyro FLU->FRD + the drift switch
    │   ├── mag_iron_node.py       magnetometer FLU->FRD + the iron switch (hard iron + motor)
    │   ├── stereo_vision_node.py  images -> /vision/attitude
    │   ├── attitude_ekf_node.py   gyro + vision + magnetometer + baro -> /ekf/*
    │   ├── monitor_node.py        ground truth, errors, CSV log
    │   ├── vision_bench_node.py   Monte Carlo test of the vision -> R      (5.4.7)
    │   └── fly.py                 MAVLink: take off and fly a circle / line
    ├── launch/  bridge, estimation, bench
    ├── config/params.yaml         all tuning parameters
    └── test/test_math.py          offline tests (no ROS / Gazebo)
```

Data flow (Figure 5.2):

```
Gazebo IMU ──/imu/raw──> imu_drift ──/imu/gyro──────────> attitude_ekf ──> /ekf/attitude (roll, pitch, yaw)
                          (switch)                          ^  ^  ^         /ekf/attitude_std, /ekf/bias,
Gazebo cameras ──/stereo/*──> stereo_vision ──/vision/attitude┘  |  |         /ekf/mag_bias, /gyro_only/attitude
Gazebo magnetometer ──/mag/raw──> mag_iron ──/mag/field─────────┘  |
PX4 motor command ──/motor/speed──┘ (switch)                        |
Gazebo barometer ──/baro/pressure───────────────────────────────────┘
Gazebo pose ──/ground_truth/odom──> monitor  (prints errors, writes logs/run_*.csv)
```

The estimator is GNSS-free: its only inputs are the gyro, the stereo camera,
the 3-D magnetometer and the barometer. PX4 flies the plane on its own clean
IMU, magnetometer and GPS. The gyro drift and the iron offset are only added
to the sensors our estimator uses.

### The EKF (`attitude_ekf.py`)
State `x = [roll, pitch, yaw, b_p, b_q, b_r, b_mx, b_my, b_mz]`: attitude, gyro
bias and magnetometer bias (body axes, uT).
- Predict (250 Hz): ZYX Euler kinematics with the bias-corrected gyro.
- Vision update: roll/pitch from the plane fit. Its noise grows with the
  barometric height above `vision_ref_altitude`.
- Magnetometer update (10 Hz): the full 3-D field, `y = R^T m_N + b_m`. A
  field check (strength + dip angle) rejects disturbed samples.
- Start: roll/pitch from vision, yaw from the levelled magnetometer (TRIAD).
- `b_m` (and with it yaw) becomes observable in turns: `R^T m_N` rotates with
  the plane, `b_m` does not. In straight flight before the first turn the
  filter reports a large yaw std (~6 deg 1-sigma with the default offset).
- The motor part of `b_m` steps with the throttle, faster than the random walk
  model can follow. After 5 magnetometer rejects in a row the filter widens
  the `b_m` uncertainty, and the next updates find the new offset.

### The iron offset (`mag_iron_node.py`)
`b_m = hard_iron + motor_offset * (w / w_max)^2` (`params.yaml`, `mag_iron`).
The hard iron is constant. The motor part comes from the motor/ESC current,
which is proportional to the propeller torque, i.e. `w^2`. So it is largest
at full throttle (take-off, climbs).

## Run

### T1: simulator (PX4 + Gazebo + bridge)
```bash
cd ~/Documents/GitHub/Robotteknologi-7.-semester/Simulation
xhost +local:docker
export X11_SOCKET_DIR=/mnt/wslg/.X11-unix   # WSL only: else no Gazebo window
docker compose build      # only after Dockerfile changes
docker compose -f docker-compose.yml -f docker-compose.gpu.yml run --rm --name px4_dev px4
```

### T2: estimation stack
```bash
docker exec -it px4_dev bash
ros2 launch stereo_attitude estimation.launch.py
```
The monitor prints two lines every second:
`[drift / iron / throttle] truth R/P/Y | error: vision R/P, ekf R/P/Y (yaw 3 sigma), gyro-only R/P/Y`
and `gyro bias true / ekf | mag bias true / ekf`.

### T3: fly, then switch the drift on
```bash
docker exec -it px4_dev bash
ros2 run stereo_attitude fly --pattern circle      # or: --pattern line
# IMU drift (off at start)
ros2 service call /imu_drift/enable std_srvs/srv/SetBool "{data: true}"
ros2 service call /imu_drift/enable std_srvs/srv/SetBool "{data: false}"
# Iron offset on the magnetometer (on at start)
ros2 service call /mag_iron/enable std_srvs/srv/SetBool "{data: false}"
ros2 service call /mag_iron/enable std_srvs/srv/SetBool "{data: true}"
# Throttle step while circling (motor part of the offset): climb, then back
ros2 run stereo_attitude fly --pattern circle --altitude 80
ros2 run stereo_attitude fly --pattern circle --altitude 30
```
Options: `--altitude 30 --radius 80 --length 800`. The size of the drift and of
the iron offset is set in `config/params.yaml` (`imu_drift`, `mag_iron`).

### Afterwards: plot
```bash
python3 /workspace/Simulation/scripts/plot_log.py     # newest logs/run_*.csv -> .png
```

### Look at things
```bash

export XDG_RUNTIME_DIR=/tmp/runtime-root
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 run rqt_image_view rqt_image_view /vision/debug_image     # matches coloured by disparity
ros2 run rqt_image_view rqt_image_view /stereo/left/image_raw
ros2 run rqt_plot rqt_plot /ground_truth/attitude/vector/x /ekf/attitude/vector/x /gyro_only/attitude/vector/x
```

## Vision bench (Monte Carlo R, Section 5.4.7)
Tests only the stereo part: a static rig is teleported to random positions
and attitudes, and the vision roll/pitch is compared with the true one.
```bash
# T1 (inside the container, no PX4 needed)
gz sim -r /workspace/Simulation/worlds/vision_bench.sdf
# T2
ros2 launch stereo_attitude bench.launch.py samples:=200
```
It prints the error statistics and the `sigma_vision_deg` to put in `params.yaml`.

## Offline tests
```bash
cd /workspace/Simulation/ros2_ws/src/stereo_attitude && python3 -m pytest test/
```

## Notes
- Vision (and so the EKF) starts only once the plane is a few metres up: on
  the ground the two cameras do not see the same patch of ground.
- The bridge is started after Gazebo (see `start.sh`): if it runs first, PX4
  sees its clock subscription, thinks Gazebo is already running and times out.
- The airframe sets `NAV_DLL_ACT 0` and `MIS_TKO_LAND_REQ 0` so the plane
  arms and flies without QGC, and the looping line mission is accepted.
- QGroundControl: just open it (on Windows too). On WSL, `scripts/qgc_link.sh`
  adds a MAVLink link from PX4 to Windows, so QGC connects by itself, exactly as
  it would to a real Pixhawk. Log: `/tmp/qgc_link.log` in the container.
- Example results: `logs/example_circle.png`, `example_line.png` (from the
  earlier roll/pitch-only filter). Straight legs/circle: EKF error < 0.5 deg
  while gyro-only drifts. With the magnetometer, all three gyro biases are
  observable, also in straight flight.
- The magnetic field: Gazebo computes it from the world's latitude/longitude
  (`spherical_coordinates`, Zurich). It ignores `<magnetic_field>` in the world
  file. Measured in the sim: 21.6 N, 1.0 E, 42.9 D uT (declination 2.6,
  inclination 63.3 deg). That is `mag_field_ned_uT` in `params.yaml`
  (checked by `test_gazebo_magnetometer_matches_field_model`).
- `test/test_math.py` also flies an offline mission (full-throttle climb, circle,
  full-throttle climb in the circle) through the EKF. Yaw is ~0.2 deg RMS once
  circling, and `b_m` is tracked to < 0.5 uT across the throttle steps.

## First time
```bash
git clone --recurse-submodules <your repo url>
# or, in an existing clone without the PX4 source (do this in WSL/Linux, so
# PX4's scripts keep Linux line endings):
git -c core.autocrlf=false submodule update --init --recursive
cd Simulation
docker compose build        # ~17 min the first time
```
On Windows, PX4's nested submodules go past the 260-character path limit
("Filename too long" / "errors during submodule fetch" in GitHub Desktop).
Run once: `git config --global core.longpaths true`.

### After the move into Simulation/ (existing clones, do this once)
Everything for the simulation used to be at the repo root. Git moves the
tracked files when you pull, but leaves the old folders behind (the old PX4
checkout and ignored build output), and they now show up as new files. Don't
commit them. In WSL, from the repo root:
```bash
mv logs/run_* Simulation/logs/ 2>/dev/null           # keep your old flight logs
rm -rf PX4-Autopilot ros2_ws gz_plugins models logs  # old leftovers at the root
git -c core.autocrlf=false submodule update --init --recursive   # if Simulation/PX4-Autopilot is empty
cd Simulation && docker compose build                # quick: only the .bashrc line changed
```
Deleting the old `PX4-Autopilot/` is safe: the PX4 clone lives in
`.git/modules`, so nothing is downloaded again. PX4, the ROS 2 workspace and
the Gazebo plugin rebuild by themselves on the next start (PX4 takes a few
minutes, once).
