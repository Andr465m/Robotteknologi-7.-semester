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
├── models/rc_cessna_stereo/              Cessna + 2 down-looking cameras (1 m span, baseline 0.7 m);
│                                         the sim flies a copy scaled to PLANE_SPAN (make_plane.py)
├── models/stereo_field_ground/           4 km textured ground (texture generated at start)
├── models/teuge_terrain/                 real 3-D terrain of Teuge airfield (NL), map data downloaded at start
├── worlds/stereo_field.sdf               flight world  (PX4 default world + textured ground)
├── worlds/teuge.sdf, teuge.env           flight world on the real terrain + spawn pose on the runway
├── worlds/vision_bench.sdf               static stereo rig, for testing the vision alone
├── scripts/                              start.sh, setup.sh, plot_log.py, make_ground_texture.py,
│                                         make_terrain.py + gz_magnetic_field.py (real-terrain worlds),
│                                         make_plane.py (plane size)
├── foxglove/                             Foxglove layout: everything live (cameras, attitude, biases, sensors)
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
Gazebo cameras ──/stereo/*──> stereo_vision ──/vision/attitude┘  |  |         /ekf/mag_bias, /gyro_only/attitude, /baro/height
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
# WSL (Windows): GPU rendering via D3D12
docker compose -f docker-compose.yml -f docker-compose.wsl.yml run --rm --name px4_dev px4
# native Linux: GPU via /dev/dri
docker compose -f docker-compose.yml -f docker-compose.gpu.yml run --rm --name px4_dev px4
```
Without the right GPU file Gazebo renders on the CPU (llvmpipe): high CPU,
~0 % GPU and a slow sim, especially in the `teuge` world. With
`docker-compose.wsl.yml` on an RTX 2060 the Gazebo server needs ~65 % CPU
instead of ~580 % for the two 15 Hz cameras over the Teuge terrain. Check in
the container: `grep GL_RENDERER /root/.gz/rendering/ogre2.log`.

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
Or everything at once in Foxglove, with buttons for the drift and iron
switches: see `foxglove/README.md`.
```bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml use_sim_time:=true   # then ws://localhost:8765
```

## Real terrain: Teuge airfield (NL)
The `teuge` world is a real place: the Cessna takes off from runway 08 of
Teuge airfield and flies over real fields, ditches, tree lines, farms,
hangars and a village, with their real heights.

- Heights: the AHN surface model (aerial lidar, 0.5 m, incl. trees and
  buildings) becomes a 1 m mesh of 1.2 km x 1.2 km, in 36 tiles of 200 m.
- Texture: the 2025 aerial photo (PDOK, 12.5 cm/px; the camera sees ~9 cm/px
  at 30 m). A coarse 4 km photo lies underneath, so past the edge the cameras
  still see the real landscape (blurrier).
- Origin = take-off point on the runway centre line, z = 0 the ground there.
  The plane spawns there, nose along the runway (`worlds/teuge.env`, read by
  `start.sh`).
- The Earth field differs from Zurich: `config/world_teuge.yaml` sets
  `mag_field_ned_uT` to (19.0, 0.6, 45.3) uT. `estimation.launch.py` loads it
  on top of `params.yaml` when `PX4_GZ_WORLD=teuge`. The value comes from
  `scripts/gz_magnetic_field.py`, a copy of Gazebo's own field table (gives
  exactly the measured 21.614, 0.968, 42.930 uT at Zurich).

Run: as above, with the world set in T1 (T2/T3 get it from the container):
```bash
PX4_GZ_WORLD=teuge docker compose -f docker-compose.yml -f docker-compose.wsl.yml run --rm --name px4_dev px4
```
The map data (~90 MB) is not in git. The first start downloads it (~1 min,
`setup.sh` runs `make_terrain.py`). Regenerate by hand, e.g. with a finer mesh:
`python3 /workspace/Simulation/scripts/make_terrain.py --site teuge --grid 0.5`.

Limits:
- Collision is still the flat box at z = 0: the plane does not hit trees or
  buildings (up to 25 m here). Fly at 30 m or more.
- The DSM is 2.5-D (one height per point): roofs and treetops are right,
  walls and the space under trees are missing. Seen from above that does
  not matter. Tall buildings lean a little in the photo (not a true ortho).
- The photo is from early spring: the trees have few leaves.
- The plane fit assumes flat ground; trees and buildings are now real 3-D
  outliers for it, and the barometric height is not the height above the
  trees.
- Other places: add an entry to `SITES` in `make_terrain.py` (a point on a
  runway centre line + its true heading). The data services cover only the
  Netherlands. Another country needs its own height/photo service in
  `download_dsm`/`download_photo`.

## Plane size: PLANE_SPAN
A bigger plane can carry the cameras further apart. Disparity is f B / Z,
so a k times longer baseline gives the same disparity (and the same
plane-fit accuracy) at k times the height. Set the wing span [m] in T1
(T2/T3 get it from the container):
```bash
PLANE_SPAN=4 PX4_GZ_WORLD=teuge docker compose -f docker-compose.yml -f docker-compose.wsl.yml run --rm --name px4_dev px4
# baseline other than 0.7 x span (at most the span):
PLANE_SPAN=4 PLANE_BASELINE=3.5 ...
```
At every start `setup.sh` runs `scripts/make_plane.py`, which scales the
1 m RC Cessna by s = span / 1 m (Froude scaling):

| | scales with | s = 1 | s = 4 |
|---|---|---|---|
| lengths, positions, wing area | s, s^2 | 1 m span | 4 m span |
| mass, inertia | s^3, s^5 | 1.5 kg | 96 kg |
| speeds (trim airspeed) | sqrt(s) | 15 m/s | 30 m/s |
| time constants, 1 / angular rates | sqrt(s) | | x 2 |
| thrust (motor constant) | s^3 | | |

Gravity is the same and the gz lift/drag coefficients do not depend on the
Reynolds number, so the scaled plane flies exactly like the small one in
slow motion: the same bank and pitch angles and the same trim throttle
(s = 11 is about a real Cessna 172: 2 t, 50 m/s). The PX4 tuning is scaled
the same way: airspeeds, climb/sink rates, radii, time constants, rate
limits, rate-controller P and FF (x sqrt(s)) and TECS integrators
(/ sqrt(s)), set as `PX4_PARAM_*` at every boot
(`models/rc_cessna_stereo_scaled/plane.env`).

It also sets, for the estimator (`config/plane.yaml`): `baseline` and
`vision_ref_altitude` (30 m x baseline / 0.7 m). `fly` scales its defaults
with PLANE_SPAN: altitude 30 s, circle radius 80 s, line legs 800 s m.

- The camera (640 x 480, 90 deg) is unchanged: at 4 x the height it sees
  4 x more ground, at 4 x coarser resolution.
- Zoom the Gazebo view out with the scroll wheel (it starts at 4 m).
- The `line` legs (800 s m) leave the detailed Teuge terrain (1.2 km) for
  s > 1. For a big plane make a bigger, coarser terrain, e.g. for s = 4:
  `make_terrain.py --site teuge --size 3200 --grid 2 --gsd 0.25` (256
  tiles, a few minutes of downloading).
- Take-off: the ground roll grows with s too (Teuge: 1.1 km of runway
  ahead of the spawn point).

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
