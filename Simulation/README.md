# Simulation

PX4 SITL + Gazebo Harmonic + ROS 2 Jazzy simulation of the stereo attitude
estimator, in Docker. One command starts everything; Foxglove is the cockpit.

## Start

| | Linux | Windows |
|---|---|---|
| start | `./run.sh` | double-click `run.cmd` (or `./run.sh` in the WSL terminal) |
| without the Gazebo window (saves GPU/CPU) | `./run.sh --headless` | `run.cmd --headless` |
| real terrain (Teuge airfield, NL) | `./run.sh --world teuge` | `run.cmd --world teuge` |
| other wing span (default 4.8 m) | `./run.sh --span 1` | `run.cmd --span 1` |

`run.sh` finds the platform and the GPU by itself:

| platform | GPU used for Gazebo | needs |
|---|---|---|
| Windows, WSL 2 | any GPU, via Mesa D3D12 (`docker/gpu-wsl.yml`) | WSL 2 with WSLg (Windows 11), Docker in WSL |
| Linux, NVIDIA | NVIDIA driver (`docker/gpu-nvidia.yml`) | [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/) |
| Linux, Intel/AMD | Mesa via `/dev/dri` (`docker/gpu-dri.yml`) | - |
| none found / `--cpu` | CPU (llvmpipe): works, but slow | - |

The first start fetches the PX4 submodule and builds the Docker image (~17 min)
and PX4 (a few minutes); later starts take about a minute. The terminal becomes
PX4's console (`pxh>`); Ctrl+C stops everything. On a fresh Linux clone run
`chmod +x run.sh` once (or use `bash run.sh`).

Other commands (in a second terminal, while the simulation runs):
```
./run.sh shell            a shell in the simulation (ROS 2 sourced)
./run.sh logs             the ROS log: estimation status every second
./run.sh scenario         the scripted evaluation flight (~15 min, see below)
./run.sh experiment       the report's experiment flights, each in a fresh sim (instead of ./run.sh)
./run.sh evaluate         tables + figures from the newest logs -> logs/eval_*/
./run.sh bench            vision Monte Carlo without PX4 (stop the simulation first)
./run.sh stop             stop the simulation
```

## Fly (Foxglove)

`run.sh` opens the Foxglove desktop app if it is installed (else connect by hand:
*Open connection -> Foxglove WebSocket -> `ws://localhost:8765`*; on WSL,
`localhost` reaches the simulation from Windows too). Import the layout once:
*Layouts -> Import from file -> `foxglove/stereo_attitude_layout.json`*.

The **Pilot** tab:
1. **Take off**: arms, takes off and circles over home while it climbs to the
   height setpoint, 3000 m by default (PX4 Takeoff -> Hold; the climb takes ~8 min).
2. **Circle** / **Line** / **Hold here**: auto patterns (PX4 flies, GPS-based).
3. **Attitude flight**: you fly. The left d-pad is the stick: left/right move the
   roll setpoint, up/down the pitch setpoint (PX4 Stabilized mode holds the
   angles). The setpoint stays where you leave it; **Wings level** centres it. The
   right d-pad sets the airspeed (held by a PI controller on the throttle) and
   the rudder. Touching the stick during an auto pattern also switches to
   attitude flight. Below 72 m the plane climbs back by itself (Hold).
   In attitude flight you set the height yourself with the pitch.
4. **Height setpoint**: type a height above home [m] and press **Set height**.
   Take off, Circle, Line and Hold fly to it right away (the *Height* plot shows
   the setpoint and the height). From a terminal: `fly circle --altitude 2000`.
5. **Drift ON/OFF**, **Iron ON/OFF**, **Camera OFF/ON**: the gyro bias, the
   magnetometer iron offset and a camera outage, on the sensors our estimator
   uses. PX4 keeps flying on its own clean sensors.

The **top views** show dead reckoning with each attitude estimate (`nav_node.py`):
the true path (black, earlier parts grey), the track from the drifting gyro
alone (orange) and from the EKF (blue: gyro + stereo + magnetometer, the drift
removed). The tracks restart at the true position when the drift is switched
on, or with **Restart tracks**. The other tabs (Flight, EKF, Biases, Sensors,
Cameras, Cockpit/3D) are described in `foxglove/README.md`.

A gamepad or Foxglove's joystick extension can publish `sensor_msgs/Joy` on
`/joy` instead (absolute stick, spring-centred; axes in `config/params.yaml`,
`pilot`). From a terminal: `ros2 run stereo_attitude fly circle|line|attitude|hold`.

## How it works

```
Simulation/
├── run.sh, run.cmd             start everything (Linux / Windows)
├── docker-compose.yml, docker/ the container; GPU overrides per platform
├── PX4-Autopilot/              PX4 (git submodule)
├── airframes/                  PX4 airframe of the stereo Cessna
├── models/, worlds/            Cessna with 2 down-looking cameras; stereo_field, teuge, pokrovsk, aau, vision_bench
├── scripts/                    start.sh (container entry), setup.sh, make_plane.py, make_terrain.py,
│                               evaluate.py, offline_eval.py, run_bench.sh, grab_image.py
├── foxglove/                   the Foxglove layout
├── gz_plugins/FollowOrbit/     Gazebo GUI camera that follows the plane (C++)
└── ros2_ws/src/stereo_attitude/
    ├── stereo_attitude/
    │   ├── disparity_plane.py     ORB/SIFT stereo matching, RANSAC + LS disparity plane (5.1, 5.4.3)
    │   ├── attitude_ekf.py        the EKF: roll, pitch, yaw, gyro bias, magnetometer bias (5.3, 5.4)
    │   ├── frames.py              Gazebo ENU/FLU <-> report NED/FRD
    │   ├── stereo_vision_node.py  images -> /vision/attitude, /vision/quality
    │   ├── attitude_ekf_node.py   gyro + vision + magnetometer + baro -> /ekf/*, /gyro_only/*
    │   ├── imu_drift_node.py      gyro FLU->FRD + the drift switch
    │   ├── mag_iron_node.py       magnetometer FLU->FRD + the iron switch
    │   ├── nav_node.py            dead reckoning per estimate, top views, nav log
    │   ├── pilot_node.py          MAVLink to PX4: take-off, patterns, attitude flight
    │   ├── monitor_node.py        ground truth, errors, run log
    │   ├── scenario_node.py       scripted evaluation flight
    │   ├── experiment_node.py     experiment flight: ground with drift, climb, 80 km survey
    │   ├── vision_bench_node.py   Monte Carlo of the vision (5.4.7)
    │   └── fly.py                 command-line client of the pilot
    ├── launch/  sim (everything), bridge, estimation, bench
    ├── config/params.yaml          all tuning parameters
    └── test/test_math.py           offline tests (no ROS / Gazebo)
```

Data flow (report Figure 5.10):
```
Gazebo IMU ──/imu/raw──> imu_drift ──/imu/gyro──────────────> attitude_ekf ──> /ekf/attitude, /ekf/attitude_std,
Gazebo cameras ──/stereo/*──> stereo_vision ──/vision/attitude──┘  ^  ^           /ekf/bias, /ekf/mag_bias,
Gazebo magnetometer ──/mag/raw──> mag_iron ──/mag/field────────────┘  |           /gyro_only/attitude
Gazebo barometer ──/baro/pressure─────────────────────────────────────┘
/ekf/attitude, /gyro_only/attitude, Gazebo pose ──> nav (dead reckoning) ──> /nav/topdown, /nav/error
Foxglove (/pilot/stick, buttons) ──> pilot ──MAVLink MANUAL_CONTROL / commands──> PX4
```

The estimator is GNSS-free: gyro, stereo camera, 3-D magnetometer and barometer.
- **Vision** (`disparity_plane.py`): ORB features (SIFT optional) matched along
  the rectified rows, sub-pixel corners, RANSAC on the disparity plane
  `d = a v + b u + c` (ARP lecture 2), least squares on the inliers (eq. 5.51),
  roll/pitch from the plane normal (eq. 5.52).
- **EKF** (`attitude_ekf.py`): state `[roll, pitch, yaw, b_p, b_q, b_r, b_mx, b_my, b_mz]`.
  Prediction with the bias-corrected gyro at 250 Hz (ZYX kinematics, forward Euler,
  eq. 5.55-5.58); vision update of roll/pitch with a chi^2 gate on the NIS (99 %,
  eq. 5.61); 3-D magnetometer update `y = R^T m_N + b_m` at 10 Hz. The vision noise
  grows linearly with the barometric height above `vision_ref_altitude`. The image
  delay (15-60 ms) is compensated by extrapolating the measurement with the gyro
  (`VisionDelay`); after 5 vision rejects in a row the gyro bias is assumed to have
  jumped and its uncertainty is widened (the same for `b_m` and the magnetometer).
  The yaw extension is derived in `ekf_yaw_extension.tex` (OneDrive: 7. Semester/Project/docs).
- **Drift and iron** (`imu_drift_node.py`, `mag_iron_node.py`): gyro bias step
  (0.57, -0.46, 0.29) deg/s + random walk; hard iron + motor offset
  `b_m = hard_iron + motor * (w / w_max)^2`.
- **Attitude flight** (`pilot_node.py`): MAVLink `MANUAL_CONTROL` in PX4's
  fixed-wing Stabilized mode: roll = y * FW_MAN_R_MAX, pitch = -x * FW_MAN_P_MAX.
  Throttle: discrete PI airspeed controller with conditional-integration
  anti-windup (Robot Mobility lectures 3 and 5).
- **Dead reckoning** (`nav_node.py`): `p_k+1 = p_k + R(estimate) v_b dt` with the
  true body velocity (ideal air-data sensor, no wind), so the tracks differ only
  through the attitude.

## Evaluation (data for the report)

```
./run.sh --headless          # terminal 1
./run.sh scenario            # terminal 2: phases A-F, ~15 min (see scenario_node.py)
./run.sh evaluate            # -> logs/eval_<time>/: figures, tables.tex, tables.md, metrics.json
./run.sh stop && ./run.sh bench    # vision Monte Carlo: ORB, SIFT, ORB + image noise, 10-120 m
python3 scripts/offline_eval.py    # no Docker: observability, Monte Carlo NEES/NIS, sensitivity
```
The scenario: A baseline circle; B drift on, circle; C straight legs; D attitude
flight with a scripted stick; E 30 s camera outage; F circle at 0.5x and 1.5x the cruise height (1500 m, 4500 m).
The results used in the report (LaTeX sections, tables, figures) are in `report/` (OneDrive: 7. Semester/Project/docs).

### Experiment flights: the same flight on every map and height

```
./run.sh experiment                                    # aau + pokrovsk at 1, 2 and 3 km: 6 runs, ~5 h
./run.sh experiment --world aau --altitude 2000        # one run
./run.sh experiment --world aau,pokrovsk --altitude 1000,3000 --distance 40
```
Each run starts its own fresh, headless simulation (stop a running one first)
and flies `experiment_node.py`:

| phase | what happens |
|---|---|
| G ground | on the ground with the IMU drift and the iron offset switched on (30 s) |
| C climb | take-off, then circling over home up to the flight height; the EKF initialises from its first stereo fix on the way up (~120 m: on the ground the disparity is too large) |
| P pattern | 8 x 8 km survey centred on home: 9 east-west legs, 1 km apart, until 80 km are flown (incl. the 5.7 km run-in from home) |

The drift (fixed random seed, `params.yaml`) and the pattern are the same in
every run, so runs differ only in the map and the height. Each run is
evaluated right after it (`eval_*/`: figures, tables), and at the end all
runs are compared (`summary.md`, `summary.tex`, `experiments_rmse.pdf`):
```
logs/experiments/<time>/
├── aau_1000m/      run_*.csv, nav_*.csv, phases_*.csv, experiment.json, eval_*/, *.log
├── ...
├── summary.md, summary.tex, summary.json, experiments_rmse.pdf/png
```
Add `--bag` to also record a rosbag of each run into its folder (see below).
`--speed 2` runs Gazebo and PX4 twice as fast as real time (`PX4_SIM_SPEED_FACTOR`;
lockstep, so the flight itself is unchanged). The ROS nodes run on the wall
clock and must keep up: compare *vision rate* and the errors with a run at
normal speed, and see *sim speed* in `summary.md` (what the PC achieved).
Again later: `./run.sh evaluate --summary logs/experiments/<time>`. One run takes
about 4 min to start, 3-8 min to climb, 41 min for the 80 km at 33 m/s and
1 min to evaluate. Follow it in Foxglove (`ws://localhost:8765`) if you like.

### Rosbag: `--bag`
`./run.sh --bag` (or `./run.sh experiment --bag`) records all ROS topics into
`logs/bag_<time>/` (experiments: each run's folder) as MCAP with zstd
compression and sim-time stamps; open it in Foxglove (*Open local file*) or
replay it with `ros2 bag play`. The raw camera images are left out
(2 x 1080p at 10 Hz would be ~450 GB per hour); the vision results, EKF,
truth, IMU, magnetometer and PX4 topics are all in it. The recorder closes the
file when the simulation stops (Ctrl+C, `./run.sh stop`, end of an experiment);
its log is `logs/session/rosbag.log`.

Offline tests: `cd ros2_ws/src/stereo_attitude && python3 -m pytest test/`

## Real terrain: Teuge (NL), Pokrovsk (UA), AAU east campus (DK)
`./run.sh --world <name>`: the plane takes off from the centre of a real place
and flies over a 3-D surface model (ground incl. trees and buildings) with an
aerial / satellite photo on it. The map data is downloaded on the first start
(`scripts/make_terrain.py`) and is not in git.

| world | where | heights / photo | detailed area | for |
|---|---|---|---|---|
| `teuge` | Teuge airfield, NL (runway 08) | AHN lidar 0.5 m / PDOK 2025, 12.5 cm | 1.2 km (+ 4 km coarse) | low flights, <= 150 m |
| `pokrovsk` | farmland 4 km W of Pokrovsk, Donetsk oblast, UA | Copernicus GLO-30 (30 m) / Esri World Imagery (July 2025), 1 m | 12 km (+ 40 km coarse) | 3000 m |
| `aau` | AAU east campus, Aalborg, DK | DHM lidar / GeoDanmark 2025, 1 m | 12 km (+ 40 km coarse) | 3000 m |

`aau` needs a free personal token from Dataforsyningen (Danish map data): create
a user on https://dataforsyningen.dk, make a token, and put it in
`Simulation/.env` (git-ignored) as `DATAFORSYNINGEN_TOKEN=<token>`. Each world's
Earth field (`config/world_<name>.yaml`) comes from `scripts/gz_magnetic_field.py`,
a copy of Gazebo's own field table. Limits: collision is still a flat box at
z = 0 at the take-off point (hills, trees and buildings have none); trees and
buildings are real 3-D outliers for the plane fit. The 12 km maps take ~70 MB
of meshes + ~50 MB of photos, and about 1 GB of GPU memory. Imagery: Esri, Maxar,
Earthstar Geographics; heights: Copernicus DEM (ESA/Airbus); Danish data:
Klimadatastyrelsen.

## Plane size: --span
Disparity is f B / Z: a k times longer baseline gives the same disparity at k
times the height. `make_plane.py` scales the 1 m RC Cessna by s = span (Froude
scaling: mass s^3, speeds sqrt(s), time constants sqrt(s)) and its PX4 tuning,
and sets the baseline and `vision_ref_altitude` for the estimator. The default
span is 4.8 m, as the RQ-21A Blackjack (166 kg, trim 33 m/s); the cameras sit
under the wing tips, 0.96 x span = 4.6 m apart.
Pattern sizes, heights and the airspeed gains of the pilot scale with it.

## Notes
- The bridge starts after Gazebo: if it ran first, PX4 would see its clock
  subscription, think Gazebo already runs and wait forever.
- The airframe sets `NAV_DLL_ACT 0`, `MIS_TKO_LAND_REQ 0` (fly without QGC, looping
  missions), `COM_RCL_EXCEPT 7` and `COM_RC_IN_MODE 1` (sticks only from MAVLink:
  the pilot node).
- Gazebo computes the magnetic field from the world's latitude/longitude and ignores
  `<magnetic_field>`: 21.6 N, 1.0 E, 42.9 D uT in `stereo_field` (`mag_field_ned_uT`).
- QGroundControl still works (on WSL, `scripts/qgc_link.sh` connects it automatically).
- Check the GPU in the container: `grep GL_RENDERER /root/.gz/rendering/ogre2.log`.
- Windows: PX4's nested submodules need `git config --global core.longpaths true`.
