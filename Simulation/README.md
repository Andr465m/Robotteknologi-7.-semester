# Simulation

PX4 SITL + Gazebo Harmonic + ROS 2 Jazzy in Docker. One command starts everything; Foxglove is the cockpit.

## Start

```
./run.sh                         Linux, or run.cmd on Windows (WSL 2) with the same arguments
./run.sh --headless              without the Gazebo window
./run.sh --world pokrovsk        real terrain: teuge, pokrovsk, aau (default: stereo_field)
./run.sh --bag --speed 2         record a rosbag; run twice as fast as real time
./run.sh shell | logs | stop     in a second terminal
```
`run.sh` picks the GPU (WSL D3D12, NVIDIA, Mesa, or CPU with `--cpu`). The first start builds
the Docker image (~17 min) and PX4. Windows: `git config --global core.longpaths true` first.
`aau` needs a free token from dataforsyningen.dk in `Simulation/.env` as `DATAFORSYNINGEN_TOKEN=...`.

## Fly

Foxglove: *Open connection -> `ws://localhost:8765`*, import `foxglove/stereo_attitude_layout.json`.
The **Pilot** tab has Take off, Circle / Line / Hold, Attitude flight (the d-pad is the stick),
the height setpoint and the Drift / Iron / Camera switches. Terminal: `ros2 run stereo_attitude fly circle`.

## Evaluation

```
./run.sh experiment --world aau,pokrovsk --altitude 1000,2000,3000 --distance 20
./run.sh evaluate --summary logs/experiments/<time>       compare the runs again
./run.sh --headless   then   ./run.sh scenario            phases A-F (outage, attitude flight, ...)
./run.sh evaluate                                         newest logs -> logs/eval_<time>/
./run.sh stop && ./run.sh bench                           vision Monte Carlo in Gazebo
python3 scripts/vision_compare.py                         SIFT vs ORB (vs KLT) on the map photos (no Docker)
python3 scripts/offline_eval.py                           EKF observability, NEES/NIS, sensitivity (no Docker)
```
An experiment run: G on the ground with drift on, C climb, P east-west survey over home. Each run
gets its own folder with the logs, `eval_*/` and, with `--bag`, a rosbag (no camera images).
Every evaluation writes `report/` (one figure per requirement area), `paper/` (single-column
figures), `tables.md` and `metrics.json`.

| report figure | shows | requirement (4.3.2) |
|---|---|---|
| attitude, errors | truth / EKF / vision / gyro only, errors with the EKF 3 sigma | 1-4, 6 |
| gyro_bias | estimated vs injected gyro bias | 1, 2 |
| nis | vision NIS vs chi2(2), rejected fraction | 13 |
| vision_quality | inliers, disparity residual, processing time, vision rate | 5, 9, 12 |
| error_vs_height, experiments_rmse | error per flight height and map | 11 |
| dead_reckoning | top view and position error, gyro only vs EKF | effect on navigation |
| outage, vision_bench, vision_compare | camera outage, image noise, matchers | 15, 3, 12 |

Paper: `paper/flight_error` (one run), `paper/{attitude,roll,pitch,yaw}_rmse_vs_height` (experiments), `paper/vision_compare`.

## Code

```
ros2_ws/src/stereo_attitude/stereo_attitude/
  disparity_plane.py     SIFT (or ORB, Shi-Tomasi + LK) matching, RANSAC disparity-plane fit
  attitude_ekf.py        EKF: roll, pitch, yaw, gyro bias, magnetometer bias
  stereo_vision_node.py  images -> /vision/attitude          attitude_ekf_node.py  -> /ekf/*
  imu_drift_node.py      gyro + switchable bias              mag_iron_node.py      magnetometer + iron offset
  nav_node.py            dead reckoning per estimate         monitor_node.py       ground truth, run_*.csv
  pilot_node.py          MAVLink to PX4                      scenario_node.py, experiment_node.py, fly.py
config/params.yaml       all parameters                      test/test_math.py     python3 -m pytest test/
scripts/                 start.sh, setup.sh, make_plane.py, make_terrain.py, evaluate.py, ...
```
Data flow: gyro -> imu_drift -> EKF <- stereo_vision, mag_iron, barometer; EKF + gyro only -> nav, monitor.
The vision is fused at 1 Hz with a 1 deg std: over real terrain the plane fit follows the ground slope
under the camera, an error that changes only over seconds. PX4 flies on its own clean sensors.

## Notes
- `--span` scales the plane (Froude, `make_plane.py`); default 4.8 m, cameras 4.6 m apart.
- Gazebo computes the magnetic field from the world's lat/lon (`gz_magnetic_field.py`), not `<magnetic_field>`.
- The terrain has no collision except a flat box at z = 0.
