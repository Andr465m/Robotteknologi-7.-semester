# Simulation

PX4 SITL, Gazebo Harmonic and ROS 2 Jazzy in Docker.

## Start

```
./run.sh                       Linux, or run.cmd on Windows (WSL 2)
./run.sh --headless            without the Gazebo window
./run.sh --world pokrovsk      real terrain: teuge, pokrovsk, aau
./run.sh stop                  ./run.sh --help shows all options
```

The first start builds the Docker image (~17 min) and PX4.

- Windows: run `git config --global core.longpaths true` before cloning.
- World `aau` needs a free token from dataforsyningen.dk in `Simulation/.env`: `DATAFORSYNINGEN_TOKEN=...`

## Fly

Open Foxglove at `ws://localhost:8765` and import `foxglove/stereo_attitude_layout.json`. The instruments and the 3D trail use the extensions *Flight Indicators* and *Odometry to Pose Converter*.

## Evaluate

```
./run.sh experiment --world aau,pokrovsk --altitude 1000,2000,3000 --distance 80
./run.sh scenario              scripted flight in the running simulation
./run.sh evaluate              figures and tables from the newest logs
./run.sh bench                 vision Monte Carlo
```

## Code

| `ros2_ws/src/stereo_attitude/stereo_attitude/` | |
|---|---|
| `disparity_plane.py`, `stereo_vision_node.py` | feature matching and plane fit |
| `attitude_ekf.py`, `attitude_ekf_node.py` | the EKF |
| `imu_drift_node.py`, `mag_iron_node.py` | injected sensor errors |
| `nav_node.py`, `monitor_node.py` | dead reckoning, ground truth and logs |
| `pilot_node.py`, `scenario_node.py`, `experiment_node.py`, `fly.py` | flying |

Parameters: `config/params.yaml`. Tests: `python3 -m pytest test/`.
