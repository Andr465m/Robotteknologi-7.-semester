# Foxglove layout

`stereo_attitude_layout.json` shows the whole simulation live in Foxglove:

| Tab | Content |
|---|---|
| Flight | left camera + vision matches, roll/pitch/yaw (truth, EKF, vision, gyro only), top-view track, height (truth, baro, stereo), EKF error, drift/iron toggles, EKF artificial horizon, throttle |
| Cockpit / 3D | 3D flight path (trail), artificial horizon and heading for truth / EKF / gyro only side by side, ground speed, altimeter, variometer, turn coordinator |
| EKF | roll/pitch/yaw error with the EKF's +-3 sigma, vision error, gyro-only drift, EKF sigma, vision and magnetometer NIS |
| Biases / drift | gyro bias and magnetometer bias: injected (true) vs EKF, throttle |
| Sensors | gyro (to the EKF and from Gazebo), accelerometer, magnetometer in uT, \|B\| vs field model, barometer, ground speed, motor speed, node log |
| Cameras | left, right and the vision debug image side by side |

The drift/iron buttons call `/imu_drift/enable` and `/mag_iron/enable`: the same
as the `ros2 service call` commands in `Simulation/README.md`.

## Extensions

The layout uses four community extensions (Foxglove: user icon -> *Extensions*).
Without them, those panels show "unknown panel type"; the rest still works.

| Extension | Used for |
|---|---|
| Button (Kamath Robotics) | drift / iron toggles |
| Flight Indicators (Zalan Demeter) | the instruments in *Cockpit / 3D* and the EKF horizon in *Flight* |
| Odometry to Pose Converter (hulchvse) | the flight path in the 3D view (`/ground_truth/odom` as a trail) |
| px4Converter (Foxglove) | not in this layout: PX4 log files (`.ulg`), see below |

Things to know:
- **Toggles:** green = off, red = on; the text says what the next click
  does. The Button cannot read the real state: it starts green every time the
  layout loads. The iron offset is *on* at start (`params.yaml`), so the
  first click on *Enable iron* only brings the button in sync; click again to
  switch it off. To check the real state: the monitor line in T2 shows
  `drift ON/OFF iron ON/OFF`, and the *Biases / drift* tab shows the injected
  biases (zero = off).
- **Trail:** the trail settings are stored in Foxglove itself, not in this
  layout. The defaults (an arrow every 0.2 m, kept 100 s) give thousands of
  arrows at flight speed and make Foxglove slow. Set them once: add the panel
  *🧭 Odometry Trail Settings* (*Add panel*), set position tolerance **5 m**,
  lifetime **120 s**, scale **3**, then close the panel again (the settings
  stay).
- **3D frame:** the view uses the Gazebo odometry frame
  `rc_cessna_stereo_0/odom` (x East, y North, z up). If Foxglove reports a
  missing frame, pick the frame it offers in the 3D panel settings
  (*Frame* -> *Display frame*).
- **Instruments:** they read plain message paths and cannot convert units,
  so the `instruments` user script provides degrees, m and m/s. Read the
  numbers on the dials in these units, whatever the face says:
  - speed: m/s (the face says KM/H). There is no airspeed sensor on the ROS
    side, so it is the true ground speed.
  - altimeter: barometric height above the take-off point; each number on
    the dial is 100 m (long needle: 1000 m per turn). The pressure window is
    not used.
  - variometer: m/s (the script sends mm/s, the instrument divides by 1000).
    It stops at +-1.95 m/s, so it pegs in full climbs; the *Height* plot in
    *Flight* has the exact value.
  - turn coordinator: the mark (+-20) is a standard-rate turn (3 deg/s); a
    circle with 80 m radius is ~4x that, so the needle sits at the stop.
- **px4Converter** only converts PX4's own log message names
  (`vehicle_attitude`, `vehicle_global_position`, ...), not the live ROS 2
  `px4_msgs` topics, so it does nothing in this live layout. Use it to open a
  PX4 flight log in Foxglove: the map and the 3D view then work there. SITL
  logs are in `PX4-Autopilot/build/px4_sitl_default/rootfs/log/`.

## Run

Start the simulator and the estimation stack as usual (T1, T2 in
`Simulation/README.md`), then in another terminal:
```bash
docker exec -it px4_dev bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 launch foxglove_bridge foxglove_bridge_launch.xml use_sim_time:=true
```
In Foxglove (desktop app or app.foxglove.dev in Chrome):
1. *Open connection* -> *Foxglove WebSocket* -> `ws://localhost:8765`
   (on WSL, `localhost` reaches the container from Windows too).
2. *Layouts* -> *Import from file* -> `stereo_attitude_layout.json`.

`foxglove_bridge` is in the Docker image since this layout was added. With an
older image, rebuild it (`docker compose build`, quick: only the last layer)
or install it in the running container:
`apt-get update && apt-get install -y ros-jazzy-foxglove-bridge`.

## Notes
- Angles are shown in degrees (`.@degrees` in the message paths). The topics
  themselves stay in rad, as in the rest of the project.
- All plots use the receive time, so the 50 Hz `Vector3Stamped` and the
  header-less `Float64` topics share one time axis.
- Three user scripts are part of the layout (Foxglove: *User scripts* in the
  left sidebar). They compute what the topics do not contain directly:
  - `attitude_error` -> `/studio_script/attitude_error`: EKF, vision and
    gyro-only error [deg] and the EKF +-3 sigma. Like `monitor_node`, the
    truth is taken at the estimate's own stamp, so the latency does not show
    up as an error in turns.
  - `sensors` -> `/studio_script/sensors`: magnetometer in uT, \|B\| and the
    field model (from `mag_field_ned_uT` in `params.yaml`: update the script
    if that changes).
  - `instruments` -> `/studio_script/instruments`: the cockpit instrument
    values in degrees, m and m/s (see *Extensions*).
- The barometric height (*Height* plot, altimeter) is `/baro/height` from the
  EKF node: the height above the pressure at the node's start, the same
  value the EKF uses. It is not computed in Foxglove, because user scripts
  restart when the subscriptions change (e.g. on a tab change) and would
  lose the reference pressure.
- The track is Gazebo's world frame (ENU): x East, y North.
- The images are raw 640x480 at 15 Hz (~30 MB/s for both cameras). Only the
  visible tab subscribes, so the *Cameras* tab costs the most. If Foxglove
  lags, stay on the other tabs.
- The NIS plots have no gate line: values above the gate in the title
  (9.21 vision, 11.34 magnetometer) are the rejected updates.
- Changed the layout in Foxglove and want to keep it? *Layouts* -> *Export*
  and overwrite this file.
