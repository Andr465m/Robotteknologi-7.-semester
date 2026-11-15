# Foxglove layout

`stereo_attitude_layout.json` is the cockpit of the simulation. Import it once:
*Layouts -> Import from file*. Connection: *Open connection -> Foxglove WebSocket
-> `ws://localhost:8765`* (`./run.sh` opens it by itself when the Foxglove desktop
app is installed; the bridge starts with the simulation).

| Tab | Content |
|---|---|
| Pilot | top views (dead reckoning: true path, gyro only, EKF), pilot status, buttons (take-off, patterns, attitude flight, drift / iron / camera switches), the two d-pads (stick; airspeed + rudder), roll/pitch with the stick setpoint, dead-reckoning error, airspeed |
| Flight | left camera + vision matches, roll/pitch/yaw (truth, EKF, vision, gyro only), top-view track, height (truth, baro, stereo), EKF error, drift/iron/camera buttons, EKF artificial horizon, throttle |
| Cockpit / 3D | 3D flight path with the dead-reckoned tracks, artificial horizon and heading for truth / EKF / gyro only, ground speed, altimeter, variometer, turn coordinator |
| EKF | roll/pitch/yaw error with the EKF's +-3 sigma, vision error, gyro-only drift, EKF sigma, vision and magnetometer NIS |
| Biases / drift | gyro bias and magnetometer bias: injected (true) vs EKF, throttle |
| Sensors | gyro (to the EKF and from Gazebo), accelerometer, magnetometer in uT, \|B\| vs field model, barometer, ground speed, motor speed, node log |
| Cameras | left, right and the vision debug image side by side |

## Flying with the d-pads (Teleop panels)

- **Stick** (`/pilot/stick`): left/right move the roll setpoint (30 deg/s while
  held), up/down the pitch setpoint (10 deg/s). The setpoint stays where you
  leave it, like trim; **Wings level** sets both to 0. Click **Attitude flight**
  first (or just use the stick while the plane flies a pattern: it takes over).
- **Airspeed / rudder** (`/pilot/speed`): up/down change the airspeed setpoint,
  left/right is the rudder while held.
- The Teleop panel sends while a button is held. If a click does nothing, check
  the panel settings: topic as above, publish rate 20 Hz.

A gamepad works too: Foxglove's community *Joystick* extension (gamepad or
on-screen sticks) publishes `sensor_msgs/Joy` on `/joy`, which the pilot reads
as an absolute, spring-centred stick (axes in `config/params.yaml`, `pilot`).
Note: the original extension sends the ROS 1 type name `sensor_msgs/Joy`, which
the ROS 2 bridge rejects; use a build that sends `sensor_msgs/msg/Joy`. Check
with `ros2 topic echo /joy` in `./run.sh shell`.

## Extensions

The buttons, d-pads, plots and images are built-in Foxglove panels. Two optional
community extensions (Foxglove: user icon -> *Extensions*) add more; without
them, those panels show "unknown panel type" and everything else works.

| Extension | Used for |
|---|---|
| Flight Indicators (Zalan Demeter) | the instruments in *Cockpit / 3D* and the EKF horizon in *Flight* |
| Odometry to Pose Converter (hulchvse) | the true trail in the 3D view (`/ground_truth/odom`) |

- **Trail:** its settings are stored in Foxglove, not in the layout. The defaults
  (an arrow every 0.2 m, kept 100 s) make Foxglove slow at flight speed. Set once
  in the panel *Odometry Trail Settings*: position tolerance **5 m**, lifetime
  **120 s**, scale **3**. The dead-reckoned tracks (`/nav/path/*`) need no extension.
- **3D frame:** the Gazebo odometry frame `rc_cessna_stereo_0/odom` (x East,
  y North, z up). If Foxglove reports a missing frame, pick the one it offers
  (*Frame -> Display frame*).
- **Instruments:** they read plain message paths and cannot convert units, so
  the `instruments` user script provides degrees, m and m/s. Read the dials in
  these units: speed m/s (the face says KM/H), altimeter = barometric height,
  each number 100 m, variometer m/s (stops at +-1.95), turn coordinator: the
  mark is a standard-rate turn (3 deg/s).
- PX4 flight logs (`.ulg`, in `PX4-Autopilot/build/px4_sitl_default/rootfs/log/`)
  open in Foxglove directly.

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
