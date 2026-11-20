# Foxglove layout

Import `stereo_attitude_layout.json` once (*Layouts -> Import from file*) and connect to
`ws://localhost:8765`.

| Tab | Content |
|---|---|
| Pilot | top views (dead reckoning), status, buttons, the two d-pads, roll/pitch with the setpoint |
| Flight | left camera + matches, roll/pitch/yaw (truth, EKF, vision, gyro only), height, EKF error |
| Cockpit / 3D | 3D path with the dead-reckoned tracks, flight instruments |
| EKF | errors with the EKF 3 sigma, vision error, NIS |
| Biases / drift | gyro and magnetometer bias, true vs EKF |
| Sensors | gyro, accelerometer, magnetometer, barometer, motor |
| Cameras | left, right and the vision debug image |

- Stick d-pad (`/pilot/stick`): moves the roll/pitch setpoint while held; **Wings level** centres it.
  Second d-pad (`/pilot/speed`): airspeed setpoint and rudder. Teleop publish rate 20 Hz.
- A gamepad on `/joy` (`sensor_msgs/msg/Joy`) works too; axes in `config/params.yaml`.
- Optional extensions: *Flight Indicators* (instruments), *Odometry to Pose Converter* (3D trail;
  set position tolerance 5 m, lifetime 120 s). Without them only those panels are empty.
- The user scripts `attitude_error`, `sensors` and `instruments` compute errors, |B| and instrument
  units; `sensors` has the field model from `params.yaml`.
