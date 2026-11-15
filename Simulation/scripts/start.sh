#!/bin/bash
# Container entry point (run.sh starts the container with it). Starts everything:
#   PX4 SITL + Gazebo (window unless HEADLESS=1), and once Gazebo runs the ROS 2
#   side (sim.launch.py): gz bridge, estimation, nav, pilot and the Foxglove bridge.
# This terminal becomes PX4's console (pxh>). Logs: Simulation/logs/session/.
S=/workspace/Simulation
LOG=$S/logs/session
source /opt/ros/jazzy/setup.bash
source /opt/ros_ws/install/setup.bash
mkdir -p $LOG && rm -f $LOG/*.log

bash $S/scripts/setup.sh || exit 1

# Our ROS 2 package (pure Python, takes a few seconds)
cd $S/ros2_ws
colcon build --symlink-install > $LOG/colcon.log 2>&1 || { cat $LOG/colcon.log; exit 1; }
source install/setup.bash

if [ -z "$HEADLESS" ]; then
  # Gazebo GUI plugin (C++): the camera follows the Cessna, the mouse orbits around it
  P=$S/gz_plugins
  { cmake -S $P/FollowOrbit -B $P/build -DCMAKE_BUILD_TYPE=Release && cmake --build $P/build -j4; } \
    > $LOG/follow_orbit.log 2>&1 || { tail -20 $LOG/follow_orbit.log; exit 1; }
elif [ -z "$DISPLAY" ]; then
  # No X server at all: the cameras render offscreen (EGL)
  export PX4_GZ_SIM_RENDER_ENGINE="ogre2 --headless-rendering"
fi

MicroXRCEAgent udp4 -p 8888 > $LOG/xrce_agent.log 2>&1 &

# The ROS side starts once Gazebo runs: PX4 checks `gz topic -l` for a world
# clock, and the bridge's clock subscription would make PX4 think Gazebo is
# already running (it then waits forever instead of starting it).
WORLD=${PX4_GZ_WORLD:-stereo_field}
(until gz service -l 2>/dev/null | grep -q "^/world/$WORLD/scene/info"; do sleep 1; done
 if [ -n "$ROSBAG" ]; then
   # All topics except the raw camera images (2 x 1080p x 10 Hz would be ~450 GB/h);
   # MCAP with zstd, sim-time stamps like the CSV logs. Opens in Foxglove.
   BAG=${STEREO_LOG_DIR:-$S/logs}/bag_$(date +%Y%m%d_%H%M%S)
   ros2 bag record --all-topics --use-sim-time -s mcap --storage-preset-profile zstd_fast \
     --exclude-regex '/stereo/(left|right)/image_raw|/vision/debug_image' -o $BAG \
     > $LOG/rosbag.log 2>&1 &
 fi
 ros2 launch stereo_attitude sim.launch.py world:=$WORLD > $LOG/ros.log 2>&1) &

# WSL: let QGroundControl on Windows connect automatically (waits for PX4)
bash $S/scripts/qgc_link.sh > $LOG/qgc_link.log 2>&1 &

# The plane's PX4 parameters (PX4_PARAM_*) and spawn height (make_plane.py),
# and the world's spawn heading (generated worlds: on the runway)
eval "$(tr -d '\r' < $S/models/rc_cessna_stereo_scaled/plane.env)"
ENV_FILE=$S/worlds/$WORLD.env
[ -f $ENV_FILE ] && eval "$(tr -d '\r' < $ENV_FILE)"
export PX4_GZ_MODEL_POSE=0,0,$PLANE_SPAWN_Z,0,0,${SPAWN_YAW:-0}

cat <<EOF

=====================================================================
 Simulation: world $WORLD, ${PLANE_SPAN:-4.8} m plane, Gazebo window: $([ -n "$HEADLESS" ] && echo off || echo on)
 Foxglove:   ws://localhost:8765   (layout: Simulation/foxglove/stereo_attitude_layout.json)
             Pilot tab: Take off -> Circle / Line / Attitude flight (d-pad = stick)
 Logs:       Simulation/logs/session/ros.log   (./run.sh logs)
 Shell:      ./run.sh shell        Stop: Ctrl+C here (or ./run.sh stop)
=====================================================================

EOF

cd $S/PX4-Autopilot
make px4_sitl gz_rc_cessna_stereo
# PX4 stopped (Ctrl+C): let a rosbag recorder (--bag) close its file before the container goes
pkill -TERM -f "ros2 bag record" 2> /dev/null && sleep 3   # (background: SIGINT is ignored)
