#!/bin/bash
# Container entry point: PX4 SITL + Gazebo, then the ROS side (sim.launch.py).
# This terminal becomes PX4's console. Logs: Simulation/logs/session/.
S=/workspace/Simulation
LOG=$S/logs/session
source /opt/ros/jazzy/setup.bash
source /opt/ros_ws/install/setup.bash
mkdir -p $LOG && rm -f $LOG/*.log

bash $S/scripts/setup.sh || exit 1

cd $S/ros2_ws
colcon build --symlink-install > $LOG/colcon.log 2>&1 || { cat $LOG/colcon.log; exit 1; }
source install/setup.bash

if [ -z "$HEADLESS" ]; then
  P=$S/gz_plugins      # GUI camera that follows the plane
  { cmake -S $P/FollowOrbit -B $P/build -DCMAKE_BUILD_TYPE=Release && cmake --build $P/build -j4; } \
    > $LOG/follow_orbit.log 2>&1 || { tail -20 $LOG/follow_orbit.log; exit 1; }
elif [ -z "$DISPLAY" ]; then
  export PX4_GZ_SIM_RENDER_ENGINE="ogre2 --headless-rendering"
fi

MicroXRCEAgent udp4 -p 8888 > $LOG/xrce_agent.log 2>&1 &

# The ROS side only once Gazebo runs: the bridge's clock subscription would make
# PX4 think Gazebo is already running, and it would never start it
WORLD=${PX4_GZ_WORLD:-stereo_field}
(until gz service -l 2>/dev/null | grep -q "^/world/$WORLD/scene/info"; do sleep 1; done
 if [ -n "$ROSBAG" ]; then
   BAG=${STEREO_LOG_DIR:-$S/logs}/bag_$(date +%Y%m%d_%H%M%S)
   ros2 bag record --all-topics --use-sim-time -s mcap --storage-preset-profile zstd_fast \
     --exclude-regex '/stereo/(left|right)/image_raw|/vision/debug_image' -o $BAG \
     > $LOG/rosbag.log 2>&1 &
 fi
 ros2 launch stereo_attitude sim.launch.py world:=$WORLD > $LOG/ros.log 2>&1) &

bash $S/scripts/qgc_link.sh > $LOG/qgc_link.log 2>&1 &

eval "$(tr -d '\r' < $S/models/rc_cessna_stereo_scaled/plane.env)"
ENV_FILE=$S/worlds/$WORLD.env
[ -f $ENV_FILE ] && eval "$(tr -d '\r' < $ENV_FILE)"
export PX4_GZ_MODEL_POSE=0,0,$PLANE_SPAWN_Z,0,0,${SPAWN_YAW:-0}

cat <<EOF

=====================================================================
 Simulation: world $WORLD, ${PLANE_SPAN:-4.8} m plane, Gazebo window: $([ -n "$HEADLESS" ] && echo off || echo on)
 Foxglove:   ws://localhost:8765   (layout: Simulation/foxglove/stereo_attitude_layout.json)
 Logs:       Simulation/logs/session/ros.log   (./run.sh logs)
 Shell:      ./run.sh shell        Stop: Ctrl+C here (or ./run.sh stop)
=====================================================================

EOF

cd $S/PX4-Autopilot
make px4_sitl gz_rc_cessna_stereo
# let a rosbag recorder close its file (it ignores SIGINT)
pkill -TERM -f "ros2 bag record" 2> /dev/null && sleep 3
