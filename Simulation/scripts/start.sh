#!/bin/bash
# Container entry point: PX4 SITL + Gazebo (stereo_field world) + ROS 2 bridge.
source /opt/ros/jazzy/setup.bash
source /opt/ros_ws/install/setup.bash

/workspace/Simulation/scripts/setup.sh || exit 1

# Our ROS 2 package (pure Python, takes a few seconds)
cd /workspace/Simulation/ros2_ws
colcon build --symlink-install > /tmp/colcon.log 2>&1 || { cat /tmp/colcon.log; exit 1; }
source install/setup.bash

# Gazebo GUI plugin (C++): camera follows the Cessna, the mouse orbits around it
P=/workspace/Simulation/gz_plugins
{ cmake -S $P/FollowOrbit -B $P/build -DCMAKE_BUILD_TYPE=Release && cmake --build $P/build -j4; } \
  > /tmp/follow_orbit.log 2>&1 || { tail -20 /tmp/follow_orbit.log; exit 1; }

MicroXRCEAgent udp4 -p 8888 > /tmp/xrce_agent.log 2>&1 &

# Start the bridge only once Gazebo runs: PX4 checks `gz topic -l` for a world
# clock, and the bridge's clock subscription would make PX4 think Gazebo is
# already running (it then waits forever instead of starting it).
WORLD=${PX4_GZ_WORLD:-stereo_field}
(until gz service -l 2>/dev/null | grep -q "^/world/$WORLD/scene/info"; do sleep 1; done
 ros2 launch stereo_attitude bridge.launch.py world:=$WORLD > /tmp/bridge.log 2>&1) &

# WSL: let QGroundControl on Windows connect automatically (waits for PX4)
bash /workspace/Simulation/scripts/qgc_link.sh > /tmp/qgc_link.log 2>&1 &

# The plane's PX4 parameters (PX4_PARAM_*) and spawn height (make_plane.py),
# and the world's spawn heading (generated worlds: on the runway)
eval "$(tr -d '\r' < /workspace/Simulation/models/rc_cessna_stereo_scaled/plane.env)"
ENV_FILE=/workspace/Simulation/worlds/$WORLD.env
[ -f $ENV_FILE ] && eval "$(tr -d '\r' < $ENV_FILE)"
export PX4_GZ_MODEL_POSE=0,0,$PLANE_SPAWN_Z,0,0,${SPAWN_YAW:-0}

cd /workspace/Simulation/PX4-Autopilot
make px4_sitl gz_rc_cessna_stereo
