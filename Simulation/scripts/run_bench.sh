#!/bin/bash
# Vision Monte Carlo (report Section 5.4.7), no PX4: the static stereo rig is
# put at random positions, attitudes and heights (10-120 m), and the stereo
# roll/pitch is compared with the truth. Three runs: ORB, SIFT, ORB + image noise.
#   ./run.sh bench [samples per run, default 300]          (~5 min per run)
# Logs: Simulation/logs/bench_<time>_<detector>_noise<n>.csv -> scripts/evaluate.py
S=/workspace/Simulation
N=${1:-300}
source /opt/ros/jazzy/setup.bash
source /opt/ros_ws/install/setup.bash
cd $S/ros2_ws && colcon build --symlink-install > /dev/null && source install/setup.bash

TEX=$S/models/stereo_field_ground/materials/textures/ground.png
[ -f $TEX ] || { mkdir -p "$(dirname $TEX)"; python3 $S/scripts/make_ground_texture.py $TEX; }
[ -n "$DISPLAY" ] || HEADLESS_RENDERING=--headless-rendering

gz sim -s -r $HEADLESS_RENDERING $S/worlds/vision_bench.sdf > /tmp/bench_gz.log 2>&1 &
GZ=$!
until gz service -l 2>/dev/null | grep -q "^/world/vision_bench/scene/info"; do sleep 1; done
for run in "orb 0.0" "sift 0.0" "orb 8.0"; do
  set -- $run
  echo "=== bench: $1, image noise $2 grey levels, $N samples"
  ros2 launch stereo_attitude bench.launch.py samples:=$N detector:=$1 image_noise:=$2 \
    min_alt:=10.0 max_alt:=120.0 2>&1 | grep -E "samples|error|sigma|written"
done
kill $GZ
