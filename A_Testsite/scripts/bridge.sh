#!/bin/bash
source /opt/ros/jazzy/setup.bash

IMAGES=""
for i in $(seq 1 90); do
  for t in $(gz topic -l 2>/dev/null | grep -iE 'image|camera|cam' | grep -v camera_info); do
    gz topic -i -t "$t" 2>/dev/null | grep -q 'gz.msgs.Image' && IMAGES="$IMAGES $t"
  done
  [ -n "$IMAGES" ] && break
  sleep 2
done
[ -z "$IMAGES" ] && { echo "bridge: no camera topics found"; exit 1; }

ARGS=()
for t in $IMAGES; do
  ARGS+=("${t}@sensor_msgs/msg/Image[gz.msgs.Image")
  base="${t%/image}"
  ARGS+=("${base}/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo")
done
echo "bridge: bridging ${IMAGES}"
exec ros2 run ros_gz_bridge parameter_bridge "${ARGS[@]}"