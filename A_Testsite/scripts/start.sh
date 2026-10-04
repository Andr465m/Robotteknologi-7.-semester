#!/bin/bash
source /opt/ros/jazzy/setup.bash
source /opt/ros_ws/install/setup.bash

/workspace/A_Testsite/scripts/setup.sh

MicroXRCEAgent udp4 -p 8888 > /tmp/xrce_agent.log 2>&1 &
/workspace/A_Testsite/scripts/bridge.sh > /tmp/bridge.log 2>&1 &

cd /workspace/A_Testsite/PX4-Autopilot
make px4_sitl gz_rc_cessna_stereo