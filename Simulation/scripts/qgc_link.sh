#!/bin/bash
# WSL: an extra PX4 MAVLink link to QGroundControl on Windows (the default gateway), UDP 14550.
grep -qi microsoft /proc/version || exit 0

GW=$(awk '$2 == "00000000" {print $3; exit}' /proc/net/route)      # little-endian hex
[ -n "$GW" ] || { echo "qgc_link: no default gateway found"; exit 1; }
WINDOWS_IP=$(printf '%d.%d.%d.%d' 0x${GW:6:2} 0x${GW:4:2} 0x${GW:2:2} 0x${GW:0:2})

BIN=/workspace/Simulation/PX4-Autopilot/build/px4_sitl_default/bin
until $BIN/px4-mavlink status > /dev/null 2>&1; do sleep 2; done

$BIN/px4-mavlink start -x -u 18590 -r 4000000 -f -t "$WINDOWS_IP" -o 14550 \
  && echo "qgc_link: MAVLink to QGroundControl on Windows ($WINDOWS_IP:14550)"
