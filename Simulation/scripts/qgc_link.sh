#!/bin/bash
# Lets QGroundControl on Windows connect automatically when the sim runs in WSL.
#
# PX4 SITL sends its ground-station MAVLink only to localhost:14550, and WSL's
# localhost is not Windows' localhost. This adds one more MAVLink link that
# sends to Windows directly (WSL's default gateway). QGC listens on UDP 14550
# by default, so it connects by itself. On native Linux nothing is needed.
grep -qi microsoft /proc/version || exit 0

# Default gateway = Windows. Read from /proc (the image has no `ip` command);
# the address is little-endian hex, e.g. 01C015AC -> 172.21.192.1
GW=$(awk '$2 == "00000000" {print $3; exit}' /proc/net/route)
[ -n "$GW" ] || { echo "qgc_link: no default gateway found"; exit 1; }
WINDOWS_IP=$(printf '%d.%d.%d.%d' 0x${GW:6:2} 0x${GW:4:2} 0x${GW:2:2} 0x${GW:0:2})

BIN=/workspace/Simulation/PX4-Autopilot/build/px4_sitl_default/bin

# Wait until PX4 is running (its mavlink module answers)
until $BIN/px4-mavlink status > /dev/null 2>&1; do sleep 2; done

$BIN/px4-mavlink start -x -u 18590 -r 4000000 -f -t "$WINDOWS_IP" -o 14550 \
  && echo "qgc_link: MAVLink to QGroundControl on Windows ($WINDOWS_IP:14550)"
