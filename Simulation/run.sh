#!/bin/bash
# The whole simulation with one command, on Linux and on Windows (WSL 2).
# Windows: double-click run.cmd, or run this script in the WSL (Ubuntu) terminal.
#
#   ./run.sh                      Gazebo window + PX4 + estimation + pilot + Foxglove bridge
#   ./run.sh --headless           the same without the Gazebo window (saves a lot of GPU/CPU);
#                                 Foxglove shows the cameras and everything else
#   ./run.sh --world teuge        real terrain: teuge (Teuge airfield NL, low flights),
#                                 pokrovsk (UA front, 3000 m), aau (AAU east campus DK, 3000 m;
#                                 needs DATAFORSYNINGEN_TOKEN in .env); default: stereo_field
#   ./run.sh --span 1             wing span [m] (default 4.8, the RQ-21A); --baseline 3.5
#   ./run.sh --bag                record a rosbag (MCAP, all topics but the raw camera images)
#                                 into logs/ (experiment: into each run's folder)
#   ./run.sh --speed 2            run the sim faster than real time (if the PC keeps up)
#   ./run.sh --cpu                render on the CPU even if a GPU is found
#   ./run.sh --no-foxglove        do not open the Foxglove app
#
#   ./run.sh shell                a shell in the running simulation
#   ./run.sh logs                 follow the ROS log (estimation status every second)
#   ./run.sh scenario [--only D]  fly the scripted evaluation flight (in the running sim)
#   ./run.sh experiment           the report's experiment flights, each in a fresh headless sim:
#                                 drift on at the ground, climb, 80 km survey; default
#                                 --world aau,pokrovsk --altitude 1000,2000,3000 (6 runs,
#                                 ~50 min each); also --distance 80 [km] --width 8000
#                                 --spacing 1000 [m] -> logs/experiments/<time>/<world>_<h>m/
#   ./run.sh bench [samples]      vision Monte Carlo, no PX4 (ORB, SIFT, image noise; ~15 min)
#   ./run.sh evaluate             tables and figures from the newest logs (logs/eval_*);
#                                 evaluate --summary logs/experiments/<time>: compare runs
#   ./run.sh stop                 stop the simulation
#   ./run.sh build                (re)build the Docker image (~17 min the first time)
set -e
cd "$(dirname "$(readlink -f "$0")")"
[ -d /snap/bin ] && PATH=$PATH:/snap/bin       # Ubuntu's snap Docker (WSL)
COMPOSE=(docker compose -f docker-compose.yml)
CONTAINER=px4_dev
IMAGE=robotteknologi-7-semester-px4
MODE=sim

say() { echo -e "\033[1;34m[run]\033[0m $*"; }
die() { echo -e "\033[1;31m[run]\033[0m $*" >&2; exit 1; }
running() { docker ps --format '{{.Names}}' | grep -qx $CONTAINER; }
TTY=(-i); [ -t 0 ] && TTY=(-it)      # -t only with a terminal (scripts, pipes)
# A rosbag recorder (--bag) must close its file before the container goes, else the
# MCAP has no index ("malformed"). SIGTERM: started in the background by start.sh,
# the recorder ignores SIGINT
stop_bag() {
  running && docker exec $CONTAINER pkill -TERM -f "ros2 bag record" > /dev/null 2>&1 && sleep 5 || true
}
# ROS processes started with docker exec use UDP only: Fast DDS' shared-memory
# transport cannot lock its port next to the running launch ("RTPS_TRANSPORT_SHM
# Error ... open_and_lock_file failed"), falls back to UDP anyway and only prints that
DDS_UDP=(-e FASTDDS_BUILTIN_TRANSPORTS=UDPv4)
in_container() {
  running || die "the simulation is not running (start it with ./run.sh)"
  docker exec "${TTY[@]}" "${DDS_UDP[@]}" $CONTAINER bash -ic "$*"
}

docker info > /dev/null 2>&1 || {
  if docker info 2>&1 | grep -qi 'permission denied'; then
    die "no permission for Docker: sudo usermod -aG docker \$USER, then log in again"
  fi
  die "Docker is not running (Linux: sudo systemctl start docker; WSL: wsl --shutdown, then retry)"
}

case "$1" in
  shell) in_container "exec bash"; exit ;;
  logs) in_container "tail -n 50 -f /workspace/Simulation/logs/session/ros.log"; exit ;;
  scenario) shift; in_container "ros2 run stereo_attitude scenario $*"; exit ;;
  evaluate) shift  # works with or without a running simulation
    docker run --rm "${TTY[@]}" -v "$(cd .. && pwd)":/workspace \
      -e STEREO_LOG_DIR=/workspace/Simulation/logs $IMAGE python3 /workspace/Simulation/scripts/evaluate.py "$@"; exit ;;
  bench) MODE=bench; shift; BENCH_ARGS=("$@"); set -- ;;
  experiment) MODE=experiment; shift ;;
  stop) stop_bag; docker rm -f $CONTAINER > /dev/null 2>&1 && say "stopped" || say "was not running"; exit ;;
  build) "${COMPOSE[@]}" build; exit ;;
esac

HEADLESS= ; CPU= ; OPEN_FOXGLOVE=1
WORLDS=aau,pokrovsk; ALTITUDES=1000,2000,3000; EXP_ARGS=()    # experiment mode
[ "$MODE" != sim ] && { HEADLESS=1; OPEN_FOXGLOVE=; }
experiment_only() { [ "$MODE" = experiment ] || die "$1 is an option of ./run.sh experiment"; }
while [ $# -gt 0 ]; do
  case "$1" in
    --headless) HEADLESS=1 ;;
    --bag) export ROSBAG=1 ;;
    --speed) export PX4_SIM_SPEED_FACTOR=$2; shift ;;
    --world) export PX4_GZ_WORLD=$2; WORLDS=$2; shift ;;
    --altitude) experiment_only "$1"; ALTITUDES=$2; shift ;;
    --distance|--width|--spacing|--ground) experiment_only "$1"; EXP_ARGS+=("$1" "$2"); shift ;;
    --span) export PLANE_SPAN=$2; shift ;;
    --baseline) export PLANE_BASELINE=$2; shift ;;
    --cpu) CPU=1 ;;
    --no-foxglove) OPEN_FOXGLOVE= ;;
    -h|--help) sed -n '2,30p' "$0"; exit ;;
    *) die "unknown option $1 (./run.sh --help)" ;;
  esac
  shift
done
export HEADLESS

# --- PX4 source (git submodule) and the Docker image -------------------------
if [ ! -f PX4-Autopilot/Makefile ]; then
  say "PX4 source missing: fetching the submodule (once, a few minutes) ..."
  git -c core.autocrlf=false submodule update --init --recursive \
    || die "submodule update failed (Windows: git config --global core.longpaths true)"
fi
if ! docker image inspect $IMAGE > /dev/null 2>&1; then
  say "building the Docker image (once, ~17 min) ..."
  "${COMPOSE[@]}" build
fi

# --- platform, display and GPU -------------------------------------------------
WSL=; grep -qi microsoft /proc/version && WSL=1
# The cameras render through the X display even without the Gazebo window;
# with no display at all they render offscreen (EGL, start.sh)
if [ -n "$WSL" ] && [ -d /mnt/wslg/.X11-unix ]; then
  export X11_SOCKET_DIR=/mnt/wslg/.X11-unix DISPLAY=${DISPLAY:-:0}
elif [ -n "$DISPLAY" ]; then
  export X11_SOCKET_DIR=/tmp/.X11-unix
  command -v xhost > /dev/null && xhost +local: > /dev/null 2>&1 || true
elif [ -z "$HEADLESS" ]; then
  say "no display found: starting without the Gazebo window (--headless)"
  HEADLESS=1
fi

GPU="CPU (llvmpipe)"
if [ -z "$CPU" ]; then
  if [ -n "$WSL" ] && [ -e /dev/dxg ]; then
    COMPOSE+=(-f docker/gpu-wsl.yml); GPU="WSL GPU (D3D12)"
  elif command -v nvidia-smi > /dev/null && nvidia-smi > /dev/null 2>&1; then
    if command -v nvidia-ctk > /dev/null || docker info 2>/dev/null | grep -qi nvidia; then
      COMPOSE+=(-f docker/gpu-nvidia.yml); GPU="NVIDIA ($(nvidia-smi --query-gpu=name --format=csv,noheader | head -1))"
    else
      say "NVIDIA GPU found, but no NVIDIA Container Toolkit: rendering on the CPU."
      say "  Install it for GPU rendering: https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/"
    fi
  elif [ -d /dev/dri ]; then
    COMPOSE+=(-f docker/gpu-dri.yml); GPU="Mesa (/dev/dri)"
  fi
fi

say "world ${PX4_GZ_WORLD:-stereo_field}, ${PLANE_SPAN:-4.8} m plane, rendering: $GPU," \
    "Gazebo window: $([ -n "$HEADLESS" ] && echo off || echo on)" \
    "${PX4_SIM_SPEED_FACTOR:+, speed x$PX4_SIM_SPEED_FACTOR}"

# --- Foxglove: open the app once the bridge is up -----------------------------
open_foxglove() {
  local url="foxglove://open?ds=foxglove-websocket&ds.url=ws://localhost:8765"
  for _ in $(seq 300); do      # up to 10 min: the first start builds PX4
    (exec 3<>/dev/tcp/127.0.0.1/8765) 2>/dev/null && break
    sleep 2
  done
  if [ -n "$WSL" ]; then
    reg.exe query 'HKCR\foxglove' > /dev/null 2>&1 || return 0
    powershell.exe -NoProfile -Command "Start-Process '$url'" > /dev/null 2>&1
  elif command -v xdg-open > /dev/null && [ -n "$(xdg-mime query default x-scheme-handler/foxglove 2>/dev/null)" ]; then
    xdg-open "$url" > /dev/null 2>&1
  fi
}
[ -n "$OPEN_FOXGLOVE" ] && { open_foxglove & }
trap 'kill $(jobs -p) 2> /dev/null' EXIT

# --- experiments: a fresh headless simulation per world and height -----------
run_experiments() {
  running && die "a simulation is running: stop it first (./run.sh stop)"
  local root=logs/experiments/$(date +%Y%m%d_%H%M%S) world alt dir sim waited status
  trap 'stop_bag; docker rm -f $CONTAINER > /dev/null 2>&1; pkill -P $$ -x sleep; kill $(jobs -p) 2> /dev/null' EXIT
  local worlds=(${WORLDS//,/ }) alts=(${ALTITUDES//,/ }) n=0
  local total=$(( ${#worlds[@]} * ${#alts[@]} ))
  for world in "${worlds[@]}"; do
    for alt in "${alts[@]}"; do
      dir=$root/${world}_${alt%.*}m
      mkdir -p "$dir"
      n=$((n + 1))
      say "experiment $n of $total: world $world, height $alt m -> Simulation/$dir"
      # PX4's console needs an open stdin (sleep keeps it open); logs go to $dir
      sleep infinity | PX4_GZ_WORLD=$world "${COMPOSE[@]}" run -T --rm --name $CONTAINER \
        -e STEREO_LOG_DIR=/workspace/Simulation/$dir px4 > "$dir/console.log" 2>&1 &
      sim=$!
      waited=0     # until the estimation runs (first start: PX4 build; big maps: ~2 min)
      until docker exec $CONTAINER pgrep -f stereo_attitude/attitude_ekf > /dev/null 2>&1; do
        sleep 5; waited=$((waited + 5))
        if [ $waited -gt 60 ] && ! running; then
          die "the simulation stopped while starting: Simulation/$dir/console.log"
        fi
      done
      docker exec "${DDS_UDP[@]}" $CONTAINER bash -c "source /opt/ros/jazzy/setup.bash; source /opt/ros_ws/install/setup.bash
        source /workspace/Simulation/ros2_ws/install/setup.bash
        ros2 run stereo_attitude experiment --altitude $alt ${EXP_ARGS[*]}" 2>&1 | tee "$dir/experiment.log"
      status=${PIPESTATUS[0]}
      if [ "$status" = 0 ]; then
        say "evaluating ..."
        docker exec $CONTAINER python3 /workspace/Simulation/scripts/evaluate.py --bench \
          > "$dir/evaluate.log" 2>&1 || say "evaluation failed: Simulation/$dir/evaluate.log"
      else
        say "experiment failed (exit $status): Simulation/$dir/experiment.log"
      fi
      cp logs/session/ros.log "$dir/" 2> /dev/null || true
      stop_bag
      docker rm -f $CONTAINER > /dev/null 2>&1 || true
      pkill -P $$ -x sleep || true
      wait $sim 2> /dev/null || true
    done
  done
  say "all experiments done: Simulation/$root"
  docker run --rm -v "$(cd .. && pwd)":/workspace $IMAGE \
    python3 /workspace/Simulation/scripts/evaluate.py --summary /workspace/Simulation/$root
}

if [ "$MODE" = experiment ]; then
  run_experiments
  exit
fi

if [ "$MODE" = bench ]; then
  "${COMPOSE[@]}" run --rm --name px4_bench px4 bash /workspace/Simulation/scripts/run_bench.sh "${BENCH_ARGS[@]}"
  exit
fi
docker rm -f $CONTAINER > /dev/null 2>&1 || true
"${COMPOSE[@]}" run --rm --name $CONTAINER px4
