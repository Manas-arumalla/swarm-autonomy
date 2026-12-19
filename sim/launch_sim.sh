#!/usr/bin/env bash
# Bring up the simulation substrate for the Swarm Autonomy ROS 2 graph.
#   1. Micro-XRCE-DDS-Agent  (PX4 <-> ROS 2 transport, UDP :8888)
#   2. N PX4 SITL instances sharing one Gazebo Harmonic world
#
# The ROS 2 application graph is launched separately:
#   ros2 launch swarm_autonomy_bringup multi_drone.launch.py num_drones:=N
#
# Each PX4 instance i gets PX4_UXRCE_DDS_NS=drone_i, so its topics appear as
# /drone_i/fmu/{in,out}/* — the same namespace multi_drone.launch.py gives drone i's
# nodes. (PX4's default is no prefix for instance 0 and px4_i otherwise, which the
# ROS graph would never see.) Instance i has MAVLink system id i+1; offboard_control
# addresses its commands accordingly.
#
# Env:
#   PX4_DIR   path to PX4-Autopilot (default ~/PX4-Autopilot)
#   N         number of vehicles (default 3)
#   WORLD     gz world name (default swarm_autonomy_city)
#   MODEL     PX4 sim model (default gz_x500_depth); AUTOSTART its airframe (default 4002)
#   HEADLESS  1 = no Gazebo GUI (default), 0 = show the GUI
#   AGENT     MicroXRCEAgent binary (default: on PATH)
set -euo pipefail

PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
N="${N:-3}"
WORLD="${WORLD:-swarm_autonomy_city}"
MODEL="${MODEL:-gz_x500_depth}"
AUTOSTART="${AUTOSTART:-4002}"
HEADLESS="${HEADLESS:-1}"
AGENT="${AGENT:-$(command -v MicroXRCEAgent || true)}"
HERE="$(cd "$(dirname "$0")" && pwd)"
BUILD="$PX4_DIR/build/px4_sitl_default"
LOG_DIR="${LOG_DIR:-/tmp/swarm_autonomy_sim}"

if [ -z "$AGENT" ] || [ ! -x "$AGENT" ]; then
  echo "MicroXRCEAgent not found — run scripts/setup.sh first, or set AGENT=..." >&2
  exit 1
fi
if [ ! -x "$BUILD/bin/px4" ]; then
  echo "PX4 SITL not built at $BUILD — run scripts/setup.sh first." >&2
  exit 1
fi

# Isolate our gz transport from other simulations on this machine, and pin it to
# loopback (VPN interfaces break gz multicast discovery).
export GZ_PARTITION="${GZ_PARTITION:-swarm_autonomy}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
export PX4_GZ_NO_FOLLOW=1
# PX4's gz resource/plugin paths; without them model spawns fail silently.
# shellcheck disable=SC1091
[ -f "$BUILD/rootfs/gz_env.sh" ] && . "$BUILD/rootfs/gz_env.sh"

# Make the repo's custom worlds available to PX4.
PX4_WORLDS_DIR="$PX4_DIR/Tools/simulation/gz/worlds"
for w in "$HERE"/worlds/*.sdf; do
  if [ -e "$w" ]; then cp -u "$w" "$PX4_WORLDS_DIR/" 2>/dev/null || true; fi
done
if [ ! -f "$PX4_WORLDS_DIR/$WORLD.sdf" ]; then
  echo "Unknown world '$WORLD' (not in $PX4_WORLDS_DIR)." >&2
  exit 1
fi

mkdir -p "$LOG_DIR"
PIDS=()
cleanup() { kill "${PIDS[@]}" 2>/dev/null || true; }
trap cleanup EXIT INT TERM

echo "[sim] starting Micro-XRCE-DDS-Agent on udp4 :8888"
"$AGENT" udp4 -p 8888 >"$LOG_DIR/agent.log" 2>&1 &
PIDS+=($!)

echo "[sim] spawning $N PX4 SITL vehicles ($MODEL) in world '$WORLD'"
cd "$BUILD"
for i in $(seq 0 $((N - 1))); do
  # Spawn along the clear y=-6 street of swarm_autonomy_city (no building at y=-6).
  POSE="$((i * 4 - 6)),-6,0.3"
  if [ "$i" -eq 0 ]; then
    # Instance 0 starts the gz server + world.
    if [ "$HEADLESS" = "1" ]; then HL=(env HEADLESS=1); else HL=(env -u HEADLESS); fi
    "${HL[@]}" PX4_GZ_WORLD="$WORLD" PX4_SYS_AUTOSTART="$AUTOSTART" PX4_SIM_MODEL="$MODEL" \
      PX4_GZ_MODEL_POSE="$POSE" PX4_UXRCE_DDS_NS="drone_$i" \
      ./bin/px4 -i "$i" -d >"$LOG_DIR/px4_$i.log" 2>&1 &
    PIDS+=($!)
    # Later instances join an existing world only if its clock topic is up; otherwise each
    # spawns its own default world. Wait for it rather than sleeping a fixed time.
    echo "  drone_$i -> starts world, waiting for /world/$WORLD/clock ..."
    for _ in $(seq 1 90); do
      gz topic -l 2>/dev/null | grep -q "^/world/$WORLD/clock" && break
      sleep 1
    done
  else
    # Instances i>0 join the running world (no PX4_GZ_WORLD).
    echo "  drone_$i -> joins at $POSE"
    env HEADLESS=1 PX4_SYS_AUTOSTART="$AUTOSTART" PX4_SIM_MODEL="$MODEL" \
      PX4_GZ_MODEL_POSE="$POSE" PX4_UXRCE_DDS_NS="drone_$i" \
      ./bin/px4 -i "$i" -d >"$LOG_DIR/px4_$i.log" 2>&1 &
    PIDS+=($!)
    sleep 3
  fi
done

echo "[sim] up: $N vehicles, topics under /drone_<i>/fmu/*, logs in $LOG_DIR. Ctrl-C to stop."
wait
