#!/usr/bin/env bash
# Runs one Final-Project challenge end-to-end in ROS 2 and records a rosbag.
#   ./scripts/run_challenge.sh static  [bag_name] [gui:=true|false]
#   ./scripts/run_challenge.sh dynamic [bag_name] [gui:=true|false]
# The race stops by itself after 10 laps (main_overtake_node exits); the bag is then closed cleanly.
set -e
MODE="${1:-static}"
BAG="${2:-rosbags/final_project/f1tenth_run_$([ "$MODE" = static ] && echo 01 || echo 02)}"
GUI="${3:-true}"
OPP_MAX_SPEED="${OPP_MAX_SPEED:-4.6}"
OPP_MIN_SPEED="${OPP_MIN_SPEED:-2.5}"

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_DIR"
if [ -z "$ROS_DISTRO" ]; then
  for d in humble jazzy foxy galactic iron; do
    if [ -f "/opt/ros/$d/setup.bash" ]; then
      ROS_DISTRO="$d"
      break
    fi
  done
fi
ROS_DISTRO="${ROS_DISTRO:-humble}"
# shellcheck disable=SC1090
source "/opt/ros/$ROS_DISTRO/setup.bash"
# shellcheck disable=SC1091
source install/setup.bash
mkdir -p "$(dirname "$BAG")" data/final_project
rm -rf "$BAG"

CSV_FILE="data/final_project/$([ "$MODE" = static ] && echo ros_challenge1_static_laps.csv || echo ros_challenge2_dynamic_laps.csv)"
rm -f "$CSV_FILE"

LAUNCH_ENV=()
if [ "$GUI" = "false" ]; then
  LAUNCH_ENV+=(DISPLAY=)
elif [ -d /mnt/wslg ] || grep -qi microsoft /proc/version 2>/dev/null; then
  LAUNCH_ENV+=(LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe)
fi

# Use Python SIG_DFL wrapper so backgrounding in non-interactive bash does not mask SIGINT
python3 -c 'import os, signal, sys; signal.signal(signal.SIGINT, signal.SIG_DFL); os.execvp(sys.argv[1], sys.argv[1:])' \
  env "${LAUNCH_ENV[@]}" ros2 launch f1tenth_gym_ros challenge_launch.py \
  mode:="$MODE" gui:="$GUI" record:=true bag_name:="$BAG" \
  opp_max_speed:="$OPP_MAX_SPEED" opp_min_speed:="$OPP_MIN_SPEED" &
LAUNCH_PID=$!

sleep 15   # let every node come up
while pgrep -f "main_overtake_node" > /dev/null; do sleep 2; done
echo ">> ego controller finished -> stopping recording"
sleep 3
kill -INT "$LAUNCH_PID" || true
for _ in $(seq 1 30); do
  kill -0 "$LAUNCH_PID" 2>/dev/null || break
  sleep 1
done
if kill -0 "$LAUNCH_PID" 2>/dev/null; then
  kill -TERM "$LAUNCH_PID" || true
  wait "$LAUNCH_PID" || true
else
  wait "$LAUNCH_PID" || true
fi

if [ ! -f "$CSV_FILE" ] || [ "$(wc -l < "$CSV_FILE")" -lt 11 ]; then
  echo "ERROR: Expected 10 completed laps in $CSV_FILE, found:"
  cat "$CSV_FILE" 2>/dev/null || echo "(missing)"
  exit 1
fi

echo ">> bag info:"
ros2 bag info "$BAG" | head -30
