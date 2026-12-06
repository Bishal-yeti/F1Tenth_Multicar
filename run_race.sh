#!/usr/bin/env bash
# ==============================================================================
# F1Tenth_Multicar Launcher (Sakhir_map_edited_01)
#
# Usage:
#   ./run_race.sh               (Interactive menu)
#   ./run_race.sh static        (Challenge 1: Solo Static Obstacles — main_overtake_node)
#   ./run_race.sh static_lidar  (Solo Comparison: lidar_race_node on Sakhir_map_edited_01)
#   ./run_race.sh dynamic       (Challenge 2: 4-Car Dynamic Overtaking @ 5 m spacing)
#   ./run_race.sh bench         (Headless 10-lap 4-car RK4 benchmark — no RViz2)
#   ./run_race.sh guide         (Display Technical Report & Oral Defense Reference)
# ==============================================================================
set -e

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$REPO_DIR"

for d in humble jazzy foxy galactic iron; do
  if [ -f "/opt/ros/$d/setup.bash" ]; then
    ROS_DISTRO="$d"
    break
  fi
done

if [ -z "$ROS_DISTRO" ]; then
  echo "ROS 2 is not detected. Run './setup_f1tenth.sh' first."
  exit 1
fi

# shellcheck disable=SC1090
source "/opt/ros/$ROS_DISTRO/setup.bash"

if [ -f "$REPO_DIR/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$REPO_DIR/install/setup.bash"
else
  echo "Workspace not built yet. Running colcon build..."
  colcon build --symlink-install
  # shellcheck disable=SC1091
  source "$REPO_DIR/install/setup.bash"
fi

ensure_rviz_map_ready() {
  if [ -d /mnt/wslg ] || grep -qi microsoft /proc/version 2>/dev/null; then
    export LIBGL_ALWAYS_SOFTWARE=1
    export GALLIUM_DRIVER=llvmpipe
  fi

  local frag="/opt/ros/$ROS_DISTRO/share/rviz_rendering/ogre_media/materials/glsl120/indexed_8bit_image.frag"
  local mat="/opt/ros/$ROS_DISTRO/share/rviz_rendering/ogre_media/materials/scripts/indexed_8bit_image.material"
  if [ -f "$frag" ] && ! grep -q "Single-sampler GLSL 120" "$frag"; then
    sudo bash -c "cat << 'EOF' > \"$frag\"
#version 120

// Single-sampler GLSL 120 shader (eliminates sampler2D/sampler1D unit 0 link conflict on all GPUs)
varying vec2 UV;
uniform sampler2D eight_bit_image;
uniform float alpha;

void main()
{
  float raw = texture2D( eight_bit_image, UV ).x * 255.0;
  vec3 rgb;
  if (raw <= 100.5) {
    float g = clamp(1.0 - (raw / 100.0), 0.0, 1.0);
    rgb = vec3(g, g, g);
  } else {
    rgb = vec3(0.804, 0.804, 0.804);
  }
  gl_FragColor = vec4( rgb, alpha );
}
EOF"
    if [ -f "$mat" ]; then
      sudo sed -i 's/^\([[:space:]]*\)param_named palette int 1/\1\/\/ param_named palette int 1/' "$mat" || true
    fi
  fi
}

ACTION="$1"
if [ -z "$ACTION" ]; then
  echo "=============================================================================="
  echo "  F1Tenth_Multicar Launcher (Sakhir_map_edited_01 | ROS 2 $ROS_DISTRO)"
  echo "=============================================================================="
  echo "  [1] static        - Challenge 1: Solo Static Obstacles (main_overtake_node)"
  echo "  [2] static_lidar  - Solo Comparison: lidar_race_node on Sakhir_map_edited_01"
  echo "  [3] dynamic       - Challenge 2: 4-Car Dynamic Overtaking (1 Ego + 3 Opponents)"
  echo "  [4] bench         - Headless 10-lap 4-car physics benchmark (no GUI)"
  echo "  [5] guide         - View Final Project Technical Report (docs/FINAL_PROJECT.md)"
  echo "=============================================================================="
  read -r -p "Choose an option [1-5] (Default 3: dynamic): " choice
  case "$choice" in
    1)    ACTION="static" ;;
    2)    ACTION="static_lidar" ;;
    ""|3) ACTION="dynamic" ;;
    4)    ACTION="bench" ;;
    5)    ACTION="guide" ;;
    *)    echo "Invalid choice."; exit 1 ;;
  esac
fi

case "$ACTION" in
  static)
    ensure_rviz_map_ready
    exec ros2 launch f1tenth_gym_ros challenge_launch.py mode:=static
    ;;
  static_lidar)
    ensure_rviz_map_ready
    exec ros2 launch f1tenth_gym_ros challenge_launch.py mode:=static_lidar
    ;;
  dynamic)
    ensure_rviz_map_ready
    exec ros2 launch f1tenth_gym_ros challenge_launch.py mode:=dynamic
    ;;
  bench)
    exec python3 "$REPO_DIR/scripts/competition_sim.py" --mode dynamic --laps 10 --num-opp 3
    ;;
  guide)
    if command -v less >/dev/null 2>&1; then
      less "$REPO_DIR/docs/FINAL_PROJECT.md"
    else
      cat "$REPO_DIR/docs/FINAL_PROJECT.md"
    fi
    ;;
  *)
    echo "Usage: ./run_race.sh [static|static_lidar|dynamic|bench|guide]"
    exit 1
    ;;
esac
