#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if ! command -v ros2 >/dev/null 2>&1; then
  for distro in lyrical jazzy humble iron rolling; do
    if [ -f "/opt/ros/${distro}/setup.bash" ]; then
      source "/opt/ros/${distro}/setup.bash"
      break
    fi
  done
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export DISPLAY="${DISPLAY:-:0}"
echo "[launch] Starting UR5e Target Slider GUI (domain=${ROS_DOMAIN_ID})..."
python3 "${SCRIPT_DIR}/target_slider_gui.py"
