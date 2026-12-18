#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE="${1:-realtime}"
HZ="${2:-100}"
if [ $# -ge 2 ]; then shift 2; else shift $#; fi

if ! command -v ros2 >/dev/null 2>&1; then
  for distro in lyrical jazzy humble iron rolling; do
    if [ -f "/opt/ros/${distro}/setup.bash" ]; then
      source "/opt/ros/${distro}/setup.bash"
      break
    fi
  done
fi

for sp in /home/"${USER}"/mujoco/.venv/lib/python*/site-packages /home/tc63/mujoco/.venv/lib/python*/site-packages; do
  if [ -d "${sp}" ]; then
    export PYTHONPATH="${sp}${PYTHONPATH:+:$PYTHONPATH}"
    break
  fi
done

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export MUJOCO_GL="${MUJOCO_GL:-glfw}"
export DISPLAY="${DISPLAY:-:0}"

# 同时拉起 WSL2 侧 ROS2<->UDP 透传节点，退出时自动清理
python3 "${SCRIPT_DIR}/wsl_ros2_udp_relay.py" &
RELAY_PID=$!
trap 'kill ${RELAY_PID} 2>/dev/null || true' EXIT INT TERM

echo "[launch] Starting MuJoCo UR5e ROS 2 Bridge + Relay (mode=${MODE}, hz=${HZ}, domain=${ROS_DOMAIN_ID})..."
python3 "${SCRIPT_DIR}/mujoco_ur5e_node.py" --mode "${MODE}" --hz "${HZ}" "$@"
