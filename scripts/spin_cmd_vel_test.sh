#!/usr/bin/env bash
# Publish a constant in-place rotation cmd_vel for localization/chassis testing.
# Usage:
#   ./scripts/spin_cmd_vel_test.sh            # default +0.3 rad/s
#   ./scripts/spin_cmd_vel_test.sh -0.3       # reverse rotation
#   W_RADPS=0.3 CMD_VEL_TOPIC=/cmd_vel ./scripts/spin_cmd_vel_test.sh
set -euo pipefail

W_RADPS="${1:-${W_RADPS:-0.3}}"
RATE_HZ="${RATE_HZ:-10}"
CMD_VEL_TOPIC="${CMD_VEL_TOPIC:-/cmd_vel}"

if [[ -f /opt/ros/humble/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
fi
if [[ -f "${HOME}/robot_xiaoxin_ws/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "${HOME}/robot_xiaoxin_ws/install/setup.bash"
elif [[ -f "$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/install/setup.bash"
fi

stop_robot() {
  echo
  echo "Sending stop command..."
  ros2 topic pub --once "${CMD_VEL_TOPIC}" geometry_msgs/msg/Twist \
    "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" >/dev/null
  echo "Stopped."
}

trap stop_robot INT TERM EXIT

echo "Publishing to ${CMD_VEL_TOPIC}:"
echo "  linear.x  = 0.0 m/s"
echo "  angular.z = ${W_RADPS} rad/s"
echo "  rate      = ${RATE_HZ} Hz"
echo
echo "Tip: cancel active Nav2 goals first, otherwise navigation may override /cmd_vel."
echo "Press Ctrl+C to stop."
echo

ros2 topic pub -r "${RATE_HZ}" "${CMD_VEL_TOPIC}" geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: ${W_RADPS}}}"
