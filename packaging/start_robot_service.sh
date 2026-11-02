#!/usr/bin/env bash
# Packaged form of the production startup sequence.  Its readiness order is
# intentional: chassis -> wheel/EKF -> required sensor topics -> navigation.
set -Eeuo pipefail

: "${ROBOT_LOG_DIR:=/home/user/robot_log}"
mkdir -p "${ROBOT_LOG_DIR}"
export ROS_LOG_DIR="$(mktemp -d "/tmp/robot-xiaoxin-ros-${UID}.XXXXXX")"
trap 'rm -rf -- "${ROS_LOG_DIR}"' EXIT
export ROS_NODE_PREFIX="bash -c 'case \"\$1\" in */lib/*/*) exec \"\$@\" --ros-args --disable-external-lib-logs;; *) exec \"\$@\";; esac' bash"
exec > >(python3 "$(dirname "${BASH_SOURCE[0]}")/daily_log.py" "${ROBOT_LOG_DIR}") 2>&1

echo "等待时间同步...当前系统时间: $(date '+%Y-%m-%d %H:%M:%S')"
deadline=$((SECONDS + 30))
while [[ ! -e /run/systemd/timesync/synchronized ]] && ((SECONDS < deadline)); do
  sleep 1
done
if [[ -e /run/systemd/timesync/synchronized ]]; then
  echo "时间同步完成！当前系统时间: $(date '+%Y-%m-%d %H:%M:%S')"
else
  echo "WARN: 30 秒内未完成时间同步，继续启动机器人服务"
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-31}"
export RCUTILS_CONSOLE_OUTPUT_FORMAT='[{severity} {date_time_with_ms}] [{name}]: {message}'
source /opt/ros/humble/setup.bash
source /opt/robot-xiaoxin/install/setup.bash
source /opt/robot-xiaoxin/underlay/yesense/install/setup.bash

: "${ROBOT_XIAOXIN_WS:=/var/lib/robot-xiaoxin}"
: "${ROBOT_MAP_DIR:=${ROBOT_XIAOXIN_WS}/maps}"
: "${ROBOT_STATE_DIR:=${ROBOT_XIAOXIN_WS}/state}"
: "${ROBOT_HTTP_PORT:=2333}"
: "${ROBOT_ROSBRIDGE_PORT:=9091}"
: "${ROBOT_ROSBRIDGE_PORT_SECONDARY:=9092}"
: "${ROBOT_LASER_SERIAL_NO:=_143422072589}"
export ROBOT_XIAOXIN_WS ROBOT_MAP_DIR ROBOT_STATE_DIR ROBOT_LOG_DIR
mkdir -p "${ROBOT_MAP_DIR}" "${ROBOT_STATE_DIR}" "${ROBOT_LOG_DIR}"
export LD_LIBRARY_PATH="/usr/local/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"


launch_ros() {
    ros2 launch --launch-prefix "${ROS_NODE_PREFIX}" "$@"
}

topic_has_sample() {
  timeout "${2:-4}" ros2 topic echo "$1" --once >/dev/null 2>&1
}

wait_for_topic_sample() {
  local topic="$1" timeout_sec="${2:-20}" start_ts
  start_ts=$(date +%s)
  while ! topic_has_sample "${topic}" 3; do
    if (( $(date +%s) - start_ts >= timeout_sec )); then
      echo "WARN: timeout waiting for topic ${topic}"
      return 1
    fi
    sleep 1
  done
  echo "Topic ${topic} is publishing."
}

restart_imu_driver() {
  echo 'Restarting IMU node because /imu/data_raw has no samples...'
  pkill -f 'yesense_std_ros2 yesense_node.launch.py|yesense_node_publisher' 2>/dev/null || true
  sleep 2
  pkill -9 -f 'yesense_std_ros2 yesense_node.launch.py|yesense_node_publisher' 2>/dev/null || true
  sleep 2
  launch_ros yesense_std_ros2 yesense_node.launch.py &
  sleep 2
}

echo 'Starting D435i Camera node...'
launch_ros realsense_bringup d435i.launch.py &
echo 'Starting IMU node...'
launch_ros yesense_std_ros2 yesense_node.launch.py &
echo 'Starting rosbridge servers...'
ros2 run rosbridge_server rosbridge_websocket --port "${ROBOT_ROSBRIDGE_PORT}" --ros-args --disable-external-lib-logs &
ros2 run rosbridge_server rosbridge_websocket --port "${ROBOT_ROSBRIDGE_PORT_SECONDARY}" --ros-args --disable-external-lib-logs &
echo 'Starting laser node...'
launch_ros slam_control laser.launch.py "serial_no:=${ROBOT_LASER_SERIAL_NO}" &
sleep 2

echo 'Starting robot control (planner + chassis, publishes /foot_state)...'
launch_ros robot_5dof_planner robot_5dof_planner.launch.py start_robot_control:=true log_level:=info &
sleep 3
echo 'Starting wheel odometry + EKF (/foot_state -> /wheel_odom -> /odom)...'
launch_ros slam_control wheel_odometry_ekf.launch.py &
sleep 2

if ! wait_for_topic_sample /imu/data_raw 12; then
  restart_imu_driver
  wait_for_topic_sample /imu/data_raw 12 || true
fi
wait_for_topic_sample /scan 12 || true
wait_for_topic_sample /odom 12 || true

echo 'Starting robot_server...'
pkill -f '/opt/ros/humble/bin/ros2 run robot_server open_server|robot_server/open_server' 2>/dev/null || true
sleep 0.5
ros2 run robot_server open_server --port "${ROBOT_HTTP_PORT}" --ros-args --disable-external-lib-logs &
OPEN_SERVER_PID=$!
sleep 3
echo 'Starting navigation...'
launch_ros slam_control navigation.launch.py &

if wait "${OPEN_SERVER_PID}"; then
  echo 'open_server exited unexpectedly'
  exit 1
else
  status=$?
  echo "open_server failed with status ${status}"
  exit "${status}"
fi
