#!/usr/bin/env bash
# Packaged form of the production startup sequence.  Its readiness order is
# intentional: chassis -> wheel/EKF -> required sensor topics -> navigation.
set -Eeuo pipefail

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
: "${ROBOT_LOG_DIR:=/var/log/robot-xiaoxin}"
: "${ROBOT_HTTP_PORT:=2333}"
: "${ROBOT_ROSBRIDGE_PORT:=9091}"
: "${ROBOT_ROSBRIDGE_PORT_SECONDARY:=9092}"
: "${ROBOT_LASER_SERIAL_NO:=_143422072589}"
export ROBOT_XIAOXIN_WS ROBOT_MAP_DIR ROBOT_STATE_DIR ROBOT_LOG_DIR
mkdir -p "${ROBOT_MAP_DIR}" "${ROBOT_STATE_DIR}" "${ROBOT_LOG_DIR}"
export LD_LIBRARY_PATH="/usr/local/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"

TIMESTAMP="$(date +%Y%m%d_%H%M)"
LOG_DIR="${ROBOT_LOG_DIR}"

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
  ros2 launch yesense_std_ros2 yesense_node.launch.py > "${LOG_DIR}/imu_${TIMESTAMP}.log" 2>&1 &
  sleep 2
}

echo 'Starting D435i Camera node...'
ros2 launch realsense_bringup d435i.launch.py > "${LOG_DIR}/d435i_${TIMESTAMP}.log" 2>&1 &
echo 'Starting IMU node...'
ros2 launch yesense_std_ros2 yesense_node.launch.py > "${LOG_DIR}/imu_${TIMESTAMP}.log" 2>&1 &
echo 'Starting rosbridge servers...'
ros2 run rosbridge_server rosbridge_websocket --port "${ROBOT_ROSBRIDGE_PORT}" > "${LOG_DIR}/bridge${ROBOT_ROSBRIDGE_PORT}_${TIMESTAMP}.log" 2>&1 &
ros2 run rosbridge_server rosbridge_websocket --port "${ROBOT_ROSBRIDGE_PORT_SECONDARY}" > "${LOG_DIR}/bridge${ROBOT_ROSBRIDGE_PORT_SECONDARY}_${TIMESTAMP}.log" 2>&1 &
echo 'Starting laser node...'
ros2 launch slam_control laser.launch.py "serial_no:=${ROBOT_LASER_SERIAL_NO}" > "${LOG_DIR}/log_laser_${TIMESTAMP}.log" 2>&1 &
sleep 2

echo 'Starting robot control (planner + chassis, publishes /foot_state)...'
ros2 launch robot_5dof_planner robot_5dof_planner.launch.py start_robot_control:=true log_level:=info > "${LOG_DIR}/log_planner_${TIMESTAMP}.log" 2>&1 &
sleep 3
echo 'Starting wheel odometry + EKF (/foot_state -> /wheel_odom -> /odom)...'
ros2 launch slam_control wheel_odometry_ekf.launch.py > "${LOG_DIR}/log_wheel_ekf_${TIMESTAMP}.log" 2>&1 &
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
ros2 run robot_server open_server --port "${ROBOT_HTTP_PORT}" > "${LOG_DIR}/log_server_${TIMESTAMP}.log" 2>&1 &
sleep 3
echo 'Starting navigation...'
ros2 launch slam_control navigation.launch.py > "${LOG_DIR}/log_nav_${TIMESTAMP}.log" 2>&1 &

while :; do sleep 10; done
