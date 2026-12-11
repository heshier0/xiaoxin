#!/bin/bash

# 等待时间同步完成
echo "等待时间同步...当前系统时间: $(date '+%Y-%m-%d %H:%M:%S')"
MAX_WAIT=120
WAIT_COUNT=0

while [ $WAIT_COUNT -lt $MAX_WAIT ]; do
    # 方法1：检查 timedatectl 状态
    if timedatectl status | grep -q "System clock synchronized: yes"; then
	echo "时间同步完成！当前系统时间: $(date '+%Y-%m-%d %H:%M:%S')"
        break
    fi
    sleep 2
    WAIT_COUNT=$((WAIT_COUNT + 1))
done

# 1. 环境配置
#export RMW_IMPLEMENTATION=rmw_zenoh_cpp
#export RCUTILS_COLORIZED_OUTPUT=0
#export DISPLAY=:0
#export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=31
export RCUTILS_CONSOLE_OUTPUT_FORMAT="[{severity} {date_time_with_ms}] [{name}]: {message}"

source /opt/ros/humble/setup.bash
source /home/user/robot_xiaoxin_ws/install/setup.bash

: "${ROBOT_XIAOXIN_WS:=$HOME/robot_xiaoxin_ws}"
: "${ROBOT_MAP_DIR:=${ROBOT_XIAOXIN_WS}/maps}"
: "${ROBOT_STATE_DIR:=${ROBOT_XIAOXIN_WS}/robot_state}"
: "${ROBOT_LOG_DIR:=/home/user/robot_log}"
export ROBOT_MAP_DIR ROBOT_STATE_DIR ROBOT_LOG_DIR
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export RMW_FASTRTPS_USE_QOS_FROM_XML=0
export FASTRTPS_DEFAULT_PROFILES_FILE="${ROBOT_XIAOXIN_WS}/config/fastdds_tuning.xml"
mkdir -p "${ROBOT_MAP_DIR}" "${ROBOT_STATE_DIR}" "${ROBOT_LOG_DIR}"

export LD_LIBRARY_PATH=/usr/local/lib:$LD_LIBRARY_PATH
export ROS_LOG_DIR="$(mktemp -d "/tmp/robot-xiaoxin-ros-${UID}.XXXXXX")"
trap 'rm -rf -- "${ROS_LOG_DIR}"' EXIT
export ROS_NODE_PREFIX="bash -c 'case \"\$1\" in */lib/*/*) exec \"\$@\" --ros-args --disable-external-lib-logs;; *) exec \"\$@\";; esac' bash"
exec > >(python3 -m robot_server.daily_log "${ROBOT_LOG_DIR}") 2>&1

launch_ros() {
    ros2 launch --launch-prefix "${ROS_NODE_PREFIX}" "$@"
}

topic_has_sample() {
    local topic="$1"
    local timeout_sec="${2:-4}"
    timeout "${timeout_sec}" ros2 topic echo "${topic}" --once >/dev/null 2>&1
}

wait_for_topic_sample() {
    local topic="$1"
    local timeout_sec="${2:-20}"
    local start_ts
    start_ts=$(date +%s)
    while true; do
        if topic_has_sample "${topic}" 3; then
            echo "Topic ${topic} is publishing."
            return 0
        fi
        if [ $(( $(date +%s) - start_ts )) -ge "${timeout_sec}" ]; then
            echo "WARN: timeout waiting for topic ${topic}"
            return 1
        fi
        sleep 1
    done
}

restart_imu_driver() {
    echo "Restarting IMU node because /imu/data_raw has no samples..."
    pkill -f "yesense_std_ros2 yesense_node.launch.py" 2>/dev/null || true
    pkill -f "yesense_node_publisher" 2>/dev/null || true
    sleep 2
    pkill -9 -f "yesense_std_ros2 yesense_node.launch.py|yesense_node_publisher" 2>/dev/null || true
    sleep 2
    launch_ros yesense_std_ros2 yesense_node.launch.py &
    sleep 2
}

echo "Staring D435i Camera node..."
launch_ros realsense_bringup d435i.launch.py &

echo "Starting IMU node..."
launch_ros yesense_std_ros2 yesense_node.launch.py &

echo "Starting rosbridge servers..."
export ROBOT_ROSBRIDGE_PORT="${ROBOT_ROSBRIDGE_PORT:-9091}"
ros2 run rosbridge_server rosbridge_websocket --port "${ROBOT_ROSBRIDGE_PORT}" --ros-args -r __node:=rosbridge_websocket_9091 --disable-external-lib-logs &
#ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=9191 &

echo "Starting laser node..."
launch_ros slam_control laser.launch.py serial_no:=_143422072589 &
sleep 2

# 先起底盘/foot_state，再起轮速+EKF，最后 Nav2（需要 /odom 与 odom->base_link）
echo "Starting robot control (planner + chassis, publishes /foot_state)..."
launch_ros robot_5dof_planner robot_5dof_planner.launch.py start_robot_control:=true log_level:=info &
sleep 3

echo "Starting wheel odometry + EKF (/foot_state -> /wheel_odom -> /odom)..."
launch_ros slam_control wheel_odometry_ekf.launch.py &
sleep 2

if ! wait_for_topic_sample /imu/data_raw 12; then
    restart_imu_driver
    wait_for_topic_sample /imu/data_raw 12 || true
fi
wait_for_topic_sample /scan 12 || true
wait_for_topic_sample /odom 12 || true

echo "Starting robot_servers..."
# 重启后先结束旧 open_server，避免单例锁导致新进程秒退、2333 仍被旧代码占用
pkill -f "/opt/ros/humble/bin/ros2 run robot_server open_server" 2>/dev/null || true
pkill -f "robot_server/open_server" 2>/dev/null || true
sleep 0.5
ROBOT_MANAGED_NAV_CORE=true ros2 run robot_server open_server --ros-args --disable-external-lib-logs &
OPEN_SERVER_PID=$!
sleep 3

echo "Starting navigation..."
launch_ros slam_control navigation.launch.py launch_core:=false &





if wait "${OPEN_SERVER_PID}"; then
    echo "open_server exited unexpectedly"
    exit 1
else
    status=$?
    echo "open_server failed with status ${status}"
    exit "${status}"
fi
