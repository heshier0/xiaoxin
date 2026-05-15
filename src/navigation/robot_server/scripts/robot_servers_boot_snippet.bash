# Insert after: echo "Starting robot_servers..."
# Prevents stale open_server after systemd restart (singleton lock + port 2333 held by old PID).
# Match both `ros2 run ... open_server` wrapper and the real `.../robot_server/open_server` python.
pkill -f "/opt/ros/humble/bin/ros2 run robot_server open_server" 2>/dev/null || true
pkill -f "robot_server/open_server" 2>/dev/null || true
sleep 0.5
