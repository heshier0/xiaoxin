# 常用命令
```shell
apt install ros-humble-desktop ros-humble-navigation2 ros-humble-geographic-msgs  libgeographic-dev
# 安装colcon 
sudo apt install python3-colcon-common-extensions -y
# 安装pcap(雷达驱动需要)
sudo apt install libpcap-dev -y

# rosdep安装依赖
rosdep update
rosdep install --from-paths src --ignore-src -r -y

## 编译
rm -rf build install log  
colcon build --parallel-workers 1
# 软链接
colcon build --symlink-install

# 启动robot_server
ros2 run robot_server open_server --port 2333   # 不加port默认是2333端口

# 启动rosbridge
ros2 run rosbridge_server rosbridge_websocket --port 9091

# 连接wifi
sudo nmcli  dev wifi connect "WSY_AP_5G" password "wsy123456" ifname wlan0

# 压缩
tar -czf install.tar.gz install
# 解压
tar -xzf install.tar.gz

# 注意ROS2默认可以局域网通信，通过设置不同的DOMAIN_ID可以区分域
export ROS_DOMAIN_ID=99
echo $ROS_DOMAIN_ID

ros2 lifecycle set /map_server activate

# 在ros2 launch之前设置打印信息
export RCUTILS_CONSOLE_OUTPUT_FORMAT="[{severity}][{time}][{name}][{function_name}:{line_number}] {message}"

ros2 bag record /scan
ros2 bag record /scan /tf_static /imu/data_raw

ros2 launch slam_control navigation.launch.py

# 单独开雷达
ros2 run lslidar_driver lslidar_driver_node \
  --ros-args \
  -r __ns:=/x10 \
  --remap /x10/scan:=/scan \
  --params-file $(ros2 pkg prefix slam_control)/share/slam_control/params/lslidar_x10.yaml

# 单独发保存地图
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState "{filename: '$ROBOT_XIAOXIN_WS/maps/myfloor3.pbstream'}"

# 查看日志
sudo journalctl -u xiaoxin.service -f

ros2 node list --no-daemon

# 时间戳修改格式
export RCUTILS_CONSOLE_OUTPUT_FORMAT="[{severity} {date_time_with_ms}] [{name}]: {message}"
# 录制数据包
ros2 bag record /scan /odom -d 600 -o ros_log/bags

# 激光坐标系（与 laser.launch.py 一致，仅调试时手动发布）
ros2 run tf2_ros static_transform_publisher 0.294 0 0 0 0 3.14159 base_link laser_link

# 深度相机见 src/drivers/realsense_bringup
# ros2 launch realsense_bringup d435i.launch.py

# ArUco 回充检测器和控制器已由 navigation.launch.py 启动
ros2 topic echo /docking/marker_pose

# 直接发速度
ros2 topic pub --rate 20 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.1}}'

# 直接启动定位
ros2 launch slam_control localization.launch.py map_filename:=$ROBOT_XIAOXIN_WS/maps/myfloor3

ros2 bag play <your_bag_file> --topics /scan /tf_static /imu/data_raw --clock
ros2 run rviz2 rviz2 --ros-args -p use_sim_time:=true

# 向日葵
/usr/local/sunlogin/bin/sunloginclient

# 代替rosbridge
sudo apt install ros-humble-foxglove-bridge
ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=9191

# rosbag优化
sudo apt install ros-humble-rosbag2-storage-mcap
ros2 bag record -a -s mcap  # 录制时 -s 指定 mcap
# 安装管理崩溃的工具
sudo apt install systemd-coredump
coredumpctl info  # 查看崩溃进程的PID
sudo coredumpctl debug 15070  # 直接gdb看崩溃点
```



# zenoh
```shell
# 安装
sudo apt install ros-humble-rmw-zenoh-cpp

# 设置
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
# 开启中心节点
ros2 run rmw_zenoh_cpp rmw_zenohd
```




# 整体架构
## launch文件
- navigation.launch.py    
负责启动 navigation2 等固定节点, 在xiaoxin.service中启动
- laser.launch.py          
启动激光节点
- locolization.launch.py    
定位
- mapping.launch.py         
建图

## 地图编辑工具  map_editor.py  
- 地图编辑器，独立的ui工具，通过http请求功能，通过rosbridge监听数据
- 切换定位/建图模式 (转发给httpserver)
- 添加工位，重定位，发布导航任务
- 发布任务时自动测试点位是否可达
- WASD可控制机器人

## 简易的PGM编辑器 pgm_editor.py
- 擦除黑点
- 增加黑色区域

## release.py 版本发布与同步 (自动化更新版本号与打Tag)
- ./release.py 4.1.0  # 会自动修改 slam_control, map_edit 的 package.xml 以及 map_editor 标题并打 git Tag

## http_server.py          
接收http请求，给 navigation2 转发导航任务 / 地图管理等，业务管理类？？
  - POST /go_home
  - POST /navigate_to_pose, 
  - POST /follow_waypoints, 
  - POST /start_mapping, 
  - POST /save_map, 
  - POST /change_map, 
  - GET  /current_pose, 
  - GET  /nav_state
  - POST /check_reachability    # 测试点位是否可达

## 模式切换 slam_process_manager.py
定位/建图模式在线切换，地图切换，通过切换mappling.launch和localization.launch（切换时重启cartograhper_node）实现

## 充电对接 auto_docking_node.py

`camera_lower` 的深度点云继续供 Nav2 避障使用；ArUco 节点只共享彩色图像，且只在回充视觉阶段处理帧。

```shell
# 构建
cd $ROBOT_XIAOXIN_WS
colcon build --packages-select slam_control robot_server --merge-install
source install/setup.bash

# 检查相机话题和 TF
ros2 topic hz /camera_lower/camera_lower/color/image_raw
ros2 topic echo /camera_lower/camera_lower/color/camera_info --once
ros2 run tf2_ros tf2_echo base_link camera_lower_color_optical_frame

# 无运动标定：临时允许空闲状态识别
ros2 param set /aruco_detector detect_while_idle true
ros2 topic echo /docking/marker_pose

# 首次使用必须先标定 config/docking.yaml，并确认 calibration_confirmed=true
# 正常回充由 /go_home 接口先调用 Nav2 到预停靠点，再自动进入视觉阶段
# 单独调试近距离视觉阶段
ros2 service call /auto_dock/start std_srvs/srv/Trigger '{}'
# 取消回充
ros2 service call /auto_dock/cancel std_srvs/srv/Trigger '{}'
# 离开充电桩
ros2 service call /auto_dock/leave std_srvs/srv/Trigger '{}'
# 查询详细状态和视觉测量
ros2 topic echo /auto_dock/state
ros2 topic echo /docking/marker_pose
ros2 topic echo /docking/aruco_reprojection_error
```

前置相机方案先面对码完成视觉对准，再原地转身并限距倒车。必须实测
`target_marker_x_m` 和 `blind_reverse_distance_m`；未确认标定时控制器会拒绝运动。

## 其它说明
  日志放在/home/user/ros_log中
  param/nav2_params_origin.yaml 中配置navigation2的参数
  由cartographer发布/odom nav_msgs/Odometry 话题

## 源码优化
### 定位部分
- 定位重启以后读取save_pose.json中保存的文件进行初始化
- 监听/initialpose，用于UI重定位
- 重定位优化，pose_graph 中实现。通过拼接轨迹0的所有submap成为global_grid_map，在该地图上进行搜索
- 如果submap的最大node数小于0,表示无node上限，即进入single submap模式
- 前端里程计如果匹配时发生jump，会保存PPM图像，红色表示位姿推测器的点云，绿色表示CSM点云，蓝色表示ceres点云
- 2026.2.4 update_mapping.launch.py  可动态更新地图。注意保存地图的时候不管是从零建图还是增量建图都要保证新的轨迹超过1个submap，否则节点会崩溃
### 规控部分
- pnc/nav2_controller_server 增加根据激光点range值进行停障判断（换算到base坐标系）停止阈值0.35+vx
- simple_progress_checker增加检测角度变化
- pnc/nav2_pure_pursuit 优化
- 超声波话题 /ultrasonic_ranges  std::msgs:msg::Int16MultiArray类型：nav2_controller_server接收1和5，back_up接收 2、3、4，检测阈值0.15m  

### TODO
  
- 超声波 range_sersor_layer
