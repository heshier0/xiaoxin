#HandSideState.msg
#灵巧手各电机状态

#标准ROS2头部
std_msgs/Header header

# ============ 基础配置 ============
# 灵巧手侧标识
string hand_side
uint8 HAND_SIDE_LEFT = 1
uint8 HAND_SIDE_RIGHT = 2

# 名称
string name

# ============ 关节状态数据 ============
# 位置（单位：脉冲计数或微弧度）
int16[9] positions

# 速度（单位：脉冲/秒或度/秒）
int16[9] velocities

# 负载
int16[9] loads

# 电压
int16[9] voltages

# 温度
int16[9] temperatures

# 错误标识
int16[9] error_flags

# 移动标识
int16[9] move_flags

# 电流
int16[9] currents

# 压力值
int16[9] pressures