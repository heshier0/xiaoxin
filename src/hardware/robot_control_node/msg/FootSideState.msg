#FootSideState.msg
#轮子单侧状态消息

#标准ROS2头部
std_msgs/Header header

#所有轮子的状态数组
JointState[] joints

#全局时间戳
builtin_interfaces/Time stamp

#消息序列号
uint32 seq

#臂侧标识
string foot_side
uint8 FOOT_SIDE_LEFT = 0
uint8 FOOT_SIDE_RIGHT = 1

#操作模式
uint8 operation_mode
uint8 MODE_IDLE = 0
uint8 MODE_TEACHING = 1
uint8 MODE_AUTO = 2
uint8 MODE_ERROR = 3