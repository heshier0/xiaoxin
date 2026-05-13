#HeadState.msg
#头部状态(位置)消息

#标准ROS2头部
std_msgs/Header header

#头部当前水平位置
uint32 v_current_pos

#头部当前垂直位置
uint32 h_current_pos

#头部水平总行程
uint32 v_total_travel

#头部垂直总行程
uint32 h_total_travel


