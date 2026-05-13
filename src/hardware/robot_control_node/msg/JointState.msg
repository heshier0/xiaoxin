# JointState.msg
# 单个关节的完整状态

# 关节索引
string name

# 关节位置
int32 pos

# 关节速度
int16 speed

# 伺服状态
int16 servo_state

# 温度
int16 temperature

# 运行状态
int16 run_state

# 错误代码
int16 error_code

# 数据有效性
bool valid

# 状态时间戳（相对于主消息的时间偏移）
uint32 timestamp_offset_ms



