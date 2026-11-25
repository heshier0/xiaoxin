#pragma once


//灵巧手寄存器地址
#define RIGHT_HAND_ID          0x1
#define LEFT_HAND_ID           0x2

#define POS_SET_ADDR        1142    /*0-4095, 实际可设值500-3500*/
#define SPEED_SET_ADDR      1151    /*1-3400*/
#define TORQUE_ADDR         1160
#define POS_ACT_ADDR        1169   // readonly
#define SPEED_ACT_ADDR      1178
#define LOAD_ACT_ADDR       1187
#define VOLTAGE_ACT_ADDR    1196
#define TEMPER_ACT_ADDR     1205
#define ERROR_FLAG_ADDR     1214
#define MOVE_FLAG_ADDR      1223    /* 1:正在移动 0:待机 */
#define CURRENT_ACT_ADDR    1232
#define PRESSURE_ADDR       1241    /*压力传感器*/

#define POS_ADDR_LEN        9
#define SPEED_ADDR_LEN      9
#define LOAD_ADDR_LEN       9
#define VOLTAGE_ADDR_LEN    9
#define TEMPER_ADDR_LEN     9
#define ERROR_FLAGS_LEN     9
#define MOVE_FLAGS_LEN      9
#define CURRENT_ADDR_LEN    9
#define PRESSURE_ADDR_LEN   4

//arm address
#define RIGHT_ARM_JOINT1    201
#define RIGHT_ARM_JOINT2    202
#define RIGHT_ARM_JOINT3    203
#define RIGHT_ARM_JOINT4    204
#define RIGHT_ARM_JOINT5    205

#define LEFT_ARM_JOINT1     101
#define LEFT_ARM_JOINT2     102
#define LEFT_ARM_JOINT3     103
#define LEFT_ARM_JOINT4     104
#define LEFT_ARM_JOINT5     105

#define STEP_PER_CYCLE     32768

#define VERSION_INFO        0x0000
#define BAUDRATE            0x0001
#define DEVICE_ID           0x0002
#define MOTOR_TEMP          0x0003      //read only
#define SERVO_STATUS        0x0010
#define ENCODER1_POS_H      0x0013      // read only
#define ENCODER1_POS_L      0x0014      // read only
#define ENCODER2_POS_H      0x0015      // read only
#define ENCODER2_POS_L      0x0016      // read only
#define DRIVER_CURRENT      0x0019      // read only
#define RUNNING_STATUS      0x001A      // read only
#define FAULT_CODE          0x001B
#define CURRENT_LIMIT       0x001E
#define POSITION_KP         0x0020
#define POSITION_KI         0x0021
#define POSITION_KD         0x0022
#define MAX_ACCELERATION    0x0027
#define MAX_DECELERATION    0x0028
#define SAVE_PARAMS         0x002D      //write only
#define TARGET_SPEED        0x002E
#define SPEED_MODE          0x002F
#define CURRENT_MODE        0x0030
#define SET_HOME            0x0031      //write only
#define RETURN_HOME         0x0032      //write only
#define STOP_MOVE           0x0033      //write only
#define TARGET_POS_H        0x0081      //write only
#define TARGET_POS_L        0x0082      //write only
#define ROTATE_CIRCLE       0x0083

//BATTERY
#define BATTERY_ID              0x1
#define BATTERY_VOLTAGE         0x0000          //read only (value * 100 0B74 2932 29.32V)
#define BATTERY_CELL_COUNT      0x0001          //read only (20)
#define BATTERY_SOC             0x0002          //read only (percent: 90%)
#define BATTERY_CAP_REMAIN      0x0003          //read only (value * 100 065E 1630 16.30Ah)
#define BATTERY_SOH             0x0004          //read only (percent： 90%)
#define BATTERY_CHARGE_CURRENT  0x0005          //read onlly (0A)
#define BATTERY_AMBIENT_TEMP    0x0006          //read only (℃)
#define BATTERY_CELL_TEMP_MIN   0x0007          //read only
#define BATTERY_BOARD_TEMP      0x0008          //read only
#define BATTERY_CELL1_VOLTAGE   0x0009          //read only (value * 1000 0CFD 3325 3.325V)
#define BATTERY_CELL2_VOLTAGE   0x000A          //read only
#define BATTERY_CELL3_VOLTAGE   0x000B          //read only
#define BATTERY_CELL4_VOLTAGE   0x000C          //read only 
#define BATTERY_CELL5_VOLTAGE   0x000D          //read only
#define BATTERY_CELL6_VOLTAGE   0x000E          //read only
#define BATTERY_CELL7_VOLTAGE   0x000F          //read only
#define BATTERY_CELL8_VOLTAGE   0x0010          //read only
#define BATTERY_CELL9_VOLTAGE   0x0011          //read only 
#define BATTERY_CELL10_VOLTAGE   0x0012          //read only
#define BATTERY_CELL11_VOLTAGE   0x0013          //read only
#define BATTERY_CELL12_VOLTAGE   0x0014          //read only
#define BATTERY_CELL13_VOLTAGE   0x0015          //read only
#define BATTERY_CELL14_VOLTAGE   0x0016          //read only 
#define BATTERY_CELL15_VOLTAGE   0x0017          //read only
#define BATTERY_CELL16_VOLTAGE   0x0018          //read only
#define BATTERY_CELL17_VOLTAGE   0x0019          //read only
#define BATTERY_CELL18_VOLTAGE   0x001A          //read only
#define BATTERY_CELL19_VOLTAGE   0x001B          //read only 
#define BATTERY_CELL20_VOLTAGE   0x001C          //read only
#define BATTERY_CELL_TEMP_MAX    0x001D          //read only   
#define BATTERY_SWITCH1_STATUS   0x001E          //read only
#define BATTERY_SWITCH2_STATUS   0x001F          //read only
#define BATTERY_SWITCH3_STATUS   0x0020          //read only
#define BATTERY_SWITCH4_STATUS   0x0021          //read only

//Ultrasound 
#define US_ID                    0x01
#define US1_DATA                 0x0030      //read only (02F2 754 754mm)
#define US2_DATA                 0x0031
#define US3_DATA                 0x0032
#define US4_DATA                 0x0033
#define US5_DATA                 0x0034
#define US1_ALARM_THRESHOLD      0x0038     //rw (移动时，实际值小于阈值时，告警并停止)
#define US2_ALARM_THRESHOLD      0x0039
#define US3_ALARM_THRESHOLD      0x003A
#define US4_ALARM_THRESHOLD      0x003B
#define US5_ALARM_THRESHOLD      0x003C

//Stepper
/*
有限位时：初始化后可以自动获取；
没限位时：设置时需要先把电机放到0位地方

胸部电机：
开门：05 10 00 44 00 02 04 00 00 00 00 E3 5C
关门：05 10 00 44 00 02 04 00 01 20 00 AB 5C

头部电机开机时会自动校准回中心位置
胸部电机因没有限位，
1、初始总脉冲为12000，关门时为12000位置
2、第一次开机时需先关门
3、脉冲周期为9K
4、如果手动拉过，需要关门后重新初始化
*/
#define HEAD_V_ID                           0x03
#define HEAD_H_ID                           0x04
#define CHEST_ID                            0x05
#define STEPPER_GET_CURRENT_POS_HIGH        0x0040      //ro
#define STEPPER_GET_CURRENT_POS_LOW         0x0041      //ro
#define STEPPER_TOTAL_TRAVEL_HIGH           0x0042      //rw
#define STEPPER_TOTAL_TRAVEL_LOW            0x0043      //rw
#define STEPPER_SET_TARGET_POS_HIGH         0x0044      //w
#define STEPPER_SET_TARGET_POS_LOW          0x0045      //w
#define STEPPER_ROTATE_1_DEGREE             0x0046      //w 0：左、下，逆时针 1：右、上、顺时针
#define STEPPER_INIT_TO_HOME                0x0047      //w 0：不动作 1：回中点
#define STEPPER_LIMIT_ENABLE_STATUS         0x004D      //rw 0：无效 1：有效
#define STEPPER_PULSE_FREQUENCY             0x004E      //rw 200-2000
#define STEPPER_SET_DEVICE_ADDRESS          0x004F      //rw 点头电机：3 摇头电机：4 胸部ADM电机：5

//IMU
#define IMU_ACCEL_X             0x0060      //ro
#define IMU_ACCEL_Y             0x0061
#define IMU_ACCEL_Z             0x0062
#define IMU_GYRO_X              0x0063
#define IMU_GYRO_Y              0x0064
#define IMU_GYRO_Z              0x0065
#define IMU_MAG_X_H             0x0066
#define IMU_MAG_X_L             0x0067
#define IMU_MAG_Y_H             0x0068
#define IMU_MAG_Y_L             0x0069
#define IMU_MAG_Z_H             0x006A
#define IMU_MAG_Z_L             0x006B

//GPS
#define GPS_LONGITUDE_H           0x0070        //ro
#define GPS_LONGITUDE_L           0x0071
#define GPS_LATITUDE_H            0x0072
#define GPS_LATITUDE_L            0x0073
#define GPS_SATELLITE_COUNT       0x0074
#define GPS_YEAR                  0x0075
#define GPS_MONTH_DAY             0x0076
#define GPS_HOUR_MINUTE           0x0077
#define GPS_SECOND_MS             0x0078

//output voltage
#define VOLTAGE_LEFT_ARM      0x0080     //rw 1打开电源，0关闭电源、默认关闭	左手机供电
#define VOLTAGE_RIGHT_ARM     0x0081
#define VOLTAGE_RK3588        0x0082
#define VOLTAGE_CHASSIS       0x0083
#define VOLTAGE_SENSOR        0x0084
#define VOLTAGE_OFF           0x0085
#define MCU_RESTART           0x0087    //w 写 1 重启 MCU
#define VOLTAGE_OUTPUT1       0x0088    //r (05FD 1533 1533mA)
#define VOLTAGE_OUTPUT2       0x0089
#define VOLTAGE_OUTPUT3       0x008A
#define VOLTAGE_OUTPUT4       0x008B

//UART
/*
工作模式：
0：普通模式，STM32自己控制
1：直通模式，串口转发以太网DUP数据
波特率：
1：9600
2：19200
3：115200
4：2000000
5：其他备用

串口默认分配
串口1：左机械臂，2000000
串口2：底盘电机 2000000
串口4：右机械臂 2000000
串口5：电池、超声波传感器 9600
*/
#define UART1_MODE          0x0090      //ro
#define UART1_BAUD          0x0091
#define UART2_MODE          0x0094      //ro
#define UART2_BAUD          0x0095
#define UART4_MODE          0x0098      //ro
#define UART4_BAUD          0x0099
#define UART5_MODE          0x009C      //ro
#define UART5_BAUD          0x009D

//ethernet
/*
目前只用一个端口，UDP只接收来自指定IP和端口的数据
*/
#define NET_LOCAL_IP_H        0x00B0        //rw
#define NET_LOCAL_IP_L        0x00B1
#define NET_LOCAL_PORT        0x00B2
#define NET_GATEWAY_H         0x00B4
#define NET_GATEWAY_L         0x00B5
#define NET_MASK_H            0x00B6
#define NET_MASK_L            0x00B7
#define NET_RK3588_IP_H       0x00B8
#define NET_RK3588_IP_L       0x00B9
#define NET_RK3588_PORT       0x00BA

//Chassis
/*
0：静止
1：RK3588控制移动
2：遥控器控制移动
3：遥控器控制跟随
*/
#define CHASSIS_STATUS       0x00C0     //ro
#define CHASSIS_SWITCH       0x00C1     //rw


//Alarm
#define ALARM_LOW_ENERGY    
#define ALARM_STOP_FRONT_COLLISION   0x00D1     // 0: 碰到障碍物 1: 正常
#define ALARM_STOP_BACK_COLLISION    0x00D5     // 0: 碰到障碍物 1: 正常
#define ALARM_STOP_URGENT            0x00D6     // 0: 紧急开关合上 1： 紧急开关松开
#define ALARM_CHARGE_STATE           0x00DB     // 0: 充电器连接 1：充电器断开
//bed-wetting
#define ALARM_BED_WETTING            0x00F0      //尿床传感器上报

//update cmd
enum UpgradeRegister {
    REG_UPGRADE_CMD      = 0x0300, // 0：空闲 1：正在升级
    REG_UPGRADE_PROGRESS = 0x0301, // 0：开始升级 1：开始下载数据 2：STM32传送数据到电机
    REG_UPGRADE_TYPE     = 0x0302, // 15:Y15 19:Y19 25:Y25
    REG_UPGRADE_CHECKSUM = 0x0303, // 升级包校验和
    REG_UPGRADE_SIZE_H   = 0x0304, 
    REG_UPGRADE_SIZE_L   = 0x0305,
    REG_UPGRADE_PORT     = 0x0306, //0x01:左臂 0x02:地盘点击 0x03:右臂
    REG_UPGRADE_COUNT    = 0x0307,
    REG_UPGRADE_IDS      = 0x0308
};

// 定时器上报寄存器

// 底盘电机地址1 (0x100 - 0x107)
#define CHASSIS_MOTOR1_SERVO_STATUS     0x0100      // 伺服状态
#define CHASSIS_MOTOR1_FAULT_CODE       0x0101      // 故障码
#define CHASSIS_MOTOR1_RUN_MODE         0x0102      // 运行模式
#define CHASSIS_MOTOR1_TARGET_SPEED     0x0103      // 目标速度
#define CHASSIS_MOTOR1_ENCODER_POS_L_H  0x0104      // 编码器位置（高位）64位中的低32位
#define CHASSIS_MOTOR1_ENCODER_POS_L_L  0x0105      // 编码器位置（低位）
#define CHASSIS_MOTOR1_ENCODER_POS_H_H  0x0106      // 编码器位置（高位）64位中的高32位
#define CHASSIS_MOTOR1_ENCODER_POS_H_L  0x0107      // 编码器位置（低位）

// 底盘电机地址2 (0x108 - 0x10F)
#define CHASSIS_MOTOR2_SERVO_STATUS     0x0108      // 伺服状态
#define CHASSIS_MOTOR2_FAULT_CODE       0x0109      // 故障码
#define CHASSIS_MOTOR2_RUN_MODE         0x010A      // 运行模式
#define CHASSIS_MOTOR2_TARGET_SPEED     0x010B      // 目标速度
#define CHASSIS_MOTOR2_ENCODER_POS_L_H  0x010C      // 编码器位置（高位）64位中的低32位
#define CHASSIS_MOTOR2_ENCODER_POS_L_L  0x010D      // 编码器位置（低位）
#define CHASSIS_MOTOR2_ENCODER_POS_H_H  0x010E      // 编码器位置（高位）64位中的高32位
#define CHASSIS_MOTOR2_ENCODER_POS_H_L  0x010F      // 编码器位置（低位）

// 步进电机地址3 (0x110 - 0x113)
#define STEPPER_MOTOR3_CURRENT_POS_H    0x0110      // 步进电机当前脉冲数高位
#define STEPPER_MOTOR3_CURRENT_POS_L    0x0111      // 步进电机当前脉冲数低位
#define STEPPER_MOTOR3_TOTAL_POS_H      0x0112      // 步进电机总脉冲数高位
#define STEPPER_MOTOR3_TOTAL_POS_L      0x0113      // 步进电机总脉冲数低位

// 步进电机地址4 (0x114 - 0x117)
#define STEPPER_MOTOR4_CURRENT_POS_H    0x0114      // 步进电机当前脉冲数高位
#define STEPPER_MOTOR4_CURRENT_POS_L    0x0115      // 步进电机当前脉冲数低位
#define STEPPER_MOTOR4_TOTAL_POS_H      0x0116      // 步进电机总脉冲数高位
#define STEPPER_MOTOR4_TOTAL_POS_L      0x0117      // 步进电机总脉冲数低位

// 步进电机地址5 (0x118 - 0x11B)
#define STEPPER_MOTOR5_CURRENT_POS_H    0x0118      // 步进电机当前脉冲数高位
#define STEPPER_MOTOR5_CURRENT_POS_L    0x0119      // 步进电机当前脉冲数低位
#define STEPPER_MOTOR5_TOTAL_POS_H      0x011A      // 步进电机总脉冲数高位
#define STEPPER_MOTOR5_TOTAL_POS_L      0x011B      // 步进电机总脉冲数低位

// 0x11C - 0x11D 保留
#define CHASSIS_MOTOR_PUSH_ENABLE       0x011F      // 底盘电机定时推送数据使能

// 左臂电机101 (0x120 - 0x127)
#define LEFT_ARM_MOTOR101_SERVO_STATUS  0x0120      // 伺服状态
#define LEFT_ARM_MOTOR101_FAULT_CODE    0x0121      // 故障码
#define LEFT_ARM_MOTOR101_RUN_MODE      0x0122      // 运行模式
#define LEFT_ARM_MOTOR101_TARGET_POS_H  0x0123      // 目标位置（高位）
#define LEFT_ARM_MOTOR101_TARGET_POS_L  0x0124      // 目标位置（低位）
#define LEFT_ARM_MOTOR101_CURRENT_POS_H 0x0125      // 当前位置（高位）
#define LEFT_ARM_MOTOR101_CURRENT_POS_L 0x0126      // 当前位置（低位）
// 0x127 保留

// 左臂电机102 (0x128 - 0x12F)
#define LEFT_ARM_MOTOR102_SERVO_STATUS  0x0128      // 伺服状态
#define LEFT_ARM_MOTOR102_FAULT_CODE    0x0129      // 故障码
#define LEFT_ARM_MOTOR102_RUN_MODE      0x012A      // 运行模式
#define LEFT_ARM_MOTOR102_TARGET_POS_H  0x012B      // 目标位置（高位）
#define LEFT_ARM_MOTOR102_TARGET_POS_L  0x012C      // 目标位置（低位）
#define LEFT_ARM_MOTOR102_CURRENT_POS_H 0x012D      // 当前位置（高位）
#define LEFT_ARM_MOTOR102_CURRENT_POS_L 0x012E      // 当前位置（低位）
// 0x12F 保留

// 左臂电机103 (0x130 - 0x137)
#define LEFT_ARM_MOTOR103_SERVO_STATUS  0x0130      // 伺服状态
#define LEFT_ARM_MOTOR103_FAULT_CODE    0x0131      // 故障码
#define LEFT_ARM_MOTOR103_RUN_MODE      0x0132      // 运行模式
#define LEFT_ARM_MOTOR103_TARGET_POS_H  0x0133      // 目标位置（高位）
#define LEFT_ARM_MOTOR103_TARGET_POS_L  0x0134      // 目标位置（低位）
#define LEFT_ARM_MOTOR103_CURRENT_POS_H 0x0135      // 当前位置（高位）
#define LEFT_ARM_MOTOR103_CURRENT_POS_L 0x0136      // 当前位置（低位）
// 0x137 保留

// 左臂电机104 (0x138 - 0x13F)
#define LEFT_ARM_MOTOR104_SERVO_STATUS  0x0138      // 伺服状态
#define LEFT_ARM_MOTOR104_FAULT_CODE    0x0139      // 故障码
#define LEFT_ARM_MOTOR104_RUN_MODE      0x013A      // 运行模式
#define LEFT_ARM_MOTOR104_TARGET_POS_H  0x013B      // 目标位置（高位）
#define LEFT_ARM_MOTOR104_TARGET_POS_L  0x013C      // 目标位置（低位）
#define LEFT_ARM_MOTOR104_CURRENT_POS_H 0x013D      // 当前位置（高位）
#define LEFT_ARM_MOTOR104_CURRENT_POS_L 0x013E      // 当前位置（低位）
// 0x13F 保留

// 左臂电机105 (预留) (0x140 - 0x147)
#define LEFT_ARM_MOTOR105_SERVO_STATUS  0x0140      // 伺服状态
#define LEFT_ARM_MOTOR105_FAULT_CODE    0x0141      // 故障码
#define LEFT_ARM_MOTOR105_RUN_MODE      0x0142      // 运行模式
#define LEFT_ARM_MOTOR105_TARGET_POS_H  0x0143      // 目标位置（高位）
#define LEFT_ARM_MOTOR105_TARGET_POS_L  0x0144      // 目标位置（低位）
#define LEFT_ARM_MOTOR105_CURRENT_POS_H 0x0145      // 当前位置（高位）
#define LEFT_ARM_MOTOR105_CURRENT_POS_L 0x0146      // 当前位置（低位）
// 0x147 保留

// 左臂电机106 (预留) (0x148 - 0x14F)
#define LEFT_ARM_MOTOR106_SERVO_STATUS  0x0148      // 伺服状态
#define LEFT_ARM_MOTOR106_FAULT_CODE    0x0149      // 故障码
#define LEFT_ARM_MOTOR106_RUN_MODE      0x014A      // 运行模式
#define LEFT_ARM_MOTOR106_TARGET_POS_H  0x014B      // 目标位置（高位）
#define LEFT_ARM_MOTOR106_TARGET_POS_L  0x014C      // 目标位置（低位）
#define LEFT_ARM_MOTOR106_CURRENT_POS_H 0x014D      // 当前位置（高位）
#define LEFT_ARM_MOTOR106_CURRENT_POS_L 0x014E      // 当前位置（低位）
#define LEFT_ARM_MOTOR_PUSH_ENABLE      0x014F      // 左臂电机定时推送数据使能

// 右臂电机201-206 (0x150 - 0x17F)
// 右臂电机201 (0x150 - 0x157)
#define RIGHT_ARM_MOTOR201_SERVO_STATUS  0x0150      // 伺服状态
#define RIGHT_ARM_MOTOR201_FAULT_CODE    0x0151      // 故障码
#define RIGHT_ARM_MOTOR201_RUN_MODE      0x0152      // 运行模式
#define RIGHT_ARM_MOTOR201_TARGET_POS_H  0x0153      // 目标位置（高位）
#define RIGHT_ARM_MOTOR201_TARGET_POS_L  0x0154      // 目标位置（低位）
#define RIGHT_ARM_MOTOR201_CURRENT_POS_H 0x0155      // 当前位置（高位）
#define RIGHT_ARM_MOTOR201_CURRENT_POS_L 0x0156      // 当前位置（低位）
// 0x157 保留

// 右臂电机202 (0x158 - 0x15F)
#define RIGHT_ARM_MOTOR202_SERVO_STATUS  0x0158      // 伺服状态
#define RIGHT_ARM_MOTOR202_FAULT_CODE    0x0159      // 故障码
#define RIGHT_ARM_MOTOR202_RUN_MODE      0x015A      // 运行模式
#define RIGHT_ARM_MOTOR202_TARGET_POS_H  0x015B      // 目标位置（高位）
#define RIGHT_ARM_MOTOR202_TARGET_POS_L  0x015C      // 目标位置（低位）
#define RIGHT_ARM_MOTOR202_CURRENT_POS_H 0x015D      // 当前位置（高位）
#define RIGHT_ARM_MOTOR202_CURRENT_POS_L 0x015E      // 当前位置（低位）
// 0x15F 保留

// 右臂电机203 (0x160 - 0x167)
#define RIGHT_ARM_MOTOR203_SERVO_STATUS  0x0160      // 伺服状态
#define RIGHT_ARM_MOTOR203_FAULT_CODE    0x0161      // 故障码
#define RIGHT_ARM_MOTOR203_RUN_MODE      0x0162      // 运行模式
#define RIGHT_ARM_MOTOR203_TARGET_POS_H  0x0163      // 目标位置（高位）
#define RIGHT_ARM_MOTOR203_TARGET_POS_L  0x0164      // 目标位置（低位）
#define RIGHT_ARM_MOTOR203_CURRENT_POS_H 0x0165      // 当前位置（高位）
#define RIGHT_ARM_MOTOR203_CURRENT_POS_L 0x0166      // 当前位置（低位）
// 0x167 保留

// 右臂电机204 (0x168 - 0x16F)
#define RIGHT_ARM_MOTOR204_SERVO_STATUS  0x0168      // 伺服状态
#define RIGHT_ARM_MOTOR204_FAULT_CODE    0x0169      // 故障码
#define RIGHT_ARM_MOTOR204_RUN_MODE      0x016A      // 运行模式
#define RIGHT_ARM_MOTOR204_TARGET_POS_H  0x016B      // 目标位置（高位）
#define RIGHT_ARM_MOTOR204_TARGET_POS_L  0x016C      // 目标位置（低位）
#define RIGHT_ARM_MOTOR204_CURRENT_POS_H 0x016D      // 当前位置（高位）
#define RIGHT_ARM_MOTOR204_CURRENT_POS_L 0x016E      // 当前位置（低位）
// 0x16F 保留

// 右臂电机205 (0x170 - 0x177)
#define RIGHT_ARM_MOTOR205_SERVO_STATUS  0x0170      // 伺服状态
#define RIGHT_ARM_MOTOR205_FAULT_CODE    0x0171      // 故障码
#define RIGHT_ARM_MOTOR205_RUN_MODE      0x0172      // 运行模式
#define RIGHT_ARM_MOTOR205_TARGET_POS_H  0x0173      // 目标位置（高位）
#define RIGHT_ARM_MOTOR205_TARGET_POS_L  0x0174      // 目标位置（低位）
#define RIGHT_ARM_MOTOR205_CURRENT_POS_H 0x0175      // 当前位置（高位）
#define RIGHT_ARM_MOTOR205_CURRENT_POS_L 0x0176      // 当前位置（低位）
// 0x177 保留

// 右臂电机206 (预留) (0x178 - 0x17F)
#define RIGHT_ARM_MOTOR206_SERVO_STATUS  0x0178      // 伺服状态
#define RIGHT_ARM_MOTOR206_FAULT_CODE    0x0179      // 故障码
#define RIGHT_ARM_MOTOR206_RUN_MODE      0x017A      // 运行模式
#define RIGHT_ARM_MOTOR206_TARGET_POS_H  0x017B      // 目标位置（高位）
#define RIGHT_ARM_MOTOR206_TARGET_POS_L  0x017C      // 目标位置（低位）
#define RIGHT_ARM_MOTOR206_CURRENT_POS_H 0x017D      // 当前位置（高位）
#define RIGHT_ARM_MOTOR206_CURRENT_POS_L 0x017E      // 当前位置（低位）
#define RIGHT_ARM_MOTOR_PUSH_ENABLE      0x017F      // 右臂电机定时推送数据使能

// 左手 (地址1) (0x200 - 0x247)
#define LEFT_HAND_ACTUAL_POS            0x0200      // 实际位置
#define LEFT_HAND_ACTUAL_SPEED          0x0201      // 实际速度
#define LEFT_HAND_LOAD                  0x0202      // 负载
#define LEFT_HAND_VOLTAGE               0x0203      // 电压
#define LEFT_HAND_TEMPERATURE           0x0204      // 温度
#define LEFT_HAND_ERROR_MESSAGE         0x0205      // 报错消息
#define LEFT_HAND_MOVING_FLAG           0x0206      // 移动标志 1=正在移动 0=停止
#define LEFT_HAND_CURRENT               0x0207      // 电流
// 0x20A - 0x247 预留
#define LEFT_HAND_PUSH_ENABLE           0x027F      // 左手电机定时推送数据使能

// 右手（地址2） (0x280 - 0x2C7)
#define RIGHT_HAND_ACTUAL_POS           0x0280      // 实际位置
#define RIGHT_HAND_ACTUAL_SPEED         0x0281      // 实际速度
#define RIGHT_HAND_LOAD                 0x0282      // 负载
#define RIGHT_HAND_VOLTAGE              0x0283      // 电压
#define RIGHT_HAND_TEMPERATURE          0x0284      // 温度
#define RIGHT_HAND_ERROR_MESSAGE        0x0285      // 报错消息
#define RIGHT_HAND_MOVING_FLAG          0x0286      // 移动标志 1=正在移动 0=停止
#define RIGHT_HAND_CURRENT              0x0287      // 电流
// 0x28A - 0x2C7 预留
#define RIGHT_HAND_PUSH_ENABLE          0x02FF      // 右手电机定时推送数据使能

/* STM32 关机上报（0xFD 通道，关机前一次性推送，非周期状态） */
#define SHUTDOWN_REPORT_BASE   0x00A0
#define SHUTDOWN_REPORT_REGS   3

/* STM32 开机上报（0xFD 通道，上电后一次性推送，非周期状态）
 * 0x380~0x392 共 19 个保持寄存器，大端；flags/reason/miss 由固件定义，客户端原样留存。 */
#define BOOT_REPORT_BASE       0x0380
#define BOOT_REPORT_REGS       19

