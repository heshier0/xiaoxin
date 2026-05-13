-- 与 EKF 输出的 /odom + odom->base_link 配合：Cartographer 融合轮速里程，不再自算 odom TF。
include "m10p_2d_imu.lua"

options.published_frame = "odom"
options.provide_odom_frame = false
options.use_odometry = true
options.lookup_transform_timeout_sec = 0.2

return options
