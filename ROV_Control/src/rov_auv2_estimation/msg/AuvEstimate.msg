# AUV2 状态估计，约 50 Hz。header.stamp 为最近一帧 IMU 的时刻，下面各量都对应这一刻。
# 局部参考系 Z 向下，X 轴是开始估计时的艇首方向。各有效位互相独立，无效时数值为 NaN。
std_msgs/Header header
# 发出本条消息时的 Jetson 时间，微秒。
int64 report_us
# 只供显示，不影响估计。status_fresh=false 时不知道飞控是否上锁。
bool status_fresh
bool disarmed_fresh
bool attitude_valid
bool depth_valid
bool velocity_valid
# 没有航向和水平定位的传感器，这一版始终为 false。
bool absolute_heading_valid
bool xy_valid
geometry_msgs/Quaternion q_local_frd
geometry_msgs/Vector3 angular_rate_frd_rad_s
geometry_msgs/Vector3 velocity_frd_m_s
# 深度和垂直速度向下为正，以固定参考气压 surface_pa 为水面。
float64 depth_m
float64 vertical_speed_m_s
float64 depth_variance_m2
float64 surface_pa
# 最近一次用上的水压、DVL 采样时刻，微秒，0 为还没有。
uint64 last_depth_us
uint64 last_dvl_us
# 配置的外置水压计设备号，以及两个压力话题的原始读数。没配置设备号时也有读数，供查设备号。
uint32 water_device_id
PressureSource[2] pressure_sources
# 最近一帧的处理结果。ok 为正常，timeout 为收到过但停了，waiting 为还没收到能用的数据。
string imu_check
string pressure_check
string dvl_check
# 以下为本进程累计计数。
# 丢掉的帧，中间丢过帧但接着积分的次数，断流超过 0.5 s 的次数，最近一次异常及其 Jetson 时间。
uint64 imu_rejected
uint64 imu_short_gaps
uint64 imu_interruptions
string last_imu_fault
int64 last_imu_fault_us
bool gyro_bias_learned
# 数值损坏后从头开始的次数，正常为 0。
uint64 reset_count
uint64 replayed_steps
uint32 depth_accepted
uint32 depth_rejected
# 连续拒收后改以探头为准的次数。
uint32 depth_reset_count
uint32 tilt_accepted
uint32 dvl_accepted
uint32 dvl_rejected
