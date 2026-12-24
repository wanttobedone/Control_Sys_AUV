# header 为估计时刻，局部参考系 Z 向下，X 轴由初始相对航向确定。
# 有效性分开处理。没有水压时仍可展示姿态，严禁据此画 XY 轨迹。
std_msgs/Header header
# 本机生成本次诊断的时间。静止对齐前也可更新，不能当成 IMU 采样时刻。
int64 report_us
bool sources_consistent
# 仅用于显示。status_fresh=false 时解锁状态未知，不可由 disarmed_fresh 反推。
bool status_fresh
bool disarmed_fresh
bool attitude_valid
bool absolute_heading_valid
bool xy_valid
bool depth_valid
bool velocity_valid
geometry_msgs/Quaternion q_local_frd
geometry_msgs/Vector3 angular_rate_frd_rad_s
geometry_msgs/Vector3 velocity_frd_m_s
float64 depth_m
float64 vertical_speed_m_s
float64 depth_variance_m2
uint64 last_depth_us
uint64 last_dvl_us
uint32 air_device_id
bool air_selection_valid
# 上锁试验中保留原始压力用于查设备号，即使尚未设置 water_device_id。
uint32 water_device_id
PressureSource[2] pressure_sources
# 首版用固定 101300 Pa，采样起止时间为 0。能否使用估计深度只看 depth_valid。
float64 surface_pa
int64 surface_first_us
int64 surface_last_us
string imu_check
uint64 imu_rejected
uint64 stale_imu_packets
# 本进程累计。首次静止对齐前的中断 = 总中断数 - 对齐后的中断数。
uint64 imu_interruptions
uint64 imu_interruptions_after_alignment
# 已接纳的近似次数，不计入中断。两个时长/时刻均以微秒计，无历史时为 0。
uint64 imu_short_gaps
int64 last_gap_missing_us
int64 last_short_gap_us
# true 时估计包含近期的单帧近似。false 也必须另查各分项有效位。
bool imu_degraded
int64 last_imu_fault_us
string last_imu_fault
uint64 clock_resets
string pressure_check
string dvl_check
uint64 reset_count
uint64 replayed_steps
uint32 depth_accepted
uint32 depth_rejected
# 本段滤波诊断，整段重新对齐时清零。深度恢复单列，不计入整机 reset_count。
uint32 depth_reset_count
uint32 tilt_accepted
uint32 tilt_rejected
uint64 tilt_motion_skips
# 比力方向持续与预测重力冲突，以及上锁后通过检查的弱纠偏次数。姿态传播单独标记。
bool tilt_degraded
uint64 tilt_weak_updates
uint32 dvl_accepted
uint32 dvl_rejected
