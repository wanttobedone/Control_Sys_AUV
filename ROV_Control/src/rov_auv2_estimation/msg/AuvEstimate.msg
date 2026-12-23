# 台架估计。header 为估计时刻，局部参考系 Z 向下，X 轴由初始相对航向确定。
# 有效性分开处理。没有水压时仍可展示姿态，严禁据此画 XY 轨迹。
std_msgs/Header header
bool sources_consistent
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
uint64 imu_interruptions
int64 last_imu_fault_us
string last_imu_fault
uint64 clock_resets
string pressure_check
string dvl_check
uint64 reset_count
uint64 replayed_steps
uint32 depth_accepted
uint32 depth_rejected
uint32 dvl_accepted
uint32 dvl_rejected
