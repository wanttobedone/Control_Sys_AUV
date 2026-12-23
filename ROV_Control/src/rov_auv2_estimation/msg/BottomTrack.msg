# 供后续 A50 驱动对接。header.stamp 为已同步的实际采样时刻，frame_id 为 dvl_sensor。
# 仅接收传感器原生坐标的对底速度和按行展开的 3x3 协方差。失锁要发 false。
std_msgs/Header header
bool bottom_lock
geometry_msgs/Vector3 velocity_m_s
float64[9] covariance_m2_s2
