# 一个压力话题最近一条原始读数，数组下标对应话题序号。packets=0 为还没收到。
uint64 packets
uint32 device_id
# 飞控采样时刻和本机收到的时刻，微秒。
int64 sample_us
int64 received_us
float64 pressure_pa
float64 temperature_c
uint32 error_count
# ok 为能换算成深度，other_device 为不是配置的水压计，invalid 为超出量程。
string check
