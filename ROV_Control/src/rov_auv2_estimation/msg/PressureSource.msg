# 两个压力订阅实例的最近一条原始消息，数组下标对应实例号。packets=0 时尚未收到。
# 原始读数供核对来源，不能直接用于定深。age_us 为报告时刻减去源采样时刻。
uint64 packets
uint32 device_id
bool external_known
bool is_external
int64 sample_us
int64 published_us
int64 received_us
int64 age_us
float64 pressure_pa
float64 temperature_c
uint32 error_count
uint32 error_increase
bool counter_reset
string check
