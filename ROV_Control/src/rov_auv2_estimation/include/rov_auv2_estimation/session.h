#pragma once
#include "rov_auv2_estimation/auv_eskf.h"
#include <array>

namespace rov_auv2
{
// 只读估计或录包会话。飞控状态参与静止初始化，不能给执行器授予权限。
// 目前只支持 PX4 已完成源时钟换算的情况，绝不重复加 timesync 偏移。
struct SessionConfig
{
  AdapterConfig adapter;
  EstimatorConfig estimator;
  Time status_timeout_us = 1500000;
  Time imu_gap_recovery_us = 2000000; // 以源时间判断两次单帧缺口之间的间隔
  double pressure_variance_m2 = 0.0025;
  Mat3 rotation_frd_dvl = Mat3::Identity();
  bool dvl_enabled = false;
};

struct PressureDiagnostic
{
  RawBaro last;
  Time received_us = 0;
  std::uint64_t packets = 0;
  std::uint32_t error_increase = 0;
  bool counter_reset = false;
  Check check = Check::Waiting;
};

struct Counters
{
  std::uint64_t imu_packets = 0;
  std::uint64_t imu_steps = 0;
  std::uint64_t imu_rejected = 0;
  std::uint64_t imu_without_lock = 0;
  std::uint64_t stale_imu_packets = 0;
  std::uint64_t imu_interruptions = 0;
  std::uint64_t imu_interruptions_after_alignment = 0;
  std::uint64_t imu_short_gaps = 0;
  Time last_gap_missing_us = 0; // 最近一次获准近似的陀螺覆盖缺口
  Time last_short_gap_us = 0;   // 缺口后第一帧的源时间，重置后保留
  Check last_imu_fault = Check::Waiting;
  Time last_imu_fault_us = 0;
  std::uint64_t unequal_intervals = 0;
  std::uint64_t pressure_packets = 0;
  std::uint64_t depth_queued = 0;
  std::uint64_t pressure_rejected = 0;
  std::uint64_t clock_resets = 0;
  std::uint64_t armed_reports = 0;
  std::uint64_t status_packets = 0;
};

// 不含 ROS 类型，串行回放和节点共用。调用者每次输出应根据当前时间取一次 estimate。
class EstimationSession
{
public:
  explicit EstimationSession(const SessionConfig &config);
  Check onStatus(Time stamp_us, bool disarmed, Time now_us, bool known = true);
  Check onImu(const RawImu &imu, Time now_us);
  Check onAir(std::uint32_t device_id, Time sample_us, Time now_us);
  Check onPressure(const RawBaro &baro, Time now_us);
  Check onDvl(Time stamp_us, bool bottom_lock, const Vec3 &velocity_sensor,
              const Mat3 &covariance_sensor, Time now_us);
  void invalidateSource();
  bool locked(Time now_us) const;
  bool statusFresh(Time now_us) const;
  bool airValid(Time now_us) const
  {
    return adapter_.airValid(now_us);
  }
  double surfacePa() const
  {
    return adapter_.surfacePa();
  }
  const std::array<PressureDiagnostic, 2> &pressureSources() const
  {
    return pressure_sources_;
  }
  Estimate estimate(Time now_us);
  bool imuDegraded() const;
  const Counters &counts() const
  {
    return counts_;
  }
  Check pressureCheck() const
  {
    return pressure_check_;
  }
  Check imuCheck() const
  {
    return imu_check_;
  }
  Check dvlCheck() const
  {
    return dvl_check_;
  }
  std::uint32_t airId() const
  {
    return air_id_;
  }

private:
  void observeTime(Time now_us);
  bool acceptSensors(Time now_us) const;
  void loseLock();
  void clearHistory(bool reset_filter = true);
  void noteShortGap(Time stamp_us, Time missing_us);
  Check interruptImu(Check cause, Time now_us, bool reset_filter = true);

  SessionConfig cfg_;
  Px4SampleAdapter adapter_;
  AuvEskf estimator_;
  Counters counts_;
  std::array<PressureDiagnostic, 2> pressure_sources_;
  Time last_receive_us_ = 0;
  Time disarmed_since_us_ = 0;
  Time last_imu_us_ = 0; // 最新接纳的原始 IMU 源时刻，重复或迟到包不能刷新它
  Time recovery_start_us_ = 0;
  bool ever_aligned_ = false; // 一次启动只区分一次初始对齐，重新对齐不能清除运行故障
  Time status_us_ = 0;
  Time water_fault_us_ = 0;
  Time dvl_fault_us_ = 0;
  bool disarmed_ = false;
  bool status_known_ = false;
  bool imu_interrupted_ = false;
  std::uint32_t air_id_ = 0;
  Check pressure_check_ = Check::Waiting;
  Check imu_check_ = Check::Waiting;
  Check dvl_check_ = Check::Waiting;
};
} // namespace rov_auv2
