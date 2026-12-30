#pragma once
#include "rov_auv2_estimation/auv_eskf.h"
#include <array>

namespace rov_auv2
{
// 由 loadConfig() 从 YAML 填写。
struct SessionConfig
{
  EstimatorConfig estimator;
  std::uint32_t water_id; // 外置水压计的设备号，0 为没有水压计
  double density_kg_m3;
  double pressure_variance_m2;
  Time status_timeout_us;
  bool dvl_enabled;
  Mat3 rotation_frd_dvl;
};

// 一个压力话题最近收到的原始读数，供查设备号和显示，不参与选源。
struct PressureReading
{
  RawBaro last;
  Time received_us = 0;
  std::uint64_t packets = 0;
  Check check = Check::Waiting; // 只看这一帧读数本身能否换算成深度
};

// 本进程累计计数，只供查问题，不影响估计。
struct Counters
{
  std::uint64_t imu_packets = 0;
  std::uint64_t imu_rejected = 0;      // 丢掉的帧，重复、乱序或数值不合法
  std::uint64_t imu_short_gaps = 0;    // 中间丢过帧、按两端平均接着积分的次数
  std::uint64_t imu_interruptions = 0; // 断流超过 imu_gap_us、倾角重新取的次数
  Check last_imu_fault = Check::Ok;
  Time last_imu_fault_us = 0; // Jetson 时间，0 为还没出过异常
};

// 把一帧帧传感器数据交给 AuvEskf，并记录最近一次结果和计数。
// 不含 ROS 类型，实时节点和离线回放共用，由 px4_io.h 调用。
// now_us 是收到消息时的 Jetson 时间，只用来判断多久没来数据。
class EstimationSession
{
public:
  explicit EstimationSession(const SessionConfig &config);
  // known 为 false 表示飞控报了既非上锁也非解锁的状态。上锁状态只供显示，不影响估计。
  void onStatus(bool disarmed, bool known, Time now_us);
  Check onImu(const ImuSample &imu, Time now_us);
  Check onPressure(const RawBaro &raw, Time now_us);
  // velocity 和 covariance 在 DVL 自己的坐标系里，这里转到 FRD。
  Check onDvl(Time stamp_us, bool bottom_lock, const Vec3 &velocity, const Mat3 &covariance);

  // 超过 imu_gap_us 没收到 IMU 时，各有效位都为 false。再来一帧就恢复。
  Estimate estimate(Time now_us) const;
  bool statusFresh(Time now_us) const;
  bool locked(Time now_us) const; // 飞控最近报告的是上锁
  // 最近一帧的处理结果。收到过但已经停了时为 Timeout。
  Check imuCheck(Time now_us) const;
  Check pressureCheck(Time now_us) const;
  Check dvlCheck() const
  {
    return dvl_check_;
  }
  const Counters &counts() const
  {
    return counts_;
  }
  const std::array<PressureReading, 2> &pressureReadings() const
  {
    return pressure_;
  }

private:
  bool imuAlive(Time now_us) const;

  SessionConfig cfg_;
  AuvEskf estimator_;
  Counters counts_;
  std::array<PressureReading, 2> pressure_; // 下标为话题序号
  Time imu_received_us_ = 0;                // 最近一帧用上的 IMU
  Time pressure_received_us_ = 0;           // 最近一帧外置水压
  Time status_received_us_ = 0;
  bool disarmed_ = false;
  bool status_known_ = false;
  Check imu_check_ = Check::Waiting;
  Check pressure_check_ = Check::Waiting;
  Check dvl_check_ = Check::Waiting;
};
} // namespace rov_auv2
