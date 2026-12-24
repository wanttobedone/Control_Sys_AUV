#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <deque>
#include <limits>
#include <optional>
#include <vector>

namespace rov_auv2
{
// 本包内部用已对齐到同一时基的整数微秒。先作差，再转秒，避免 epoch 浮点消减。
using Time = std::int64_t;
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
constexpr double kInvalid = std::numeric_limits<double>::quiet_NaN();

struct AdapterConfig
{
  std::uint32_t water_id = 0; // 未核定时必须保持 0，只允许姿态实验
  std::uint32_t air_id = 4028193;
  double density_kg_m3 = 1000.0;
  double gravity_m_s2 = 9.81;
  // 参考 Blue Robotics MS5837 的固定大气压。它不随上电、总线错误或静止对齐改变。
  // 后续由地面站明确要求标定时再引入持久化基准，目前没有软件归零入口。
  static constexpr double kSurfacePa = 101300.0;
  Time max_age_us = 150000;
  Time max_air_age_us = 600000;
  Time max_imu_interval_us = 20000;
  Time gyro_coverage_tolerance_us = 500;
  Time accel_coverage_tolerance_us = 3500;
  Time imu_short_gap_period_us = 4500; // 本艇短积分周期。设 0 禁用单帧近似。
  Time max_sample_delay_us = 50000;
  Time max_clock_lead_us = 2000;
};

struct RawImu
{
  Time stamp_us = 0; // PX4 SensorCombined.timestamp，同步后的陀螺积分结束时刻
  std::int32_t accel_relative_us = 0;
  std::uint32_t gyro_dt_us = 0;
  std::uint32_t accel_dt_us = 0;
  Vec3 gyro_frd_rad_s = Vec3::Zero();
  Vec3 accel_frd_m_s2 = Vec3::Zero();
  std::uint8_t gyro_clip = 0;
  std::uint8_t accel_clip = 0;
  std::uint8_t gyro_calibration = 0;
  std::uint8_t accel_calibration = 0;
};

struct ImuSample
{
  Time stamp_us = 0;
  Time gyro_dt_us = 0;
  Time accel_left_us = 0; // 插值两端加计原始积分结束时刻
  Time accel_right_us = 0;
  Time accel_left_dt_us = 0;
  Time accel_right_dt_us = 0;
  Vec3 gyro_frd_rad_s = Vec3::Zero();
  Vec3 accel_frd_m_s2 = Vec3::Zero();
  // 由会话在本步入队时记录。当时持续上锁的起点，0 表示状态未知或未上锁。
  // 历史重算使用该步自己的记录，不能从当前飞控状态反推。
  Time disarmed_since_us = 0;
};

struct RawBaro
{
  int instance = -1;
  Time stamp_us = 0;
  Time sample_us = 0;
  std::uint32_t device_id = 0;
  std::optional<bool> is_external; // 旧六字段接口中没有这个字段
  double pressure_pa = kInvalid;
  double temperature_c = kInvalid;
  std::uint32_t error_count = 0;
};

struct DepthSample
{
  Time stamp_us = 0;
  double depth_m = kInvalid; // 感压面相对水面的深度，正向下，未做杆臂补偿
  double variance_m2 = kInvalid;
  Time source_fault_us = 0; // 最近一次外压或空气选源异常，恢复计时不得跨越它
};

// A50 厂商协议待实测。上游先给出采样时刻、对底锁定标志和传感器坐标系的有效协方差。
struct DvlSample
{
  Time stamp_us = 0;
  bool bottom_lock = false;
  Vec3 velocity_frd_m_s = Vec3::Zero();
  Mat3 covariance_frd = Mat3::Zero();
};

enum class Check
{
  Ok,
  Waiting,
  Stale,
  Invalid,
  Late,
  Clipped,
  Gap,
  ImuTimeout,
  Recalibrated,
  Unconfigured,
  OtherDevice,
  SourceConflict,
  AirSelection,
  ErrorIncrease,
  CounterReset,
  Unstable,
  LostLock
};
const char *reason(Check value);

struct ImuBatch
{
  Check check = Check::Waiting;
  bool discontinuity = false;
  // 属于本次收到的原始帧。samples 可能仍在等加计，或先吐出上一帧。
  Time missing_us = 0;
  std::vector<ImuSample> samples;
};

struct BaroResult
{
  Check check = Check::Invalid;
  std::optional<DepthSample> sample;
  bool invalidate_depth = false;
};

class Px4SampleAdapter
{
public:
  explicit Px4SampleAdapter(const AdapterConfig &config);
  // 默认严格检查。只有会话知道静止对齐和恢复期是否结束。
  ImuBatch decodeImu(const RawImu &raw, Time received_us, bool allow_short_gap = false);
  Check observeAir(std::uint32_t id, Time sample_us, Time received_us);
  bool airValid(Time now_us) const;

  // 只清采样来源和错误计数。固定气压不能充当已收到合法水压的标志。
  void resetPressure();
  BaroResult decodePressure(const RawBaro &raw, Time received_us, double variance_m2);
  double surfacePa() const
  {
    return AdapterConfig::kSurfacePa;
  }
  Check decodeDvl(Time sample_us, Time received_us, bool bottom_lock, const Vec3 &velocity_sensor,
                  const Mat3 &covariance_sensor, const Mat3 &rotation_frd_sensor,
                  DvlSample &out) const;

private:
  struct AccelPoint
  {
    Time end_us;
    Time span_us;
    Vec3 value;
  };
  void clearImu();
  std::optional<Time> classifyCoverage(const RawImu &last, const RawImu &current) const;
  std::optional<DepthSample> depthAtSample(const RawBaro &raw, double variance_m2) const;
  AdapterConfig cfg_;
  std::optional<RawImu> previous_;
  std::deque<RawImu> pending_;
  std::deque<AccelPoint> accel_;
  Time air_stamp_us_ = 0;
  std::uint32_t air_source_ = 0;
  int water_instance_ = -1;
  Time water_stamp_us_ = 0;
  std::uint32_t errors_ = 0;
};
} // namespace rov_auv2
