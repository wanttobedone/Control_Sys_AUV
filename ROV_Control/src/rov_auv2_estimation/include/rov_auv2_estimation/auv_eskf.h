#pragma once
#include "rov_auv2_estimation/px4_sample_adapter.h"
#include "ug_estimation/core/eskf.h"
#include <map>

namespace rov_auv2
{
struct EstimatorConfig
{
  int alignment_samples = 300;
  Time alignment_duration_us = 0; // 为 0 时只限制样本数，正式台架配置另给最短时长
  double gravity_m_s2 = 9.81;
  double alignment_gyro_limit_rad_s = 0.03;
  double alignment_accel_tolerance_m_s2 = 0.40;
  double alignment_accel_scatter_m_s2 = 0.12;
  double initial_yaw_rad = 0.0;
  Vec3 pressure_arm_frd_m = Vec3::Zero();
  Vec3 dvl_arm_frd_m = Vec3::Zero();
  Time max_step_us = 20000;
  Time history_us = 300000;
  Time imu_timeout_us = 150000;
  Time depth_timeout_us = 250000;
  // 只统计已通过设备、时效和总线检查，却被深度创新门限连续拒绝的时间。
  // 设为 0 时仍做普通深度更新，关闭失锁恢复。
  Time depth_recovery_us = 1000000;
  // 只限制连续拒收计时。相邻读数允许的深度差 = 固定余量 + 速度上限 × 采样间隔。
  double recovery_margin_m = 0.15;
  double recovery_speed_m_s = 3.0;
  bool tilt_enabled = true;
  Time tilt_still_us = 200000;   // 持续满足低动态条件后才使用比力观测
  Time tilt_interval_us = 50000; // 避免将密集的相关比力反复当成独立观测
  double tilt_gyro_limit_rad_s = 0.05;
  double tilt_accel_tolerance_m_s2 = 0.50;
  double tilt_transverse_limit_m_s2 = 0.30; // 垂直于预测重力轴的比力上限，单位 m/s²
  Time tilt_conflict_us = 3000000; // 方向持续不符的告警时间，也是上锁低动态复查时间
  double tilt_variance_m2_s4 = 0.25;
  double tilt_nis_gate = 11.345;
  Time dvl_timeout_us = 500000;
  int dvl_lock_samples = 3;
  double depth_nis_gate = 6.635;
  double dvl_nis_gate = 11.345;
  double gyro_variance = 0.0001;
  ug_ekf::NoiseParams noise{0.001, 0.01, 0.00002, 0.0002};
  // 初始协方差按每组三轴同方差设定，依次为位置、速度、姿态、陀螺和加计偏置。
  std::array<double, 5> initial_variance{1.0, 0.25, 0.01, 0.0001, 0.04};
};

struct Estimate
{
  Time stamp_us = 0;
  Time last_depth_us = 0;
  Time last_dvl_us = 0;
  bool attitude_valid = false;
  bool depth_valid = false;
  bool velocity_valid = false;
  // 未提供绝对航向或水平锚点。相对 yaw 和惯导积分位置都不作为导航就绪依据。
  bool absolute_heading_valid = false;
  bool xy_valid = false;
  Eigen::Quaterniond q_local_frd = Eigen::Quaterniond::Identity();
  Vec3 omega_frd_rad_s = Vec3::Constant(kInvalid);
  Vec3 velocity_frd_m_s = Vec3::Constant(kInvalid);
  double depth_m = kInvalid;
  double vertical_speed_m_s = kInvalid;
  double depth_variance_m2 = kInvalid;
  ug_ekf::Diagnostics diagnostics;
  std::uint64_t resets = 0;
  std::uint64_t replayed_steps = 0;
  std::uint64_t tilt_motion_skips = 0;
  bool tilt_degraded = false;
  std::uint64_t tilt_weak_updates = 0;
};

// 外层只接受同一时基的测量。使用单线程串行调用，不持有 ROS 节点或环境时钟。
// 观测入队成功仅表示时刻有效。NIS 接受/拒绝计数由 estimate() 的诊断提供。
class AuvEskf
{
public:
  explicit AuvEskf(const EstimatorConfig &config);
  Check onImu(const ImuSample &imu);
  Check onDepth(const DepthSample &depth);
  Check onDvl(const DvlSample &dvl);
  // 解锁或状态未知消息晚于 IMU 到达时，撤回历史中受影响的上锁许可。
  Check revokeDisarmedFrom(Time stamp_us);
  Estimate estimate(Time now_us) const;
  void reset();
  bool aligned() const
  {
    return latest_.filter.initialized();
  }
  bool usedForAlignment(Time stamp_us) const
  {
    return aligned() && stamp_us >= alignment_begin_us_ && stamp_us <= epoch_us_;
  }
  const ug_ekf::Mat15 &covariance() const
  {
    return latest_.filter.covariance();
  }

private:
  struct StateAtTime
  {
    ug_ekf::Eskf filter;
    Time stamp_us = 0;
    Time depth_us = 0;
    // 这几个时刻都随快照恢复。迟到水压导致重放时不能提前触发恢复或重复计数。
    Time pressure_us = 0;         // 最近一次交给滤波器的外压源时刻，含拒收
    Time rejected_since_us = 0;   // 本段首个被创新门限拒绝的时刻
    double pressure_m = kInvalid; // 与 pressure_us 同帧的感压面深度，向下为正
    Time still_since_us = 0;
    Time tilt_us = 0; // 最近一次尝试更新倾角的源时刻
    std::uint64_t tilt_motion_skips = 0; // 运动筛选逐 IMU 步计数，重放时随快照回退
    Time conflict_since_us = 0;
    Time weak_since_us = 0;
    Vec3 weak_reference = Vec3::Zero(); // 上锁静稳段首帧的比力，用来检查三轴读数的变化
    bool tilt_degraded = false;
    std::uint64_t tilt_weak_updates = 0;
    Time dvl_us = 0;
    Time last_lock_us = 0;
    int locked_frames = 0;
    Vec3 gyro = Vec3::Zero();
  };
  struct Frame
  {
    ImuSample imu;
    StateAtTime after;
  };
  struct Measurements
  {
    std::optional<DepthSample> depth;
    std::optional<DvlSample> dvl;
  };

  Check align(const ImuSample &imu);
  Check enqueue(Time t, const DepthSample *depth, const DvlSample *dvl);
  Check replayFrom(Time stamp_us);
  bool advance(const ImuSample &imu);
  bool predictTo(Time t, const ImuSample &imu);
  void applyDepth(const DepthSample &depth);
  void updateTilt(const ImuSample &imu);
  void applyAt(Time stamp, const Measurements &group, const ImuSample &imu);
  void pruneHistory();

  EstimatorConfig cfg_;
  Time epoch_us_ = 0;
  Time alignment_begin_us_ = 0;
  std::deque<ImuSample> alignment_;
  StateAtTime base_; // 可回放区间左端的完整快照，已经包含该时刻的量测
  StateAtTime latest_;
  std::deque<Frame> history_;
  std::map<Time, Measurements> measurements_;
  std::uint64_t resets_ = 0;
  std::uint64_t replayed_ = 0;
};
} // namespace rov_auv2
