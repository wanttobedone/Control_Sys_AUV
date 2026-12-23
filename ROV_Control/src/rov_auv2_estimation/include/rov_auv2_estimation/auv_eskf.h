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
  Estimate estimate(Time now_us) const;
  void reset();
  bool aligned() const
  {
    return latest_.filter.initialized();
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
  bool advance(const ImuSample &imu);
  bool predictTo(Time t, const ImuSample &imu);
  void applyAt(Time stamp, const Measurements &group, const ImuSample &imu);
  void pruneHistory();

  EstimatorConfig cfg_;
  Time epoch_us_ = 0;
  std::deque<ImuSample> alignment_;
  StateAtTime base_; // 可回放区间左端的完整快照，已经包含该时刻的量测
  StateAtTime latest_;
  std::deque<Frame> history_;
  std::map<Time, Measurements> measurements_;
  std::uint64_t resets_ = 0;
  std::uint64_t replayed_ = 0;
};
} // namespace rov_auv2
