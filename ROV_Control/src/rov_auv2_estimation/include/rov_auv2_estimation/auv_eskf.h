#pragma once
#include "rov_auv2_estimation/px4_sample_adapter.h"
#include "ug_estimation/core/eskf.h"
#include <array>
#include <deque>
#include <map>
#include <optional>

namespace rov_auv2
{
// 全部由 loadConfig() 从 rov_bringup/config/auv2_estimation.yaml 填写。
// 每项的含义和取值依据写在那份文件里，这里不再放第二套默认值。
struct EstimatorConfig
{
  double gravity_m_s2;
  Time imu_gap_us;
  Time history_us;

  double initial_yaw_rad;
  std::array<double, 5> initial_variance; // 位置、速度、姿态、陀螺零偏、加计零偏
  ug_ekf::NoiseParams noise;

  Time still_us;
  double still_gyro_rad_s;
  double still_accel_m_s2;
  double still_scatter_m_s2;
  double still_rate_rad_s;
  double learned_bias_variance;

  Time tilt_interval_us;
  double tilt_variance_m2_s4;
  double tilt_motion_weight;

  Vec3 pressure_arm_frd_m;
  double depth_nis_gate;
  int depth_reset_after;
  Time depth_timeout_us;

  Vec3 dvl_arm_frd_m;
  double dvl_nis_gate;
  double dvl_gyro_variance;
  Time dvl_timeout_us;
  double zero_speed_variance;
  double restart_speed_variance;
};

// 某一时刻的估计。对应的有效位为 false 时，数值是 NaN。
struct Estimate
{
  Time stamp_us = 0;      // 最近一帧 IMU 的时刻，下面各量都对应这一刻
  Time last_depth_us = 0; // 最近一次用上的水压采样时刻，0 为还没有
  Time last_dvl_us = 0;
  bool attitude_valid = false;
  bool depth_valid = false;
  bool velocity_valid = false;
  Eigen::Quaterniond q_local_frd{kInvalid, kInvalid, kInvalid, kInvalid};
  Vec3 omega_frd_rad_s = Vec3::Constant(kInvalid); // 已扣除陀螺零偏
  Vec3 velocity_frd_m_s = Vec3::Constant(kInvalid);
  double depth_m = kInvalid;
  double vertical_speed_m_s = kInvalid; // 向下为正
  double depth_variance_m2 = kInvalid;

  // 以下为累计计数，与有效位无关。
  bool bias_learned = false;
  std::uint64_t resets = 0; // 数值损坏后从头开始的次数，正常应为 0
  std::uint64_t replayed_steps = 0;
  ug_ekf::Diagnostics diagnostics;
};

// 八桨艇的姿态、深度和速度估计。收到第一帧 IMU 就开始，之后一直运行。
//
// 状态 15 维，依次为位置、速度、姿态误差、陀螺零偏、加计零偏，数学核心是 vendor 里的 Eskf。
// 局部坐标系 Z 向下，X 轴是开始估计时的艇首方向。
//
// 每帧 IMU：onImu() 调 advance() 积分到这一帧，途中按采样时刻插入水压和 DVL，
//           每 50 ms 再做一次 boundUnobserved() 和 updateTilt()。
// 水压、DVL：onDepth()、onDvl() 先存进 measurements_。采样时刻早于最新 IMU 时，
//           由 replayFrom() 退回那一刻的快照，用保存的 IMU 重算到现在。
//
// 只看飞控的时间戳，不看 Jetson 时钟，所以离线回放和实时运行走同一条路。
class AuvEskf
{
public:
  explicit AuvEskf(const EstimatorConfig &config) : cfg_(config)
  {
  }
  // 返回 Ok、Clipped、Gap 时这一帧已用上，返回 Waiting、Late、Invalid 时这一帧丢弃。
  Check onImu(const ImuSample &imu);
  Check onDepth(const DepthSample &depth);
  Check onDvl(const DvlSample &dvl);
  // imu_alive 由调用者按接收时间判断。为 false 时只给时刻和计数，不给数值。
  Estimate estimate(bool imu_alive = true) const;
  bool running() const
  {
    return latest_.filter.initialized();
  }
  Time stampUs() const
  {
    return latest_.stamp_us;
  }
  const ug_ekf::Mat15 &covariance() const
  {
    return latest_.filter.covariance();
  }

private:
  // 一帧 IMU 处理完时的全部状态。退回历史时整份换回，各项计时一起回到当时。
  struct StateAtTime
  {
    ug_ekf::Eskf filter;
    Time stamp_us = 0;
    Time depth_us = 0; // 最近一次用上水压、DVL 和做重力校正的时刻
    Time dvl_us = 0;
    Time tilt_us = 0;
    Vec3 gyro = Vec3::Zero(); // 上一帧的原始读数，补丢帧和加计撞满时用
    Vec3 accel = Vec3::Zero();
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
  // 连续静止时段内的累加和，用来求陀螺均值和加计散布。
  struct Still
  {
    Time since_us = 0;
    int count = 0;
    Vec3 gyro_sum = Vec3::Zero();
    Vec3 accel_sum = Vec3::Zero();
    double accel_square_sum = 0.0;
  };

  double seconds(Time stamp_us) const
  {
    return double(stamp_us - epoch_us_) * 1e-6;
  }
  void start(const ImuSample &imu);
  void anchor(const ImuSample &imu);
  void advance(const ImuSample &imu);
  void predictTo(Time stamp_us, const ImuSample &rate);
  void applyDepth(const DepthSample &depth);
  void applyDvl(const DvlSample &dvl, const Vec3 &gyro);
  void restartSpeed();
  void boundUnobserved();
  void updateTilt(const ImuSample &imu);
  void learnBias(const ImuSample &imu);
  void forgetBias(const ImuSample &imu);
  void setBias(int index, const Vec3 &value, double variance);
  void setState(const ug_ekf::State &x, const ug_ekf::Mat15 &covariance);
  void dropHistory();
  void pruneHistory();
  bool tooFar(Time stamp_us) const;
  void replayFrom(Time stamp_us);

  EstimatorConfig cfg_;
  Time epoch_us_ = 0; // 滤波器内部用秒，从这一刻数起
  StateAtTime latest_;
  StateAtTime base_;          // 历史之前的那一份，重算最早只能退到这里
  std::deque<Frame> history_; // 最近 history_us 内的 IMU 和对应快照
  std::map<Time, Measurements> measurements_; // 按采样时刻排好，重算时逐个插入
  Still still_;
  bool bias_learned_ = false;
  std::uint8_t gyro_calibration_ = 0;
  std::uint8_t accel_calibration_ = 0;
  std::uint64_t resets_ = 0;
  std::uint64_t replayed_ = 0;
};
} // namespace rov_auv2
