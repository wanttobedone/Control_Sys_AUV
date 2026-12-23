#include "rov_auv2_estimation/auv_eskf.h"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rov_auv2
{
namespace
{
bool positive(double x)
{
  return std::isfinite(x) && x > 0;
}

bool recent(Time sample, Time now, Time age)
{
  return sample > 0 && now >= sample && now - sample <= age;
}

bool finite(const ug_ekf::Eskf &filter)
{
  const auto &x = filter.state();
  const auto &p = filter.covariance();
  return x.p_NED.allFinite() && x.v_NED.allFinite() && x.b_g.allFinite() && x.b_a.allFinite() &&
         x.q_NB.coeffs().allFinite() && std::abs(x.q_NB.norm() - 1.0) < 1e-6 && p.allFinite() &&
         p.diagonal().minCoeff() >= 0.0;
}
} // namespace

AuvEskf::AuvEskf(const EstimatorConfig &config) : cfg_(config)
{
  if (cfg_.alignment_duration_us < 0 || cfg_.alignment_duration_us > 60000000 ||
      cfg_.alignment_samples < 2 || cfg_.alignment_samples > 100000 ||
      !positive(cfg_.gravity_m_s2) || !positive(cfg_.alignment_gyro_limit_rad_s) ||
      !positive(cfg_.alignment_accel_tolerance_m_s2) ||
      !positive(cfg_.alignment_accel_scatter_m_s2) || !std::isfinite(cfg_.initial_yaw_rad) ||
      !cfg_.pressure_arm_frd_m.allFinite() || !cfg_.dvl_arm_frd_m.allFinite() ||
      cfg_.max_step_us <= 0 || cfg_.max_step_us > 1000000 || cfg_.history_us < cfg_.max_step_us ||
      cfg_.history_us > 5000000 || cfg_.imu_timeout_us <= 0 || cfg_.depth_timeout_us <= 0 ||
      cfg_.dvl_timeout_us <= 0 || cfg_.dvl_lock_samples < 1 || cfg_.dvl_lock_samples > 1000 ||
      !positive(cfg_.depth_nis_gate) || !positive(cfg_.dvl_nis_gate) ||
      !positive(cfg_.gyro_variance) || !positive(cfg_.noise.sigma_g) ||
      !positive(cfg_.noise.sigma_a) || !positive(cfg_.noise.sigma_ba) ||
      !positive(cfg_.noise.sigma_bg) ||
      !std::all_of(cfg_.initial_variance.begin(), cfg_.initial_variance.end(), positive))
  {
    throw std::invalid_argument("ESKF 对齐、时效、噪声或杆臂配置无效");
  }
}

void AuvEskf::reset()
{
  epoch_us_ = 0;
  alignment_.clear();
  base_ = StateAtTime{};
  latest_ = StateAtTime{};
  measurements_.clear();
  history_.clear();
  ++resets_;
}

Check AuvEskf::align(const ImuSample &imu)
{
  if (imu.gyro_frd_rad_s.norm() > cfg_.alignment_gyro_limit_rad_s ||
      std::abs(imu.accel_frd_m_s2.norm() - cfg_.gravity_m_s2) > cfg_.alignment_accel_tolerance_m_s2)
  {
    alignment_.clear();
    return Check::Unstable;
  }
  alignment_.push_back(imu);
  // 仅按帧数会使陀螺零偏的平均时间随速率改变。还需满足最短连续静止时长。
  if (alignment_.size() > 100000)
  {
    alignment_.pop_front();
  }
  if (alignment_.size() < static_cast<std::size_t>(cfg_.alignment_samples) ||
      imu.stamp_us - alignment_.front().stamp_us < cfg_.alignment_duration_us)
  {
    return Check::Waiting;
  }

  Vec3 specific = Vec3::Zero();
  Vec3 gyro = Vec3::Zero();
  double coverage_us = 0;
  for (const auto &reading : alignment_)
  {
    // 加计已对齐到陀螺中点。两个均值均按该陀螺积分窗口长度加权。
    const double weight = double(reading.gyro_dt_us);
    coverage_us += weight;
    specific += weight * reading.accel_frd_m_s2;
    gyro += weight * reading.gyro_frd_rad_s;
  }
  specific /= coverage_us;
  gyro /= coverage_us;
  double scatter = 0.0;
  for (const auto &reading : alignment_)
  {
    scatter += double(reading.gyro_dt_us) * (reading.accel_frd_m_s2 - specific).squaredNorm();
  }
  if (specific.norm() < 1e-6 ||
      std::sqrt(scatter / coverage_us) > cfg_.alignment_accel_scatter_m_s2)
  {
    alignment_.pop_front();
    return Check::Unstable;
  }

  // FRD 静止比力为 -R^T*[0,0,g]。横滚、俯仰由方向决定，yaw 只有给定的先验。
  // 单姿态无法分离横向零偏和倾角，只将模长差投到重力轴，不强制艇体水平。
  const double roll = std::atan2(-specific.y(), -specific.z());
  const double pitch = std::atan2(specific.x(), std::hypot(specific.y(), specific.z()));
  ug_ekf::State x;
  x.q_NB = Eigen::AngleAxisd(cfg_.initial_yaw_rad, Vec3::UnitZ()) *
           Eigen::AngleAxisd(pitch, Vec3::UnitY()) * Eigen::AngleAxisd(roll, Vec3::UnitX());
  x.b_g = gyro;
  x.b_a = specific - cfg_.gravity_m_s2 * specific.normalized();

  ug_ekf::InitParams p{};
  p.g = cfg_.gravity_m_s2;
  p.init_yaw_ned_rad = cfg_.initial_yaw_rad;
  p.r_pressure_FRD = cfg_.pressure_arm_frd_m;
  p.dt_max = double(cfg_.max_step_us) * 1e-6 + 1e-10;
  p.nis_gate_depth = cfg_.depth_nis_gate;
  p.depth_reset_streak = 0; // 连续异常不允许用最后一次坏压力重置高度
  p.noise = cfg_.noise;
  ug_ekf::Mat15 covariance = ug_ekf::Mat15::Zero();
  for (int i = 0; i < 5; ++i)
  {
    covariance.diagonal().segment<3>(3 * i).setConstant(cfg_.initial_variance[i]);
  }
  epoch_us_ = imu.stamp_us;
  latest_.stamp_us = imu.stamp_us;
  latest_.gyro = imu.gyro_frd_rad_s;
  latest_.filter.initialize(p, x, covariance);
  latest_.filter.predictImu(0.0, imu.gyro_frd_rad_s, imu.accel_frd_m_s2);
  base_ = latest_;
  alignment_.clear();
  return Check::Ok;
}

Check AuvEskf::onImu(const ImuSample &imu)
{
  if (imu.stamp_us <= 0 || imu.gyro_dt_us <= 0 || imu.gyro_dt_us > cfg_.max_step_us ||
      !imu.gyro_frd_rad_s.allFinite() || !imu.accel_frd_m_s2.allFinite())
  {
    reset();
    return Check::Invalid;
  }
  const Time last =
      aligned() ? latest_.stamp_us : (alignment_.empty() ? 0 : alignment_.back().stamp_us);
  if (imu.stamp_us <= last)
  {
    return Check::Late;
  }
  if (last > 0 && imu.stamp_us - last > cfg_.max_step_us)
  {
    reset();
    return Check::Gap;
  }
  if (!aligned())
  {
    return align(imu);
  }

  if (!advance(imu))
  {
    reset();
    return Check::Invalid;
  }
  history_.push_back({imu, latest_});
  pruneHistory();
  return Check::Ok;
}

void AuvEskf::pruneHistory()
{
  const Time limit = latest_.stamp_us - cfg_.history_us;
  while (!history_.empty() && (history_.front().imu.stamp_us <= limit || history_.size() > 2048))
  {
    base_ = history_.front().after;
    history_.pop_front();
  }
  measurements_.erase(measurements_.begin(), measurements_.upper_bound(base_.stamp_us));
}

bool AuvEskf::predictTo(Time t, const ImuSample &imu)
{
  if (t == latest_.stamp_us)
  {
    return true;
  }
  if (t < latest_.stamp_us || t - latest_.stamp_us > cfg_.max_step_us)
  {
    return false;
  }
  const double seconds = double(t - epoch_us_) * 1e-6;
  const auto previous_resets = latest_.filter.diag().reset_count;
  latest_.filter.predictImu(seconds, imu.gyro_frd_rad_s, imu.accel_frd_m_s2);
  latest_.stamp_us = t;
  latest_.gyro = imu.gyro_frd_rad_s;
  return latest_.filter.diag().reset_count == previous_resets && finite(latest_.filter);
}

void AuvEskf::applyAt(Time stamp, const Measurements &z, const ImuSample &imu)
{
  const double seconds = double(stamp - epoch_us_) * 1e-6;
  // 同一时刻固定先深度、后速度。压力杆臂在核心的预测深度和 H 中处理且只处理一次。
  if (z.depth && latest_.filter.updateDepth(seconds, z.depth->depth_m, z.depth->variance_m2))
  {
    latest_.depth_us = stamp;
  }
  if (!z.dvl)
  {
    return;
  }
  if (!z.dvl->bottom_lock)
  {
    latest_.locked_frames = 0;
    latest_.dvl_us = 0;
    latest_.last_lock_us = 0;
    return;
  }
  if (!recent(latest_.last_lock_us, stamp, cfg_.dvl_timeout_us))
  {
    latest_.locked_frames = 0;
    latest_.dvl_us = 0;
  }
  latest_.last_lock_us = stamp;
  latest_.locked_frames = std::min(cfg_.dvl_lock_samples, latest_.locked_frames + 1);
  if (latest_.locked_frames < cfg_.dvl_lock_samples)
  {
    return;
  }

  if (latest_.filter.updateDvl(seconds, z.dvl->velocity_frd_m_s, z.dvl->covariance_frd,
                               imu.gyro_frd_rad_s, cfg_.dvl_arm_frd_m, cfg_.gyro_variance,
                               cfg_.dvl_nis_gate))
  {
    latest_.dvl_us = stamp;
  }
  else
  {
    latest_.locked_frames = 0;
    latest_.dvl_us = 0;
  }
}

bool AuvEskf::advance(const ImuSample &imu)
{
  // IMU 均值按分段常值使用，在位于该区间内的测量时刻精确切段。
  auto it = measurements_.upper_bound(latest_.stamp_us);
  for (; it != measurements_.end() && it->first <= imu.stamp_us; ++it)
  {
    if (!predictTo(it->first, imu))
    {
      return false;
    }
    applyAt(it->first, it->second, imu);
  }
  return predictTo(imu.stamp_us, imu) && finite(latest_.filter);
}

Check AuvEskf::enqueue(Time t, const DepthSample *depth, const DvlSample *dvl)
{
  if (!aligned())
  {
    return Check::Waiting;
  }
  if (t <= base_.stamp_us || latest_.stamp_us - t > cfg_.history_us)
  {
    return Check::Late;
  }
  if (t - latest_.stamp_us > cfg_.history_us || measurements_.size() >= 2048)
  {
    return Check::Stale;
  }
  auto &entry = measurements_[t];
  // 同一时刻若既有速度又报告失锁，失锁优先。即使速度已经参与更新，也要回滚并撤销它。
  const bool revoke = dvl && !dvl->bottom_lock && entry.dvl && entry.dvl->bottom_lock;
  if ((depth && entry.depth) || (dvl && entry.dvl && !revoke))
  {
    return Check::Late;
  }
  if (depth)
  {
    entry.depth = *depth;
  }
  if (dvl)
  {
    entry.dvl = *dvl;
  }
  if (t > latest_.stamp_us)
  {
    return Check::Ok;
  }

  // 迟到样本必须重放之后的所有观测。每个快照保存滤波内部时基、协方差和锁底计数。
  // 从严格早于 t 的快照恢复，才能处理同戳第二种观测和恰在 IMU 边界的观测。
  const auto first =
      std::lower_bound(history_.begin(), history_.end(), t,
                       [](const Frame &frame, Time stamp) { return frame.imu.stamp_us < stamp; });
  latest_ = first == history_.begin() ? base_ : std::prev(first)->after;
  for (auto it = first; it != history_.end(); ++it)
  {
    if (!advance(it->imu))
    {
      reset();
      return Check::Invalid;
    }
    it->after = latest_;
    ++replayed_;
  }
  return Check::Ok;
}

Check AuvEskf::onDepth(const DepthSample &depth)
{
  if (depth.stamp_us <= 0 || !std::isfinite(depth.depth_m) || !positive(depth.variance_m2))
  {
    return Check::Invalid;
  }
  return enqueue(depth.stamp_us, &depth, nullptr);
}

Check AuvEskf::onDvl(const DvlSample &dvl)
{
  const Mat3 &cov = dvl.covariance_frd;
  if (dvl.stamp_us <= 0 ||
      (dvl.bottom_lock &&
       (!dvl.velocity_frd_m_s.allFinite() || !cov.allFinite() ||
        !cov.isApprox(cov.transpose(), 1e-9) || Eigen::LLT<Mat3>(cov).info() != Eigen::Success)))
  {
    return Check::Invalid;
  }
  return enqueue(dvl.stamp_us, nullptr, &dvl);
}

Estimate AuvEskf::estimate(Time now_us) const
{
  Estimate out;
  out.stamp_us = latest_.stamp_us;
  out.last_depth_us = latest_.depth_us;
  out.last_dvl_us = latest_.dvl_us;
  out.resets = resets_;
  out.replayed_steps = replayed_;
  out.diagnostics = latest_.filter.diag();
  out.attitude_valid = aligned() && recent(out.stamp_us, now_us, cfg_.imu_timeout_us);
  if (!out.attitude_valid)
  {
    return out;
  }

  const auto &x = latest_.filter.state();
  out.q_local_frd = x.q_NB;
  out.omega_frd_rad_s = latest_.gyro - x.b_g;
  out.depth_valid = recent(latest_.depth_us, now_us, cfg_.depth_timeout_us);
  out.velocity_valid = recent(latest_.dvl_us, now_us, cfg_.dvl_timeout_us);
  if (out.depth_valid)
  {
    out.depth_m = x.p_NED.z();
    out.vertical_speed_m_s = x.v_NED.z();
    out.depth_variance_m2 = latest_.filter.covariance()(2, 2);
  }
  if (out.velocity_valid)
  {
    out.velocity_frd_m_s = x.q_NB.conjugate() * x.v_NED;
  }
  return out;
}
} // namespace rov_auv2
