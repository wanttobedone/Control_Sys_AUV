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
  if (cfg_.depth_recovery_us < 0)
  {
    throw std::invalid_argument("pressure.recovery_us 必须非负，0 表示禁用");
  }
  if (!positive(cfg_.recovery_margin_m) || !positive(cfg_.recovery_speed_m_s))
  {
    throw std::invalid_argument("pressure.recovery_margin_m 和 recovery_speed_m_s 必须为有限正数");
  }
  if (cfg_.tilt_still_us < 0 || cfg_.tilt_interval_us <= 0 ||
      cfg_.tilt_conflict_us < 3000000 || cfg_.tilt_conflict_us > 60000000 ||
      !positive(cfg_.tilt_gyro_limit_rad_s) || !positive(cfg_.tilt_accel_tolerance_m_s2) ||
      cfg_.tilt_accel_tolerance_m_s2 >= cfg_.gravity_m_s2 || !positive(cfg_.tilt_variance_m2_s4) ||
      !positive(cfg_.tilt_nis_gate) || !positive(cfg_.tilt_transverse_limit_m_s2) ||
      cfg_.tilt_transverse_limit_m_s2 >= cfg_.gravity_m_s2)
  {
    throw std::invalid_argument("tilt 静止时长、更新间隔、角速率、比力门限、方差或 NIS 门限无效");
  }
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
  alignment_begin_us_ = 0;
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
  p.nis_gate_tilt = cfg_.tilt_nis_gate;
  // 深度失锁时恢复的是位置、速度的初始方差。核心不会从下面的协方差矩阵反推它们。
  p.p0_pos = cfg_.initial_variance[0];
  p.p0_vel = cfg_.initial_variance[1];
  p.noise = cfg_.noise;
  ug_ekf::Mat15 covariance = ug_ekf::Mat15::Zero();
  for (int i = 0; i < 5; ++i)
  {
    covariance.diagonal().segment<3>(3 * i).setConstant(cfg_.initial_variance[i]);
  }
  epoch_us_ = imu.stamp_us;
  alignment_begin_us_ = alignment_.front().stamp_us;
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

void AuvEskf::applyDepth(const DepthSample &depth)
{
  // 在源时间轴上判断是否连续。中途缺水压、总线故障或空气源切换都要重新计时。
  // 不能用帧数折算时间，例如 200 Hz 的 70 帧只有 0.35 s。
  const Time stamp = depth.stamp_us;
  const Time interval_us = stamp - latest_.pressure_us;
  // 两个被拒收的读数也要彼此相容。例如 4 m 和 6 m 每 50 ms 交替，不能凑满一秒。
  // 这里比较感压面本身，避免姿态预测漂移影响判断。突变后从新段首帧重新计时。
  const bool continuous = latest_.rejected_since_us > depth.source_fault_us && interval_us > 0 &&
                          interval_us <= cfg_.depth_timeout_us &&
                          std::abs(depth.depth_m - latest_.pressure_m) <=
                              cfg_.recovery_margin_m + cfg_.recovery_speed_m_s * interval_us * 1e-6;
  if (!continuous)
  {
    latest_.rejected_since_us = 0;
  }
  const bool elapsed = cfg_.depth_recovery_us > 0 && continuous &&
                       stamp - latest_.rejected_since_us >= cfg_.depth_recovery_us;
  auto &filter = latest_.filter;
  filter.prepareDepthRecovery(continuous, elapsed);
  latest_.pressure_us = stamp;
  latest_.pressure_m = depth.depth_m;
  const auto resets = filter.diag().depth_reset_count;
  const double seconds = double(stamp - epoch_us_) * 1e-6;
  // 使用观测时刻之前最近一次真正融合的对底速度。迟到外压重放时也按源时间决定，
  // 避免用后续重新锁底的信息回填先前的失锁段。
  const bool vertical_only = !recent(latest_.dvl_us, stamp, cfg_.dvl_timeout_us);
  if (filter.updateDepth(seconds, depth.depth_m, depth.variance_m2, vertical_only))
  {
    latest_.depth_us = stamp;
    latest_.rejected_since_us = 0;
  }
  else if (filter.diag().depth_reset_count != resets)
  {
    // 当前压力超门限，但核心已用它恢复垂向位置、速度和协方差。
    // 该帧仍然算拒收。下一帧正常融合才重新声明深度有效，不重置姿态。
    latest_.depth_us = 0;
    latest_.rejected_since_us = 0;
  }
  else if (latest_.rejected_since_us == 0)
  {
    latest_.rejected_since_us = stamp;
  }
}

void AuvEskf::updateTilt(const ImuSample &imu)
{
  if (!cfg_.tilt_enabled)
  {
    return;
  }
  // FRD 下静止比力指向上方。不能把加速度计的读数直接解释成水平姿态。
  // 角速率大或比力模长明显偏离 g 时只做惯导预测，运动结束后重新观察静止时间。
  // 比力模长只比 g 大约 0.05 m/s² 时，水平加速仍可能达到 1 m/s²。
  // 用当前预测姿态把局部向上单位向量转入 FRD，扣除沿该轴的投影。
  // 真正的俯仰转动会同时带动预测和实测方向，纯平移不会。
  const auto &x = latest_.filter.state();
  const Vec3 up = x.q_NB.conjugate() * (-Vec3::UnitZ());
  const Vec3 specific = imu.accel_frd_m_s2 - x.b_a;
  const double along = specific.dot(up);
  const double transverse = (specific - along * up).norm();
  const double magnitude_error = std::abs(specific.norm() - cfg_.gravity_m_s2);
  const bool conflict = along <= 0.0 || transverse >= cfg_.tilt_transverse_limit_m_s2;
  if (!conflict)
  {
    latest_.conflict_since_us = 0;
  }
  else if (latest_.conflict_since_us == 0)
  {
    latest_.conflict_since_us = imu.stamp_us;
  }
  else if (imu.stamp_us - latest_.conflict_since_us >= cfg_.tilt_conflict_us)
  {
    latest_.tilt_degraded = true;
  }

  // 方向差也可能来自姿态误差。仅在上锁、无明显转动、比力大小和方向稳定时
  // 尝试弱纠偏。0.60 m/s² 是约 3.5° 的小偏差范围，不能据此纠正任意大角度。
  // 上锁不等于绝对静止，因此仍要求三轴读数相对窗口起点没有明显变化。
  // 对齐完成后用扣除陀螺零偏的角速度，避免把静态零偏重复计入运动门限。
  const double angular_rate = (imu.gyro_frd_rad_s - x.b_g).norm();
  const bool dynamic = magnitude_error >= cfg_.tilt_accel_tolerance_m_s2 || along <= 0.0 ||
                       angular_rate >= cfg_.tilt_gyro_limit_rad_s;
  const bool candidate = conflict && !dynamic && imu.disarmed_since_us > 0 &&
                         imu.disarmed_since_us <= imu.stamp_us && transverse < .60 &&
                         angular_rate < cfg_.alignment_gyro_limit_rad_s &&
                         magnitude_error < cfg_.alignment_accel_tolerance_m_s2;
  if (!candidate)
  {
    latest_.weak_since_us = 0;
  }
  else if (latest_.weak_since_us < imu.disarmed_since_us ||
           (imu.accel_frd_m_s2 - latest_.weak_reference).norm() > cfg_.alignment_accel_scatter_m_s2)
  {
    latest_.weak_since_us = imu.stamp_us;
    latest_.weak_reference = imu.accel_frd_m_s2;
  }
  const bool weak = candidate && latest_.weak_since_us > 0 &&
                    imu.stamp_us - latest_.weak_since_us >= cfg_.tilt_conflict_us;
  if (dynamic || (conflict && !weak))
  {
    ++latest_.tilt_motion_skips;
    latest_.still_since_us = 0;
    return;
  }
  if (latest_.still_since_us == 0)
  {
    latest_.still_since_us = imu.stamp_us;
  }
  if ((!weak && imu.stamp_us - latest_.still_since_us < cfg_.tilt_still_us) ||
      (latest_.tilt_us > 0 && imu.stamp_us - latest_.tilt_us < cfg_.tilt_interval_us))
  {
    return;
  }
  // 直接使用原始比力，核心观测模型中已包含加计零偏。重力无法提供绝对航向。
  latest_.tilt_us = imu.stamp_us;
  const double seconds = double(imu.stamp_us - epoch_us_) * 1e-6;
  // 弱纠偏的观测方差放大到四倍，降低单次观测的权重。恢复正常门限并通过
  // 一次普通观测才清除降级标志。仅有时间流逝或 NIS 拒收都不能清除告警。
  const double variance = cfg_.tilt_variance_m2_s4 * (weak ? 4.0 : 1.0);
  if (latest_.filter.updateAccelTilt(seconds, imu.accel_frd_m_s2, variance))
  {
    if (weak)
    {
      ++latest_.tilt_weak_updates;
    }
    else
    {
      latest_.tilt_degraded = false;
    }
  }
}

void AuvEskf::applyAt(Time stamp, const Measurements &z, const ImuSample &imu)
{
  const double seconds = double(stamp - epoch_us_) * 1e-6;
  // 同一时刻固定先深度、后速度。压力杆臂在核心的预测深度和 H 中处理且只处理一次。
  // 同时收到明确失锁时，立即撤销上次速度的有效性，避免这一帧水压仍然拉动姿态。
  if (z.dvl && !z.dvl->bottom_lock)
  {
    latest_.locked_frames = 0;
    latest_.dvl_us = 0;
    latest_.last_lock_us = 0;
  }
  if (z.depth)
  {
    applyDepth(*z.depth);
  }
  if (!z.dvl || !z.dvl->bottom_lock)
  {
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
  if (!predictTo(imu.stamp_us, imu))
  {
    return false;
  }
  // 同一份比力最多观测一次。不能在上面的水压、DVL 分段预测中重复校正。
  updateTilt(imu);
  return finite(latest_.filter);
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

  return replayFrom(t);
}

Check AuvEskf::revokeDisarmedFrom(Time stamp_us)
{
  if (!aligned() || !cfg_.tilt_enabled || stamp_us <= epoch_us_ || stamp_us > latest_.stamp_us)
  {
    return Check::Ok;
  }
  // 只回溯仍在缓存中的本段数据。早于下一次独立上锁段的旧报告不能撤回新段。
  // 即使当时未达到弱校正条件，也要清掉旧许可，避免迟到压力重放时重新用上它。
  Time first = 0;
  for (auto &frame : history_)
  {
    auto &step = frame.imu;
    if (step.stamp_us >= stamp_us && step.disarmed_since_us > 0 &&
        step.disarmed_since_us <= stamp_us)
    {
      step.disarmed_since_us = 0;
      if (first == 0)
      {
        first = step.stamp_us;
      }
    }
  }
  return first > 0 ? replayFrom(first) : Check::Ok;
}

Check AuvEskf::replayFrom(Time t)
{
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
  if (depth.stamp_us <= 0 || depth.source_fault_us < 0 || !std::isfinite(depth.depth_m) ||
      !positive(depth.variance_m2))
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
  out.tilt_motion_skips = latest_.tilt_motion_skips;
  out.tilt_degraded = latest_.tilt_degraded;
  out.tilt_weak_updates = latest_.tilt_weak_updates;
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
