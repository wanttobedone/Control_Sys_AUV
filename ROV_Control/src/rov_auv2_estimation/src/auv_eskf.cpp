#include "rov_auv2_estimation/auv_eskf.h"

#include <algorithm>
#include <cmath>
#include <iterator>

namespace rov_auv2
{
namespace
{
constexpr double kNoGate = 1e12; // 该项更新不设拒收门限

bool recent(Time sample_us, Time now_us, Time limit_us)
{
  return sample_us > 0 && now_us - sample_us <= limit_us;
}

bool finite(const ug_ekf::Eskf &filter)
{
  const auto &x = filter.state();
  return x.p_NED.allFinite() && x.v_NED.allFinite() && x.q_NB.coeffs().allFinite() &&
         x.b_g.allFinite() && x.b_a.allFinite() && filter.covariance().allFinite();
}
} // namespace

// ---------------------------------------------------------------------------
// 收到一帧 IMU。会话层 EstimationSession::onImu() 每帧调用一次。
// ---------------------------------------------------------------------------

Check AuvEskf::onImu(const ImuSample &raw)
{
  const Time step = raw.stamp_us - latest_.stamp_us;
  // 间隔超过 imu_gap_us 是断流。飞控重启或重新对时后时间会往回跳，也按断流处理。
  const bool gap = running() && std::abs(step) > cfg_.imu_gap_us;
  if ((!running() || gap) && !raw.accel_valid)
  {
    return Check::Waiting; // 这两种情况要靠这一帧的重力定倾角，等下一帧
  }
  if (!running())
  {
    start(raw);
    return Check::Ok;
  }
  if (!gap && step <= 0)
  {
    return Check::Late;
  }

  ImuSample imu = raw;
  if (!imu.accel_valid)
  {
    imu.accel_frd_m_s2 = latest_.accel; // 加计撞满量程，沿用上一帧比力，陀螺照常积分
  }
  forgetBias(imu);
  if (gap)
  {
    anchor(imu);
    return Check::Gap;
  }

  advance(imu);
  if (!finite(latest_.filter))
  {
    ++resets_;
    start(imu);
    return Check::Invalid;
  }
  history_.push_back({imu, latest_});
  pruneHistory();
  if (!bias_learned_)
  {
    learnBias(imu);
  }
  return raw.accel_valid ? Check::Ok : Check::Clipped;
}

// 用第一帧 IMU 建立滤波器。零偏先当作 0，航向取配置的初值，倾角在 anchor() 里由重力给出。
void AuvEskf::start(const ImuSample &imu)
{
  ug_ekf::InitParams p{};
  p.g = cfg_.gravity_m_s2;
  p.r_pressure_FRD = cfg_.pressure_arm_frd_m;
  p.noise = cfg_.noise;
  p.dt_max = double(cfg_.imu_gap_us) * 1e-6 + 1e-10; // 余量抵消微秒换成秒的舍入
  p.nis_gate_depth = cfg_.depth_nis_gate;
  p.depth_reset_streak = cfg_.depth_reset_after;
  p.p0_pos = cfg_.initial_variance[0]; // 深度改以探头为准时，深度和垂直速度回到这两个方差
  p.p0_vel = cfg_.initial_variance[1];
  p.nis_gate_tilt = kNoGate; // 晃动时降低重力的权重，不拒收，见 updateTilt()
  p.nis_gate_gps_velocity = kNoGate; // 借这条更新实现“水平速度约为 0”，见 boundUnobserved()

  ug_ekf::State x;
  x.q_NB = Eigen::AngleAxisd(cfg_.initial_yaw_rad, Vec3::UnitZ());
  ug_ekf::Mat15 covariance = ug_ekf::Mat15::Zero();
  covariance.diagonal().segment<3>(ug_ekf::kIdxDeltaBg).setConstant(cfg_.initial_variance[3]);
  covariance.diagonal().segment<3>(ug_ekf::kIdxDeltaBa).setConstant(cfg_.initial_variance[4]);
  latest_.filter.initialize(p, x, covariance);
  gyro_calibration_ = imu.gyro_calibration;
  accel_calibration_ = imu.accel_calibration;
  bias_learned_ = false;
  anchor(imu);
}

// 从这一帧重新取倾角，用于第一帧，以及断流后的第一帧。
//
// 断流期间转了多少无从得知。横滚、俯仰改由这一帧的重力方向给出，速度归零，
// 位置、速度、姿态的方差回到初值。航向和两组零偏沿用断流前的值。
//
// FRD 下静止时比力 f = -R^T * (0, 0, g)，由此得到
//   俯仰 = atan2(f_x, sqrt(f_y^2 + f_z^2))，横滚 = atan2(-f_y, -f_z)。
void AuvEskf::anchor(const ImuSample &imu)
{
  epoch_us_ = imu.stamp_us;
  latest_.stamp_us = imu.stamp_us;
  latest_.gyro = imu.gyro_frd_rad_s;
  latest_.accel = imu.accel_frd_m_s2;
  latest_.depth_us = 0;
  latest_.dvl_us = 0;
  latest_.tilt_us = 0;
  still_ = Still{};

  auto x = latest_.filter.state();
  const Mat3 rotation = x.q_NB.toRotationMatrix();
  const double yaw = std::atan2(rotation(1, 0), rotation(0, 0));
  const Vec3 f = imu.accel_frd_m_s2 - x.b_a;
  const double pitch = std::atan2(f.x(), std::hypot(f.y(), f.z()));
  const double roll = std::atan2(-f.y(), -f.z());
  x.q_NB = Eigen::AngleAxisd(yaw, Vec3::UnitZ()) * Eigen::AngleAxisd(pitch, Vec3::UnitY()) *
           Eigen::AngleAxisd(roll, Vec3::UnitX());
  x.v_NED.setZero();

  auto covariance = latest_.filter.covariance();
  covariance.topRows<9>().setZero();
  covariance.leftCols<9>().setZero();
  for (int i = 0; i < 3; ++i)
  {
    covariance.diagonal().segment<3>(3 * i).setConstant(cfg_.initial_variance[i]);
  }
  setState(x, covariance);
  dropHistory();
}

// 从上一帧走到这一帧。途中若有水压或 DVL，先积分到它的采样时刻，再做更新。
// 实时运行和重算历史都走这里。
void AuvEskf::advance(const ImuSample &imu)
{
  // 中间丢了帧时，用缺口两端的平均角速度和平均比力走完这一段。
  ImuSample rate = imu;
  if (framesLost(imu.stamp_us - latest_.stamp_us, imu))
  {
    rate.gyro_frd_rad_s = 0.5 * (latest_.gyro + imu.gyro_frd_rad_s);
    rate.accel_frd_m_s2 = 0.5 * (latest_.accel + imu.accel_frd_m_s2);
  }
  auto next = measurements_.upper_bound(latest_.stamp_us);
  for (; next != measurements_.end() && next->first <= imu.stamp_us; ++next)
  {
    predictTo(next->first, rate);
    if (next->second.depth)
    {
      applyDepth(*next->second.depth);
    }
    if (next->second.dvl)
    {
      applyDvl(*next->second.dvl, rate.gyro_frd_rad_s);
    }
  }
  predictTo(imu.stamp_us, rate);
  latest_.gyro = imu.gyro_frd_rad_s;
  latest_.accel = imu.accel_frd_m_s2;

  if (imu.stamp_us - latest_.tilt_us >= cfg_.tilt_interval_us)
  {
    latest_.tilt_us = imu.stamp_us;
    boundUnobserved();
    if (imu.accel_valid)
    {
      updateTilt(imu);
    }
  }
}

void AuvEskf::predictTo(Time stamp_us, const ImuSample &rate)
{
  latest_.filter.predictImu(seconds(stamp_us), rate.gyro_frd_rad_s, rate.accel_frd_m_s2);
  latest_.stamp_us = stamp_us;
}

// ---------------------------------------------------------------------------
// 各项更新
// ---------------------------------------------------------------------------

// 用重力方向把倾角慢慢拉回来，每 50 ms 一次。
//
// 比力 a 与按当前姿态推算的 b_a + g_body 差得越多，越可能是艇在加速，这次就越不可信：
//   观测方差 = tilt_variance + tilt_motion_weight * |a - b_a - g_body|^2。
// 权重会变小，但不会到零。所以不管倾角因为什么偏了，最后都能拉回来。
void AuvEskf::updateTilt(const ImuSample &imu)
{
  const auto &x = latest_.filter.state();
  const Vec3 gravity = x.q_NB.conjugate() * Vec3(0, 0, -cfg_.gravity_m_s2);
  const double off = (imu.accel_frd_m_s2 - x.b_a - gravity).squaredNorm();
  latest_.filter.updateAccelTilt(seconds(imu.stamp_us), imu.accel_frd_m_s2,
                                 cfg_.tilt_variance_m2_s4 + cfg_.tilt_motion_weight * off);
}

// 没有传感器能观测的量，不让误差越积越大。每 50 ms 一次，在重力校正之前。
//
// 航向：没有航向传感器，局部坐标系的 X 轴就是我们自己认定的方向，航向误差按定义为零。
//   把姿态误差的协方差投影到垂直于重力的平面。留 1e-8 rad^2，让协方差保持正定。
// 水平位置和速度：没有对底速度时，加计零偏一直积分，几分钟就能积出几十 m/s。
//   水平位置清零并断开相关。水平速度用一条很弱的“约为 0”拉住，标准差约 5.7 m/s，
//   真实的加速不会被它压掉。
// 不做这两件事，方差会通过互协方差把倾角带偏，DVL 刚锁底时也会给出错误的速度。
void AuvEskf::boundUnobserved()
{
  const bool no_dvl = !recent(latest_.dvl_us, latest_.stamp_us, cfg_.dvl_timeout_us);
  auto x = latest_.filter.state();
  const Vec3 down = x.q_NB.conjugate() * Vec3::UnitZ(); // 重力方向在机体系中的单位向量
  ug_ekf::Mat15 keep = ug_ekf::Mat15::Identity();
  keep.block<3, 3>(ug_ekf::kIdxDeltaTh, ug_ekf::kIdxDeltaTh) -= down * down.transpose();
  if (no_dvl)
  {
    x.p_NED.head<2>().setZero();
    keep(0, 0) = 0.0;
    keep(1, 1) = 0.0;
  }
  ug_ekf::Mat15 covariance = keep * latest_.filter.covariance() * keep.transpose();
  covariance.block<3, 3>(ug_ekf::kIdxDeltaTh, ug_ekf::kIdxDeltaTh) +=
      1e-8 * down * down.transpose();
  if (no_dvl)
  {
    covariance(0, 0) = cfg_.initial_variance[0];
    covariance(1, 1) = cfg_.initial_variance[0];
  }
  setState(x, covariance);
  if (no_dvl)
  {
    latest_.filter.updateGpsVelocity(seconds(latest_.stamp_us), ug_ekf::Vec2::Zero(),
                                     ug_ekf::Mat2::Identity() * cfg_.zero_speed_variance,
                                     latest_.gyro);
  }
}

// 深度更新。没有可用的对底速度时，水平加速会让深度误差和俯仰误差相关，一次深度修正就能把
// 俯仰带偏，所以只允许它改深度和垂直速度。
// 连续拒收 depth_reset_after 次后，滤波器改以探头为准，这一帧也算用上了。
void AuvEskf::applyDepth(const DepthSample &depth)
{
  const bool vertical_only = !recent(latest_.dvl_us, depth.stamp_us, cfg_.dvl_timeout_us);
  const auto resets = latest_.filter.diag().depth_reset_count;
  const bool accepted = latest_.filter.updateDepth(seconds(depth.stamp_us), depth.depth_m,
                                                   depth.variance_m2, vertical_only);
  if (accepted || latest_.filter.diag().depth_reset_count != resets)
  {
    latest_.depth_us = depth.stamp_us;
  }
}

// 对底速度更新。被拒收只丢这一帧，超过 dvl_timeout_us 没有可用的才算断。
// 断过之后的第一帧先调 restartSpeed()，速度直接取测量值。
void AuvEskf::applyDvl(const DvlSample &dvl, const Vec3 &gyro)
{
  if (!recent(latest_.dvl_us, dvl.stamp_us, cfg_.dvl_timeout_us))
  {
    restartSpeed();
  }
  if (latest_.filter.updateDvl(seconds(dvl.stamp_us), dvl.velocity_frd_m_s, dvl.covariance_frd,
                               gyro, cfg_.dvl_arm_frd_m, cfg_.dvl_gyro_variance, cfg_.dvl_nis_gate))
  {
    latest_.dvl_us = dvl.stamp_us;
  }
}

// 放开水平速度，断开它与其他状态的相关。紧接着的 DVL 更新会把速度改成测量值，姿态不跟着跳。
void AuvEskf::restartSpeed()
{
  auto covariance = latest_.filter.covariance();
  for (int i : {ug_ekf::kIdxDeltaV, ug_ekf::kIdxDeltaV + 1})
  {
    covariance.row(i).setZero();
    covariance.col(i).setZero();
    covariance(i, i) = cfg_.restart_speed_variance;
  }
  setState(latest_.filter.state(), covariance);
}

// ---------------------------------------------------------------------------
// 陀螺和加计零偏
// ---------------------------------------------------------------------------

// 第一次连续静止满 still_us 时，把陀螺均值当作零偏。它减慢航向漂移，不影响姿态何时可用。
// 均值超过 still_rate 的，更像是在缓慢转动，不学。静止一断或检查不过，就从头计时。
void AuvEskf::learnBias(const ImuSample &imu)
{
  if (imu.gyro_frd_rad_s.norm() > cfg_.still_gyro_rad_s ||
      std::abs(imu.accel_frd_m_s2.norm() - cfg_.gravity_m_s2) > cfg_.still_accel_m_s2)
  {
    still_ = Still{};
    return;
  }
  if (still_.count == 0)
  {
    still_.since_us = imu.stamp_us;
  }
  ++still_.count;
  still_.gyro_sum += imu.gyro_frd_rad_s;
  still_.accel_sum += imu.accel_frd_m_s2;
  still_.accel_square_sum += imu.accel_frd_m_s2.squaredNorm();
  if (imu.stamp_us - still_.since_us < cfg_.still_us)
  {
    return;
  }
  const Vec3 gyro = still_.gyro_sum / still_.count;
  const Vec3 accel = still_.accel_sum / still_.count;
  // 三轴合计的散布，sqrt(E|a|^2 - |E a|^2)。
  const double scatter =
      std::sqrt(std::max(0.0, still_.accel_square_sum / still_.count - accel.squaredNorm()));
  still_ = Still{};
  if (scatter > cfg_.still_scatter_m_s2 || gyro.norm() > cfg_.still_rate_rad_s)
  {
    return;
  }
  setBias(ug_ekf::kIdxDeltaBg, gyro, cfg_.learned_bias_variance);
  bias_learned_ = true;
}

// 飞控重新校准了某个传感器，读数已经扣掉新的零偏，之前估计的零偏作废。
// 只重置这一组，姿态、深度和速度不动。
void AuvEskf::forgetBias(const ImuSample &imu)
{
  if (imu.gyro_calibration != gyro_calibration_)
  {
    gyro_calibration_ = imu.gyro_calibration;
    setBias(ug_ekf::kIdxDeltaBg, Vec3::Zero(), cfg_.initial_variance[3]);
    bias_learned_ = false;
    still_ = Still{};
  }
  if (imu.accel_calibration != accel_calibration_)
  {
    accel_calibration_ = imu.accel_calibration;
    setBias(ug_ekf::kIdxDeltaBa, Vec3::Zero(), cfg_.initial_variance[4]);
  }
}

// 改写一组零偏，断开它与其他状态的相关。index 为该组在误差状态中的起始位置。
void AuvEskf::setBias(int index, const Vec3 &value, double variance)
{
  auto x = latest_.filter.state();
  (index == ug_ekf::kIdxDeltaBg ? x.b_g : x.b_a) = value;
  auto covariance = latest_.filter.covariance();
  covariance.middleRows<3>(index).setZero();
  covariance.middleCols<3>(index).setZero();
  covariance.diagonal().segment<3>(index).setConstant(variance);
  setState(x, covariance);
  dropHistory(); // 旧快照里还是旧零偏，不能再从它们重算
}

void AuvEskf::setState(const ug_ekf::State &x, const ug_ekf::Mat15 &covariance)
{
  latest_.filter.reanchor(seconds(latest_.stamp_us), x, covariance);
}

// ---------------------------------------------------------------------------
// 水压、DVL 和历史重算
// ---------------------------------------------------------------------------

Check AuvEskf::onDepth(const DepthSample &depth)
{
  if (!running())
  {
    return Check::Waiting;
  }
  if (tooFar(depth.stamp_us))
  {
    return Check::Late;
  }
  measurements_[depth.stamp_us].depth = depth;
  replayFrom(depth.stamp_us);
  return Check::Ok;
}

Check AuvEskf::onDvl(const DvlSample &dvl)
{
  if (!running())
  {
    return Check::Waiting;
  }
  if (tooFar(dvl.stamp_us))
  {
    return Check::Late;
  }
  measurements_[dvl.stamp_us].dvl = dvl;
  replayFrom(dvl.stamp_us);
  return Check::Ok;
}

// 早于保存的历史就无法重算。比最新 IMU 还晚很多的，是两路时间戳对不上。
bool AuvEskf::tooFar(Time stamp_us) const
{
  return stamp_us <= base_.stamp_us || stamp_us > latest_.stamp_us + cfg_.history_us;
}

// 退回 stamp_us 之前的那份快照，把后面保存的 IMU 重新走一遍。
// 采样时刻比最新 IMU 晚时，没有要重算的，样本留在 measurements_ 里等下一帧 IMU。
void AuvEskf::replayFrom(Time stamp_us)
{
  const auto first =
      std::lower_bound(history_.begin(), history_.end(), stamp_us,
                       [](const Frame &frame, Time t) { return frame.imu.stamp_us < t; });
  latest_ = first == history_.begin() ? base_ : std::prev(first)->after;
  for (auto frame = first; frame != history_.end(); ++frame)
  {
    advance(frame->imu);
    frame->after = latest_;
    ++replayed_;
  }
}

void AuvEskf::pruneHistory()
{
  while (history_.front().imu.stamp_us <= latest_.stamp_us - cfg_.history_us)
  {
    base_ = history_.front().after;
    history_.pop_front();
  }
  measurements_.erase(measurements_.begin(), measurements_.upper_bound(base_.stamp_us));
}

void AuvEskf::dropHistory()
{
  base_ = latest_;
  history_.clear();
  measurements_.clear();
}

// ---------------------------------------------------------------------------
// 输出
// ---------------------------------------------------------------------------

Estimate AuvEskf::estimate(bool imu_alive) const
{
  Estimate out;
  out.stamp_us = latest_.stamp_us;
  out.last_depth_us = latest_.depth_us;
  out.last_dvl_us = latest_.dvl_us;
  out.bias_learned = bias_learned_;
  out.resets = resets_;
  out.replayed_steps = replayed_;
  out.diagnostics = latest_.filter.diag();
  if (!running() || !imu_alive)
  {
    return out;
  }
  const auto &x = latest_.filter.state();
  out.attitude_valid = true;
  out.q_local_frd = x.q_NB;
  out.omega_frd_rad_s = latest_.gyro - x.b_g;
  if (recent(latest_.depth_us, latest_.stamp_us, cfg_.depth_timeout_us))
  {
    out.depth_valid = true;
    out.depth_m = x.p_NED.z();
    out.vertical_speed_m_s = x.v_NED.z();
    out.depth_variance_m2 = latest_.filter.covariance()(2, 2);
  }
  if (recent(latest_.dvl_us, latest_.stamp_us, cfg_.dvl_timeout_us))
  {
    out.velocity_valid = true;
    out.velocity_frd_m_s = x.q_NB.conjugate() * x.v_NED;
  }
  return out;
}
} // namespace rov_auv2
