#include "rov_auv2_estimation/session.h"
#include <Eigen/LU>
#include <algorithm>
#include <stdexcept>
#include <string>

namespace rov_auv2
{
EstimationSession::EstimationSession(const SessionConfig &cfg)
    : cfg_(cfg), adapter_(cfg.adapter), estimator_(cfg.estimator)
{
  if (cfg_.status_timeout_us <= 0 || !std::isfinite(cfg_.pressure_variance_m2) ||
      cfg_.pressure_variance_m2 <= 0 || cfg_.estimator.gravity_m_s2 != cfg_.adapter.gravity_m_s2 ||
      cfg_.estimator.max_step_us != cfg_.adapter.max_imu_interval_us ||
      !(cfg_.rotation_frd_dvl.transpose() * cfg_.rotation_frd_dvl)
           .isApprox(Mat3::Identity(), 1e-8) ||
      std::abs(cfg_.rotation_frd_dvl.determinant() - 1.0) > 1e-8)
  {
    throw std::invalid_argument("上锁超时、压力方差、时基、重力或 DVL 旋转配置错误");
  }
  if (cfg_.adapter.imu_short_gap_period_us > 0 &&
      cfg_.imu_gap_recovery_us <= cfg_.adapter.max_imu_interval_us)
  {
    throw std::invalid_argument("imu_gap_recovery_us=" + std::to_string(cfg_.imu_gap_recovery_us) +
                                " 必须大于 max_imu_interval_us，避免连续近似");
  }
  if (!cfg_.adapter.water_id)
  {
    pressure_check_ = Check::Unconfigured;
  }
  if (!cfg_.dvl_enabled)
  {
    dvl_check_ = Check::Unconfigured;
  }
}

void EstimationSession::clearHistory(bool reset_filter)
{
  if (reset_filter)
  {
    estimator_.reset();
  }
  adapter_ = Px4SampleAdapter(cfg_.adapter);
  last_imu_us_ = 0;
  recovery_start_us_ = 0;
  water_fault_us_ = 0;
  dvl_fault_us_ = 0;
  air_id_ = 0;
  pressure_sources_ = {};
  imu_interrupted_ = false;
  pressure_check_ = cfg_.adapter.water_id ? Check::Waiting : Check::Unconfigured;
  dvl_check_ = cfg_.dvl_enabled ? Check::Waiting : Check::Unconfigured;
  imu_check_ = Check::Waiting;
}

void EstimationSession::invalidateSource()
{
  clearHistory();
  status_us_ = 0;
  disarmed_ = false;
}

bool EstimationSession::locked(Time now) const
{
  return disarmed_ && status_us_ > 0 && now > 0 && now - status_us_ <= cfg_.status_timeout_us &&
         status_us_ - now <= cfg_.adapter.max_clock_lead_us;
}

bool EstimationSession::imuDegraded() const
{
  // 只靠收到的新数据结束恢复期。接收端空等两秒不能把旧估计变回正常。
  return recovery_start_us_ > 0 && last_imu_us_ - recovery_start_us_ < cfg_.imu_gap_recovery_us;
}

void EstimationSession::noteShortGap(Time stamp_us, Time missing_us)
{
  // 每对原始样本只记一次。加计插值可能延后一步，迟到的外压还会重放这一步。
  // 因此只在本层接纳缺口时计数，不在数学核心的预测或重放中计数。
  recovery_start_us_ = stamp_us;
  ++counts_.imu_short_gaps;
  counts_.last_short_gap_us = stamp_us;
  counts_.last_gap_missing_us = missing_us;
}

Check EstimationSession::interruptImu(Check cause, Time now, bool reset_filter)
{
  counts_.last_imu_fault = cause;
  counts_.last_imu_fault_us = now;
  // 断流后可能又收到整批过期帧。逐帧报告拒绝，直到新数据到来只重置一次。
  if (!imu_interrupted_)
  {
    ++counts_.imu_interruptions;
    if (ever_aligned_)
    {
      ++counts_.imu_interruptions_after_alignment;
    }
    clearHistory(reset_filter);
    imu_interrupted_ = true;
  }
  imu_check_ = cause;
  return cause;
}

void EstimationSession::observeTime(Time now)
{
  // 由接收时钟判断整段时间回退。仅消息源乱序走各自的迟到处理。
  if (now <= 0 || (last_receive_us_ > 0 && now < last_receive_us_))
  {
    clearHistory();
    status_us_ = 0;
    disarmed_ = false;
    ++counts_.clock_resets;
  }
  else if (last_imu_us_ > 0 && now - last_imu_us_ > cfg_.estimator.imu_timeout_us)
  {
    // 节点定时发布和其他传感器回调均经过此处，无须等待下一帧 IMU 才发现静默。
    // 回放期间所有话题可能同时静默，恢复时须同时检查上锁时效，不能漏记 IMU 超时。
    interruptImu(Check::ImuTimeout, now);
    disarmed_ = locked(now);
  }
  else if (disarmed_ && !locked(now))
  {
    // 若之前的定时回调已因断流重置，仍清空这期间收到的压力等缓存。
    // 同一段断流只重置一次，积压的过期 IMU 也不能再算一次新故障。
    const bool interrupted = imu_interrupted_;
    clearHistory(!interrupted);
    imu_interrupted_ = interrupted;
    disarmed_ = false;
  }
  last_receive_us_ = now;
}

Check EstimationSession::onStatus(Time stamp, bool disarmed, Time now)
{
  observeTime(now);
  ++counts_.status_packets;
  const bool fresh = stamp > 0 && now > 0 && now - stamp <= cfg_.status_timeout_us &&
                     stamp - now <= cfg_.adapter.max_clock_lead_us;
  // 一旦见到非上锁报告就作废当前会话，即使该报告迟到或同戳。只有更新的上锁报告才能恢复。
  if (!disarmed)
  {
    ++counts_.armed_reports;
    if (fresh && stamp > status_us_)
    {
      status_us_ = stamp;
    }
    if (disarmed_)
    {
      clearHistory();
    }
    disarmed_ = false;
    return Check::Invalid;
  }
  if (!fresh)
  {
    return Check::Stale;
  }
  if (stamp <= status_us_)
  {
    return Check::Late;
  }
  status_us_ = stamp;
  disarmed_ = true;
  return Check::Ok;
}

Check EstimationSession::onImu(const RawImu &imu, Time now)
{
  observeTime(now);
  ++counts_.imu_packets;
  if (imu.gyro_dt_us != imu.accel_dt_us)
  {
    ++counts_.unequal_intervals;
  }
  if (!locked(now))
  {
    ++counts_.imu_without_lock;
    return imu_check_ = Check::Waiting;
  }
  // 对齐期只用连续实测。恢复间隔按两个缺口后的源时刻计算，串口排队不改判据。
  const bool recovered =
      recovery_start_us_ == 0 || (imu.stamp_us >= recovery_start_us_ &&
                                  imu.stamp_us - recovery_start_us_ >= cfg_.imu_gap_recovery_us);
  const auto batch = adapter_.decodeImu(imu, now, estimator_.aligned() && recovered);
  if (batch.discontinuity)
  {
    ++counts_.imu_rejected;
    if (batch.check == Check::Stale)
    {
      ++counts_.stale_imu_packets;
    }
    return interruptImu(batch.check, now);
  }
  if (batch.check == Check::Late)
  {
    ++counts_.imu_rejected;
    return imu_check_ = batch.check;
  }
  imu_interrupted_ = false;
  last_imu_us_ = imu.stamp_us;
  if (batch.missing_us > 0)
  {
    noteShortGap(imu.stamp_us, batch.missing_us);
  }
  imu_check_ = batch.check;
  for (const auto &step : batch.samples)
  {
    ++counts_.imu_steps;
    imu_check_ = estimator_.onImu(step);
    if (imu_check_ == Check::Gap || imu_check_ == Check::Invalid)
    {
      ++counts_.imu_rejected;
      // onImu 已重置数学核心，这里只清理外部会话。
      return interruptImu(imu_check_, now, false);
    }
    ever_aligned_ = ever_aligned_ || estimator_.aligned();
  }
  return imu_check_;
}

Check EstimationSession::onAir(std::uint32_t device_id, Time sample, Time now)
{
  observeTime(now);
  if (!locked(now))
  {
    return Check::Waiting;
  }
  const Check c = adapter_.observeAir(device_id, sample, now);
  if (c == Check::Ok || c == Check::AirSelection)
  {
    air_id_ = device_id;
  }
  if (c == Check::AirSelection)
  {
    pressure_check_ = c;
    water_fault_us_ = now;
  }
  return c;
}

Check EstimationSession::onPressure(const RawBaro &raw, Time now)
{
  observeTime(now);
  ++counts_.pressure_packets;
  if (!locked(now))
  {
    return pressure_check_ = Check::Waiting;
  }
  auto result = adapter_.decodePressure(raw, now, cfg_.pressure_variance_m2);
  // 保存两个实例各自最近一条原始读数。诊断不参与选源，不给滤波器提供备用数据。
  if (raw.instance >= 0 && raw.instance < 2)
  {
    auto &d = pressure_sources_[raw.instance];
    const bool same = d.packets > 0 && d.last.device_id == raw.device_id;
    const auto previous = d.last.error_count;
    ++d.packets;
    d.received_us = now;
    d.error_increase = same && raw.error_count > previous ? raw.error_count - previous : 0;
    d.counter_reset = same && raw.error_count < previous;
    d.check = result.check;
    d.last = raw;
  }
  if (result.check == Check::OtherDevice)
  {
    return result.check;
  }
  if (result.invalidate_depth)
  {
    water_fault_us_ = now;
  }
  if (!result.sample)
  {
    ++counts_.pressure_rejected;
    return pressure_check_ = result.check;
  }
  // 把故障边界随这帧一起保存。不能在迟到样本重放时使用未来的故障时刻。
  result.sample->source_fault_us = water_fault_us_;
  pressure_check_ = estimator_.onDepth(*result.sample);
  if (pressure_check_ == Check::Ok)
  {
    ++counts_.depth_queued;
  }
  else
  {
    ++counts_.pressure_rejected;
  }
  return pressure_check_;
}

Check EstimationSession::onDvl(Time stamp, bool lock, const Vec3 &velocity, const Mat3 &cov,
                               Time now)
{
  observeTime(now);
  if (!cfg_.dvl_enabled)
  {
    return dvl_check_ = Check::Unconfigured;
  }
  if (!locked(now))
  {
    return dvl_check_ = Check::Waiting;
  }
  DvlSample z;
  dvl_check_ = adapter_.decodeDvl(stamp, now, lock, velocity, cov, cfg_.rotation_frd_dvl, z);
  if (dvl_check_ != Check::Ok)
  {
    // 失锁立刻撤销速度有效位，不把零速度当成观测。重获锁后需要连续合格样本。
    dvl_fault_us_ = now;
    // 能确定源时刻就按该时刻撤销冲突观测。时钟不可信时只记录本地失锁事件。
    if (z.stamp_us <= 0)
    {
      z.stamp_us = now;
    }
    estimator_.onDvl(z);
    return dvl_check_;
  }
  dvl_check_ = estimator_.onDvl(z);
  return dvl_check_;
}

Estimate EstimationSession::estimate(Time now)
{
  observeTime(now);
  const bool authorized = locked(now);
  // 刚通过适配器时效检查的 IMU 允许比接收时钟略快（本艇上限 2 ms）。
  // 用不早于该帧的时刻查询估计，避免同一帧在输出时被误判为来自未来。
  // 不修改源时刻或接收时钟。上锁、空气源检查和断流判定仍使用实际接收时刻。
  Estimate out = estimator_.estimate(authorized ? std::max(now, last_imu_us_) : 0);
  if (!adapter_.airValid(now) || out.last_depth_us <= water_fault_us_)
  {
    out.depth_valid = false;
    out.depth_m = kInvalid;
    out.depth_variance_m2 = kInvalid;
    out.vertical_speed_m_s = kInvalid;
  }
  if (out.last_dvl_us <= dvl_fault_us_)
  {
    out.velocity_valid = false;
    out.velocity_frd_m_s.setConstant(kInvalid);
  }
  return out;
}
} // namespace rov_auv2
