#include "rov_auv2_estimation/session.h"
#include <Eigen/LU>
#include <stdexcept>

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
  else if (disarmed_ && !locked(now))
  {
    clearHistory();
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
  const auto batch = adapter_.decodeImu(imu, now);
  if (batch.discontinuity)
  {
    ++counts_.imu_rejected;
    if (batch.check == Check::Stale)
    {
      ++counts_.stale_imu_packets;
    }
    counts_.last_imu_fault = batch.check;
    counts_.last_imu_fault_us = now;
    // 同一次时钟跳变可能使整批排队消息一起过期。逐帧计拒绝，只在首帧中断一次。
    if (!imu_interrupted_)
    {
      ++counts_.imu_interruptions;
      clearHistory();
      imu_interrupted_ = true;
    }
    return imu_check_ = batch.check;
  }
  if (batch.check == Check::Late)
  {
    ++counts_.imu_rejected;
  }
  else
  {
    imu_interrupted_ = false;
  }
  imu_check_ = batch.check;
  for (const auto &step : batch.samples)
  {
    ++counts_.imu_steps;
    imu_check_ = estimator_.onImu(step);
    if (imu_check_ == Check::Gap || imu_check_ == Check::Invalid)
    {
      const auto last = imu_check_;
      ++counts_.imu_rejected;
      ++counts_.imu_interruptions;
      counts_.last_imu_fault = last;
      counts_.last_imu_fault_us = now;
      // onImu 已重置数学核心，这里只清理外部会话。
      clearHistory(false);
      imu_interrupted_ = true;
      return imu_check_ = last;
    }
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
  const auto result = adapter_.decodePressure(raw, now, cfg_.pressure_variance_m2);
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
  Estimate out = estimator_.estimate(authorized ? now : 0);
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
