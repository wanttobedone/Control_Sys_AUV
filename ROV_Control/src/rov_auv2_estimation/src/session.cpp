#include "rov_auv2_estimation/session.h"

namespace rov_auv2
{
EstimationSession::EstimationSession(const SessionConfig &config)
    : cfg_(config), estimator_(config.estimator)
{
  if (cfg_.water_id == 0)
  {
    pressure_check_ = Check::Unconfigured;
  }
  if (!cfg_.dvl_enabled)
  {
    dvl_check_ = Check::Unconfigured;
  }
}

void EstimationSession::onStatus(bool disarmed, bool known, Time now)
{
  disarmed_ = disarmed;
  status_known_ = known;
  status_received_us_ = now;
}

Check EstimationSession::onImu(const ImuSample &imu, Time now)
{
  ++counts_.imu_packets;
  const bool first = !estimator_.running();
  const Time step = imu.stamp_us - estimator_.stampUs();
  const bool usable =
      imu.stamp_us > 0 && imu.gyro_frd_rad_s.allFinite() && imu.accel_frd_m_s2.allFinite();
  imu_check_ = usable ? estimator_.onImu(imu) : Check::Invalid;
  if (imu_check_ != Check::Ok)
  {
    counts_.last_imu_fault = imu_check_;
    counts_.last_imu_fault_us = now;
  }
  switch (imu_check_)
  {
  case Check::Gap:
    ++counts_.imu_interruptions;
    break;
  case Check::Ok:
  case Check::Clipped:
    if (!first && framesLost(step, imu))
    {
      ++counts_.imu_short_gaps;
    }
    break;
  default: // 这一帧没用上
    ++counts_.imu_rejected;
    return imu_check_;
  }
  imu_received_us_ = now;
  return imu_check_;
}

Check EstimationSession::onPressure(const RawBaro &raw, Time now)
{
  DepthSample depth;
  const Check check =
      depthFromPressure(raw, cfg_.water_id, cfg_.density_kg_m3, cfg_.estimator.gravity_m_s2,
                        cfg_.pressure_variance_m2, depth);
  auto &reading = pressure_[raw.instance];
  reading.last = raw;
  reading.received_us = now;
  reading.check = check;
  ++reading.packets;
  if (raw.device_id != cfg_.water_id)
  {
    return check; // 飞控板上的气压计，只留读数
  }
  pressure_received_us_ = now;
  return pressure_check_ = check == Check::Ok ? estimator_.onDepth(depth) : check;
}

Check EstimationSession::onDvl(Time stamp, bool bottom_lock, const Vec3 &velocity,
                               const Mat3 &covariance)
{
  if (!bottom_lock)
  {
    return dvl_check_ = Check::LostLock;
  }
  const Mat3 &rotation = cfg_.rotation_frd_dvl;
  return dvl_check_ = estimator_.onDvl(
             {stamp, rotation * velocity, rotation * covariance * rotation.transpose()});
}

Estimate EstimationSession::estimate(Time now) const
{
  return estimator_.estimate(imuAlive(now));
}

bool EstimationSession::imuAlive(Time now) const
{
  return now - imu_received_us_ <= cfg_.estimator.imu_gap_us;
}

Check EstimationSession::imuCheck(Time now) const
{
  return imu_received_us_ == 0 || imuAlive(now) ? imu_check_ : Check::Timeout;
}

Check EstimationSession::pressureCheck(Time now) const
{
  const bool silent =
      pressure_received_us_ > 0 && now - pressure_received_us_ > cfg_.estimator.depth_timeout_us;
  return silent ? Check::Timeout : pressure_check_;
}

bool EstimationSession::statusFresh(Time now) const
{
  return status_known_ && now - status_received_us_ <= cfg_.status_timeout_us;
}

bool EstimationSession::locked(Time now) const
{
  return disarmed_ && statusFresh(now);
}
} // namespace rov_auv2
