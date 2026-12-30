#include "rov_auv2_estimation/px4_sample_adapter.h"

namespace rov_auv2
{
const char *reason(Check value)
{
  switch (value)
  {
  case Check::Ok:
    return "ok";
  case Check::Waiting:
    return "waiting";
  case Check::Timeout:
    return "timeout";
  case Check::Invalid:
    return "invalid";
  case Check::Late:
    return "late_or_duplicate";
  case Check::Clipped:
    return "clipped";
  case Check::Gap:
    return "gap";
  case Check::Unconfigured:
    return "unconfigured";
  case Check::OtherDevice:
    return "other_device";
  case Check::LostLock:
    return "bottom_lock_lost";
  }
  return "unknown";
}

Check depthFromPressure(const RawBaro &raw, std::uint32_t water_id, double density_kg_m3,
                        double gravity_m_s2, double variance_m2, DepthSample &out)
{
  if (water_id == 0)
  {
    return Check::Unconfigured;
  }
  if (raw.device_id != water_id)
  {
    return Check::OtherDevice;
  }
  // 上界是 MS5837-30BA 的量程 30 bar。下界低于任何天气的海平面气压，
  // 用来挡住倍率读错的值，四桨艇上出现过 9.94 kPa。写成“不在范围内”，NaN 也会被挡住。
  if (!(raw.pressure_pa >= 70000.0 && raw.pressure_pa <= 3000000.0))
  {
    return Check::Invalid;
  }
  out.stamp_us = raw.sample_us;
  out.depth_m = (raw.pressure_pa - kSurfacePa) / (density_kg_m3 * gravity_m_s2);
  out.variance_m2 = variance_m2;
  return Check::Ok;
}
} // namespace rov_auv2
