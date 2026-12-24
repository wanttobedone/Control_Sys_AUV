#include "rov_auv2_estimation/px4_sample_adapter.h"

#include <Eigen/Cholesky>
#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace rov_auv2
{
namespace
{
// 留出加减相对时差的余量。此范围大于 ROS 2 用有符号纳秒表示的所有正时间。
bool usable(Time t)
{
  return t > 0 && t < std::numeric_limits<Time>::max() / 4;
}

bool fresh(Time t, Time now, Time timeout, Time lead)
{
  return usable(t) && usable(now) && now - t <= timeout && t - now <= lead;
}

// 两倍的中点时刻，避免奇数微秒积分周期舍入到不同边界。
Time center2(Time end_us, Time span_us)
{
  return 2 * end_us - span_us;
}
} // namespace

const char *reason(Check value)
{
  switch (value)
  {
  case Check::Ok:
    return "ok";
  case Check::Waiting:
    return "waiting";
  case Check::Stale:
    return "stale_or_clock";
  case Check::Invalid:
    return "invalid";
  case Check::Late:
    return "late_or_duplicate";
  case Check::Clipped:
    return "clipped";
  case Check::Gap:
    return "integration_gap";
  case Check::ImuTimeout:
    return "imu_timeout";
  case Check::Recalibrated:
    return "calibration_changed";
  case Check::Unconfigured:
    return "unconfigured";
  case Check::OtherDevice:
    return "other_device";
  case Check::SourceConflict:
    return "source_conflict";
  case Check::AirSelection:
    return "air_source";
  case Check::ErrorIncrease:
    return "bus_error";
  case Check::CounterReset:
    return "counter_reset";
  case Check::Unstable:
    return "unstable_alignment";
  case Check::LostLock:
    return "bottom_lock_lost";
  }
  return "unknown";
}

Px4SampleAdapter::Px4SampleAdapter(const AdapterConfig &config) : cfg_(config)
{
  if (!cfg_.air_id || cfg_.air_id == cfg_.water_id)
  {
    throw std::invalid_argument("air_id 必须非零且不同于 water_id");
  }
  if (!std::isfinite(cfg_.density_kg_m3) || cfg_.density_kg_m3 <= 0 ||
      !std::isfinite(cfg_.gravity_m_s2) || cfg_.gravity_m_s2 <= 0 ||
      !std::isfinite(cfg_.density_kg_m3 * cfg_.gravity_m_s2) ||
      cfg_.density_kg_m3 * cfg_.gravity_m_s2 <= 0)
  {
    throw std::invalid_argument("水密度与重力加速度及其乘积必须为有限正数");
  }
  if (cfg_.max_age_us <= 0 || cfg_.max_air_age_us <= 0 || cfg_.max_sample_delay_us <= 0 ||
      cfg_.max_clock_lead_us < 0 || cfg_.max_imu_interval_us <= 0 ||
      cfg_.max_imu_interval_us > 1000000 || cfg_.gyro_coverage_tolerance_us < 0 ||
      cfg_.accel_coverage_tolerance_us < 0)
  {
    throw std::invalid_argument("采样时效、积分时长和覆盖容差不合法");
  }
  // 正常覆盖带与缺一个周期的判定带必须分开。先比较上界，避免对异常大值做乘法。
  const Time period = cfg_.imu_short_gap_period_us;
  const Time tolerance = cfg_.gyro_coverage_tolerance_us;
  if (period < 0 ||
      (period > 0 && (period > cfg_.max_imu_interval_us / 2 || tolerance >= period ||
                      2 * tolerance >= period || cfg_.accel_coverage_tolerance_us >= period)))
  {
    throw std::invalid_argument("imu_short_gap_period_us=" + std::to_string(period) +
                                " 与最大间隔或陀螺、加计覆盖容差不相容");
  }
}

void Px4SampleAdapter::clearImu()
{
  previous_.reset();
  pending_.clear();
  accel_.clear();
}

// 返回 0 表示实测积分已覆盖，正数为候选缺口长度（μs），空值要求中断。
// 例如相邻源时刻差 9 ms，若陀螺已积分 9 ms 就完整，若只积了 4.5 ms 才有缺口。
std::optional<Time> Px4SampleAdapter::classifyCoverage(const RawImu &last,
                                                       const RawImu &current) const
{
  const Time gyro_step = current.stamp_us - last.stamp_us;
  const Time accel_end = current.stamp_us + current.accel_relative_us;
  const Time last_accel_end = last.stamp_us + last.accel_relative_us;
  const Time accel_step = accel_end - last_accel_end;
  if (gyro_step <= 0 || gyro_step > cfg_.max_imu_interval_us || accel_step <= 0 ||
      accel_step > cfg_.max_imu_interval_us ||
      center2(accel_end, current.accel_dt_us) <= center2(last_accel_end, last.accel_dt_us) ||
      center2(current.stamp_us, current.gyro_dt_us) <= center2(last.stamp_us, last.gyro_dt_us))
  {
    return std::nullopt;
  }

  const Time gyro_gap = gyro_step - current.gyro_dt_us;
  const Time accel_gap = accel_step - current.accel_dt_us;
  const Time tolerance = cfg_.gyro_coverage_tolerance_us;
  if (std::abs(gyro_gap) <= tolerance && std::abs(accel_gap) <= cfg_.accel_coverage_tolerance_us)
  {
    return 0;
  }

  // 单帧缺失只产生正残差。前后必须都是本艇的短积分，加计也应缺同一段。
  // 不放宽普通帧容差，以免把负向重叠、单传感器异常或多个短周期算成一帧。
  const Time period = cfg_.imu_short_gap_period_us;
  if (period == 0 || std::abs(gyro_gap - period) > tolerance ||
      std::abs(Time(last.gyro_dt_us) - period) > tolerance ||
      std::abs(Time(current.gyro_dt_us) - period) > tolerance ||
      accel_gap <= cfg_.accel_coverage_tolerance_us ||
      std::abs(accel_gap - gyro_gap) > cfg_.accel_coverage_tolerance_us)
  {
    return std::nullopt;
  }
  return gyro_gap;
}

ImuBatch Px4SampleAdapter::decodeImu(const RawImu &r, Time received_us, bool allow_short_gap)
{
  ImuBatch out;
  auto reject = [&](Check why)
  {
    out.check = why;
    out.discontinuity = true;
    out.missing_us = 0;
    clearImu();
    return out;
  };
  if (!usable(r.stamp_us) || r.accel_relative_us == std::numeric_limits<std::int32_t>::max() ||
      !r.gyro_dt_us || !r.accel_dt_us || r.gyro_dt_us > cfg_.max_imu_interval_us ||
      r.accel_dt_us > cfg_.max_imu_interval_us ||
      std::abs(Time(r.accel_relative_us)) > cfg_.max_imu_interval_us ||
      !r.gyro_frd_rad_s.allFinite() || !r.accel_frd_m_s2.allFinite())
  {
    return reject(Check::Invalid);
  }
  // 单个近邻乱序包只丢弃。源钟大幅回退时不能让旧积分窗口一直挡住新段。
  if (previous_ && r.stamp_us <= previous_->stamp_us)
  {
    if (previous_->stamp_us - r.stamp_us > cfg_.max_age_us)
    {
      return reject(Check::Stale);
    }
    out.check = Check::Late;
    return out;
  }
  const Time accel_us = r.stamp_us + r.accel_relative_us;
  if (!fresh(r.stamp_us, received_us, cfg_.max_age_us, cfg_.max_clock_lead_us) ||
      !fresh(accel_us, received_us, cfg_.max_age_us, cfg_.max_clock_lead_us))
  {
    return reject(Check::Stale);
  }
  if (r.gyro_clip || r.accel_clip)
  {
    return reject(Check::Clipped);
  }
  if (previous_)
  {
    const auto &last = *previous_;
    if (last.accel_calibration != r.accel_calibration ||
        last.gyro_calibration != r.gyro_calibration)
    {
      return reject(Check::Recalibrated);
    }
    const auto missing = classifyCoverage(last, r);
    if (!missing || (*missing > 0 && !allow_short_gap))
    {
      return reject(Check::Gap);
    }
    // 不改时间戳和实测积分长度。ESKF 只在得到真实样本后按相邻源时刻差推进。
    out.missing_us = *missing;
  }

  previous_ = r;
  pending_.push_back(r);
  accel_.push_back({accel_us, r.accel_dt_us, r.accel_frd_m_s2});
  // 区间均值视为区间中点的测量。台架低动态近似，不能修正高频圆锥/划桨误差。
  // 等加计右端点，不外推，启动时缺少左端点的陀螺样本直接舍弃。
  while (!pending_.empty())
  {
    const auto &g = pending_.front();
    const Time mid = center2(g.stamp_us, g.gyro_dt_us);
    while (accel_.size() >= 2 && center2(accel_[1].end_us, accel_[1].span_us) <= mid)
    {
      accel_.pop_front();
    }
    const auto &left = accel_.front();
    const Time t0 = center2(left.end_us, left.span_us);
    if (mid < t0)
    {
      pending_.pop_front();
      continue;
    }
    if (mid > t0 && accel_.size() == 1)
    {
      break;
    }
    const auto &right = mid == t0 ? left : accel_[1];
    const Time t1 = center2(right.end_us, right.span_us);
    const double weight = t1 == t0 ? 0.0 : double(mid - t0) / double(t1 - t0);
    ImuSample s;
    s.stamp_us = g.stamp_us;
    s.gyro_dt_us = g.gyro_dt_us;
    s.gyro_frd_rad_s = g.gyro_frd_rad_s;
    s.accel_frd_m_s2 = (1.0 - weight) * left.value + weight * right.value;
    s.accel_left_us = left.end_us;
    s.accel_right_us = right.end_us;
    s.accel_left_dt_us = left.span_us;
    s.accel_right_dt_us = right.span_us;
    out.samples.push_back(s);
    pending_.pop_front();
  }
  if (pending_.size() > 32 || accel_.size() > 32)
  {
    out.samples.clear();
    return reject(Check::Gap);
  }
  out.check = out.samples.empty() ? Check::Waiting : Check::Ok;
  return out;
}

Check Px4SampleAdapter::observeAir(std::uint32_t id, Time sample_us, Time received_us)
{
  if (!fresh(sample_us, received_us, cfg_.max_air_age_us, cfg_.max_clock_lead_us))
  {
    return Check::Stale;
  }
  if (sample_us <= air_stamp_us_)
  {
    return Check::Late;
  }
  // 空气选源超时后先清理水压样本历史，恢复时仍须重新核对外置源。
  if (air_stamp_us_ && !airValid(received_us))
  {
    resetPressure();
  }
  air_source_ = id;
  air_stamp_us_ = sample_us;
  if (id != cfg_.air_id)
  {
    resetPressure();
    return Check::AirSelection;
  }
  return Check::Ok;
}

bool Px4SampleAdapter::airValid(Time now_us) const
{
  return air_source_ == cfg_.air_id &&
         fresh(air_stamp_us_, now_us, cfg_.max_air_age_us, cfg_.max_clock_lead_us);
}

void Px4SampleAdapter::resetPressure()
{
  // 总线或选源恢复后仍要拒绝先前在途的旧帧。同一会话的外压源时刻只前进。
  // 真正的时钟重置由 EstimationSession::clearHistory() 重建适配器。
  water_instance_ = -1;
  errors_ = 0;
}

std::optional<DepthSample> Px4SampleAdapter::depthAtSample(const RawBaro &raw,
                                                           double variance_m2) const
{
  // 只允许刚通过 decodePressure 检查的同源同刻样本参与换算。
  if (raw.device_id != cfg_.water_id || raw.instance != water_instance_ ||
      raw.sample_us != water_stamp_us_ ||
      !std::isfinite(variance_m2) || variance_m2 <= 0 || !std::isfinite(raw.pressure_pa))
  {
    return std::nullopt;
  }
  // p 和 P0 都是 Pa。压力差除以 ρg（Pa/m），得到感压面向下为正的深度。
  // 天气造成的气压偏置要保留符号，禁止把负值截零或以首帧为水面。
  const double depth = (raw.pressure_pa - surfacePa()) / (cfg_.density_kg_m3 * cfg_.gravity_m_s2);
  if (!std::isfinite(depth))
  {
    return std::nullopt;
  }
  return DepthSample{raw.sample_us, depth, variance_m2};
}

BaroResult Px4SampleAdapter::decodePressure(const RawBaro &r, Time now, double variance_m2)
{
  if (!cfg_.water_id)
  {
    return {Check::Unconfigured, {}, true};
  }
  if (r.device_id != cfg_.water_id)
  {
    // 同一实例换了设备时撤销本次读数。另一个实例的正常气压消息不干扰外压。
    if (water_instance_ >= 0 && r.instance == water_instance_)
    {
      resetPressure();
      return {Check::SourceConflict, {}, true};
    }
    return {Check::OtherDevice, {}, false};
  }
  if (!airValid(now))
  {
    resetPressure();
    return {Check::AirSelection, {}, true};
  }
  if (r.instance < 0 || r.instance > 1 || (r.is_external && !*r.is_external) ||
      (water_instance_ >= 0 && r.instance != water_instance_))
  {
    resetPressure();
    return {Check::SourceConflict, {}, true};
  }
  if (!fresh(r.sample_us, now, cfg_.max_age_us, cfg_.max_clock_lead_us) ||
      !fresh(r.stamp_us, now, cfg_.max_age_us, cfg_.max_clock_lead_us) ||
      r.sample_us > r.stamp_us || r.stamp_us - r.sample_us > cfg_.max_sample_delay_us)
  {
    return {Check::Stale, {}, true};
  }
  if (r.sample_us <= water_stamp_us_)
  {
    return {Check::Late, {}, false};
  }
  // 保留绝压数量级检查，拒绝旧艇曾出现的 9.94 kPa 等错误倍率。
  // 上界按本艇商品图 30 bar 绝压设置，不能把水面初筛的 120 kPa 当作潜深上限。
  if (!std::isfinite(r.pressure_pa) || r.pressure_pa < 70000.0 || r.pressure_pa > 3000000.0 ||
      !std::isfinite(r.temperature_c) ||
      !std::isfinite(variance_m2) || variance_m2 <= 0)
  {
    return {Check::Invalid, {}, true};
  }

  if (water_instance_ >= 0 && r.error_count < errors_)
  {
    resetPressure();
    return {Check::CounterReset, {}, true};
  }
  const bool increased = water_instance_ >= 0 && r.error_count > errors_;
  errors_ = r.error_count;
  water_stamp_us_ = r.sample_us;
  water_instance_ = r.instance;
  if (increased)
  {
    return {Check::ErrorIncrease, {}, true};
  }
  const auto measurement = depthAtSample(r, variance_m2);
  return {measurement ? Check::Ok : Check::Invalid, measurement, !measurement};
}

Check Px4SampleAdapter::decodeDvl(Time stamp, Time now, bool locked, const Vec3 &velocity,
                                  const Mat3 &cov, const Mat3 &rotation, DvlSample &out) const
{
  out = DvlSample{};
  if (!fresh(stamp, now, cfg_.max_age_us, cfg_.max_clock_lead_us))
  {
    return Check::Stale;
  }
  out.stamp_us = stamp;
  if (!locked)
  {
    return Check::LostLock;
  }
  if (!velocity.allFinite() || !cov.allFinite() || !rotation.allFinite() ||
      !cov.isApprox(cov.transpose(), 1e-9) || Eigen::LLT<Mat3>(cov).info() != Eigen::Success ||
      !(rotation.transpose() * rotation).isApprox(Mat3::Identity(), 1e-8) ||
      std::abs(rotation.determinant() - 1.0) > 1e-8)
  {
    return Check::Invalid;
  }
  out.bottom_lock = true;
  out.velocity_frd_m_s = rotation * velocity;
  out.covariance_frd = rotation * cov * rotation.transpose();
  return Check::Ok;
}
} // namespace rov_auv2
