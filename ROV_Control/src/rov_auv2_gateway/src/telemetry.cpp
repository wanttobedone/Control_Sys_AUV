#include "rov_auv2_gateway/telemetry.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <regex>
#include <stdexcept>

namespace rov_auv2::gateway
{
namespace
{
constexpr TimeUs kLifetimeUs = 250000;
constexpr TimeUs kMaxLeadUs = 2000; // 估计输入允许的最大对时超前量
constexpr double kDegree = 180.0 / 3.14159265358979323846;

Json::Value finiteOrNull(double value)
{
  return std::isfinite(value) ? Json::Value(value) : Json::Value{};
}
} // namespace

Summary::Summary(const std::string &vehicle, const std::string &boot, const std::string &origin)
{
  const std::regex id("[a-zA-Z0-9][a-zA-Z0-9_-]{0,62}");
  if (!std::regex_match(vehicle, id) || !std::regex_match(boot, id) ||
      (origin != "live" && origin != "sim"))
  {
    throw std::invalid_argument("vehicle_id、boot_id 或 origin 不合法");
  }
  identity_["v"] = 1;
  identity_["vehicle_type"] = "auv2";
  identity_["vehicle_id"] = vehicle;
  identity_["boot_id"] = boot;
  identity_["origin"] = origin;
  identity_["capabilities"].append("telemetry");
}

void Summary::invalidate(const std::string &reason)
{
  first_ = true;
  for (auto &sample : samples_)
  {
    sample = Sample{};
    sample.reason = reason;
  }
}

void Summary::updateSample(Index i, TimeUs stamp, bool valid, Json::Value data,
                           const std::string &reason, TimeUs ros_us, TimeUs steady_us)
{
  auto &s = samples_[i];
  // 从真实采样时刻计算初始在途时间。相同源戳绝不续期，失效通知优先于去重。
  const bool stamp_ok =
      ros_us > 0 && stamp > 0 && stamp - ros_us <= kMaxLeadUs && ros_us - stamp < kLifetimeUs;
  if (stamp > 0 && stamp < s.source)
  {
    s = Sample{};
    s.reason = "time_reset";
    return;
  }
  if (stamp > s.source && stamp_ok)
  {
    s.source = stamp;
    s.updated = steady_us;
    s.initial_age = std::max<TimeUs>(0, ros_us - stamp);
    s.valid = valid;
  }
  else if (!valid || !stamp_ok)
  {
    s.valid = false;
  }
  else if (i != Estimator)
  {
    return;
  }
  // 诊断包含独立的飞控状态位，可以在 IMU 未对齐或暂时不更新时改变。
  s.reason = s.valid ? "ok" : (!valid ? reason : "stale_or_clock");
  s.data = std::move(data);
}

void Summary::onEstimate(const Report &r, TimeUs ros_us, TimeUs steady_us)
{
  if (!r.sources_consistent || r.header.frame_id != "auv2_local_frd" || r.header.stamp.sec < 0 ||
      r.header.stamp.nanosec >= 1000000000u)
  {
    invalidate("source_conflict");
    return;
  }
  const TimeUs stamp = TimeUs(r.header.stamp.sec) * 1000000 + r.header.stamp.nanosec / 1000;
  if (!first_ && (r.clock_resets != clocks_ || (stamp > 0 && stamp < samples_[Attitude].source) ||
                  (r.report_us > 0 && r.report_us < samples_[Estimator].source)))
  {
    // 下一条新会话可以从较小的时间戳重新开始，不一直等待旧水位。
    invalidate("estimator_reset");
    return;
  }
  const bool filter_reset = !first_ && r.reset_count != resets_;
  const bool depth_reset = !first_ && depth_resets_ != r.depth_reset_count;
  resets_ = r.reset_count;
  clocks_ = r.clock_resets;
  depth_resets_ = r.depth_reset_count;
  first_ = false;

  Json::Value status;
  status["status_fresh"] = r.status_fresh;
  status["disarmed"] = r.status_fresh ? Json::Value(r.disarmed_fresh) : Json::Value{};
  status["reset_count"] = Json::UInt64(r.reset_count);
  status["imu_degraded"] = r.imu_degraded;
  status["imu_interruptions"] = Json::UInt64(r.imu_interruptions);
  status["last_imu_fault"] = r.last_imu_fault;
  status["last_imu_fault_us"] = Json::Int64(r.last_imu_fault_us);
  status["clock_resets"] = Json::UInt64(r.clock_resets);
  status["stale_imu_packets"] = Json::UInt64(r.stale_imu_packets);
  status["imu_short_gaps"] = Json::UInt64(r.imu_short_gaps);
  status["tilt_motion_skips"] = Json::UInt64(r.tilt_motion_skips);
  status["tilt_degraded"] = r.tilt_degraded;
  status["tilt_weak_updates"] = Json::UInt64(r.tilt_weak_updates);
  status["depth_reset_count"] = r.depth_reset_count;
  status["imu_check"] = r.imu_check;
  status["pressure_check"] = r.pressure_check;
  status["absolute_heading_valid"] = r.absolute_heading_valid;
  status["xy_valid"] = r.xy_valid;
  // 诊断周期与 IMU 源时刻分开。对齐前、IMU 中断时仍能看到飞控上锁状态。
  status["attitude_valid"] = r.attitude_valid;
  updateSample(Estimator, r.report_us, r.report_us > 0, status, "no_report", ros_us, steady_us);
  if (filter_reset)
  {
    // 仅滤波器重置（如 IMU 中断）时保留新鲜的飞控诊断，只作废姿态、深度与水压缓存。
    for (const Index i : std::array<Index, 3>{Attitude, Depth, Pressure})
    {
      samples_[i] = Sample{};
      samples_[i].reason = "estimator_reset";
    }
    return;
  }

  // 机体 FRD 到局部系，按 Z-Y-X 分解。四元数不可信时不用单位四元数冒充水平。
  const auto &q = r.q_local_frd;
  const double n2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  const bool pose_ok = r.attitude_valid && std::isfinite(n2) && std::abs(n2 - 1) < .001;
  Json::Value pose(Json::objectValue);
  if (pose_ok)
  {
    pose["roll_deg"] =
        kDegree * std::atan2(2 * (q.w * q.x + q.y * q.z), n2 - 2 * (q.x * q.x + q.y * q.y));
    pose["pitch_deg"] = kDegree * std::asin(std::clamp(2 * (q.w * q.y - q.z * q.x) / n2, -1., 1.));
    pose["yaw_deg"] = r.absolute_heading_valid
                          ? finiteOrNull(kDegree * std::atan2(2 * (q.w * q.z + q.x * q.y),
                                                              n2 - 2 * (q.y * q.y + q.z * q.z)))
                          : Json::Value{};
  }
  updateSample(Attitude, stamp, pose_ok, pose, "attitude_invalid", ros_us, steady_us);

  Json::Value depth;
  depth["depth_m"] = finiteOrNull(r.depth_m);
  depth["vertical_speed_m_s"] = finiteOrNull(r.vertical_speed_m_s);
  if (depth_reset)
  {
    samples_[Depth] = Sample{};
    samples_[Depth].reason = "depth_reset";
  }
  else
  {
    const auto time = r.last_depth_us <= std::uint64_t(std::numeric_limits<TimeUs>::max())
                          ? static_cast<TimeUs>(r.last_depth_us)
                          : 0;
    updateSample(Depth, time, r.depth_valid && std::isfinite(r.depth_m), depth, "depth_invalid",
                 ros_us, steady_us);
  }

  // 以明确设备号选水压，禁止按“第 1 个实例”兜底。空气源切换和设备冲突均要撤值。
  const rov_auv2_estimation::msg::PressureSource *water = nullptr;
  for (const auto &p : r.pressure_sources)
  {
    if (p.packets && r.water_device_id && p.device_id == r.water_device_id)
    {
      if (water)
      {
        water = nullptr;
        break;
      }
      water = &p;
    }
  }
  Json::Value baro;
  baro["device_id"] = r.water_device_id;
  baro["surface_pa"] = finiteOrNull(r.surface_pa);
  baro["air_device_id"] = r.air_device_id;
  if (water)
  {
    baro["pressure_pa"] = finiteOrNull(water->pressure_pa);
    baro["error_count"] = water->error_count;
    baro["temperature_c"] = finiteOrNull(water->temperature_c);
  }
  const bool water_ok = water && water->check == "ok" && r.air_selection_valid &&
                        r.air_device_id != 0 && r.air_device_id != r.water_device_id &&
                        (!water->external_known || water->is_external) && !water->counter_reset &&
                        water->error_increase == 0 && std::isfinite(water->pressure_pa) &&
                        water->pressure_pa > 0 && std::isfinite(r.surface_pa) && r.surface_pa > 0;
  updateSample(Pressure, water ? water->sample_us : 0, water_ok, baro, "water_source_invalid",
               ros_us, steady_us);
}

std::string Summary::buildTelemetry(TimeUs now)
{
  auto root = identity_;
  root["seq"] = Json::UInt64(++sequence_);
  const std::array<const char *, 4> names{"auv_estimator", "auv_attitude", "auv_depth",
                                          "auv_pressure"};
  for (std::size_t i = 0; i < names.size(); ++i)
  {
    const auto &s = samples_[i];
    auto &out = root["samples"][names[i]];
    const auto age =
        (s.source > 0 && now >= s.updated) ? now - s.updated + s.initial_age : kLifetimeUs;
    const bool fresh = age >= 0 && age < kLifetimeUs;
    out["sample_us"] = Json::Int64(s.source);
    out["age_ms"] = Json::Int64(std::clamp<TimeUs>(age / 1000, 0, 4294967295LL));
    out["ttl_ms"] = int(kLifetimeUs / 1000);
    out["valid"] = s.valid && fresh;
    out["reason"] = s.valid && !fresh ? "stale" : s.reason;
    auto &data = out["data"];
    data = s.data;
    if (!s.valid || !fresh)
    {
      if (i == Estimator)
      {
        data["status_fresh"] = false;
        data["disarmed"] = Json::Value{};
        data["attitude_valid"] = false;
        data["absolute_heading_valid"] = false;
        data["xy_valid"] = false;
      }
      if (i == Attitude)
      {
        data["roll_deg"] = data["pitch_deg"] = data["yaw_deg"] = Json::Value{};
      }
      if (i == Depth)
      {
        data["depth_m"] = data["vertical_speed_m_s"] = Json::Value{};
      }
      if (i == Pressure)
      {
        data["pressure_pa"] = data["temperature_c"] = Json::Value{};
      }
    }
  }
  // 姿态样本失效或超龄时，同帧诊断不能继续宣称姿态、绝对航向或水平定位有效。
  if (!root["samples"]["auv_attitude"]["valid"].asBool())
  {
    auto &status = root["samples"]["auv_estimator"]["data"];
    status["attitude_valid"] = false;
    status["absolute_heading_valid"] = false;
    status["xy_valid"] = false;
  }
  Json::StreamWriterBuilder writer;
  writer["indentation"] = "";
  return Json::writeString(writer, root) + "\n";
}
} // namespace rov_auv2::gateway
