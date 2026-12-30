#include "rov_auv2_gateway/telemetry.h"

#include <algorithm>
#include <cmath>
#include <regex>
#include <stdexcept>

namespace rov_auv2::gateway
{
namespace
{
using Water = rov_auv2_estimation::msg::PressureSource;

constexpr int kLifetimeMs = 250; // 与地面站 auv2_link.py 的 TOPICS 一致，要改得两边一起改
constexpr double kDegree = 180.0 / 3.14159265358979323846;

// 以下四个函数各填一组的 data。valid 为 false 时测量值写 null，不留旧数。

Json::Value estimatorData(const Report &r, bool valid)
{
  const bool status = valid && r.status_fresh; // 不知道飞控是否上锁时，disarmed 为 null
  Json::Value out;
  out["status_fresh"] = status;
  out["disarmed"] = status ? Json::Value(r.disarmed_fresh) : Json::Value{};
  out["absolute_heading_valid"] = valid && r.absolute_heading_valid;
  out["xy_valid"] = valid && r.xy_valid;
  out["imu_check"] = r.imu_check;
  out["pressure_check"] = r.pressure_check;
  out["imu_short_gaps"] = Json::UInt64(r.imu_short_gaps);
  out["imu_interruptions"] = Json::UInt64(r.imu_interruptions);
  out["last_imu_fault"] = r.last_imu_fault;
  out["last_imu_fault_us"] = Json::Int64(r.last_imu_fault_us);
  out["reset_count"] = Json::UInt64(r.reset_count);
  out["depth_reset_count"] = r.depth_reset_count;
  return out;
}

// 机体 FRD 到局部系的四元数，按 Z-Y-X 分解成度。没有绝对航向时 yaw_deg 为 null。
Json::Value attitudeData(const Report &r, bool valid)
{
  Json::Value out;
  out["roll_deg"] = out["pitch_deg"] = out["yaw_deg"] = Json::Value{};
  if (!valid)
  {
    return out;
  }
  const auto &q = r.q_local_frd;
  out["roll_deg"] =
      kDegree * std::atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y));
  out["pitch_deg"] = kDegree * std::asin(std::clamp(2 * (q.w * q.y - q.z * q.x), -1.0, 1.0));
  if (r.absolute_heading_valid)
  {
    out["yaw_deg"] =
        kDegree * std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
  }
  return out;
}

Json::Value depthData(const Report &r, bool valid)
{
  Json::Value out;
  out["depth_m"] = valid ? Json::Value(r.depth_m) : Json::Value{};
  out["vertical_speed_m_s"] = valid ? Json::Value(r.vertical_speed_m_s) : Json::Value{};
  return out;
}

// 设备号、参考气压和错误计数在无效时也保留，查线用得上。
Json::Value pressureData(const Report &r, const Water *water, bool valid)
{
  Json::Value out;
  out["device_id"] = r.water_device_id;
  out["surface_pa"] = r.surface_pa;
  out["error_count"] = water ? Json::Value(water->error_count) : Json::Value{};
  out["pressure_pa"] = valid ? Json::Value(water->pressure_pa) : Json::Value{};
  out["temperature_c"] = valid && std::isfinite(water->temperature_c)
                             ? Json::Value(water->temperature_c)
                             : Json::Value{};
  return out;
}

// 按设备号找外置水压计，与它占哪个话题无关。没有配置或还没收到时返回空指针。
const Water *findWater(const Report &r)
{
  for (const auto &source : r.pressure_sources)
  {
    if (r.water_device_id != 0 && source.device_id == r.water_device_id)
    {
      return &source;
    }
  }
  return nullptr;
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

void Summary::onEstimate(const Report &report, TimeUs now_us)
{
  last_ = report;
  received_us_ = now_us;
}

std::string Summary::buildTelemetry(TimeUs now_us)
{
  const Report &r = last_;
  const TimeUs age_ms = received_us_ == 0 ? kLifetimeMs : (now_us - received_us_) / 1000;
  const bool alive = age_ms < kLifetimeMs;

  Json::Value root = identity_;
  root["seq"] = Json::UInt64(++sequence_);
  // sample_us 是这组数据真实的采样时刻。地面站看它有没有变，判断是新数据还是重发。
  // why 是报告正常、但这一组无效时的原因。
  const auto add = [&](const char *name, TimeUs sample_us, bool valid, const std::string &why,
                       const Json::Value &data)
  {
    auto &out = root["samples"][name];
    out["sample_us"] = Json::Int64(sample_us);
    out["age_ms"] = Json::Int64(age_ms);
    out["ttl_ms"] = kLifetimeMs;
    out["valid"] = valid;
    out["reason"] = valid ? "ok" : (received_us_ == 0 ? "waiting" : (alive ? why : "stale"));
    out["data"] = data;
  };

  // 姿态和深度都对应最近一帧 IMU 的时刻。
  const TimeUs stamp_us = TimeUs(r.header.stamp.sec) * 1000000 + r.header.stamp.nanosec / 1000;
  const bool attitude = alive && r.attitude_valid;
  const bool depth = alive && r.depth_valid;
  add("auv_estimator", r.report_us, alive, "", estimatorData(r, alive));
  add("auv_attitude", stamp_us, attitude, r.imu_check, attitudeData(r, attitude));
  // 姿态无效时深度跟着无效，写 IMU 的原因。水压正常而深度无效，是在等下一次水压。
  const std::string depth_why = !r.attitude_valid          ? r.imu_check
                                : r.pressure_check == "ok" ? "waiting"
                                                           : r.pressure_check;
  add("auv_depth", stamp_us, depth, depth_why, depthData(r, depth));

  const Water *water = findWater(r);
  const bool pressure =
      alive && water != nullptr && water->check == "ok" && r.pressure_check != "timeout";
  add("auv_pressure", water ? water->sample_us : 0, pressure, r.pressure_check,
      pressureData(r, water, pressure));

  Json::StreamWriterBuilder writer;
  writer["indentation"] = "";
  return Json::writeString(writer, root) + "\n";
}
} // namespace rov_auv2::gateway
