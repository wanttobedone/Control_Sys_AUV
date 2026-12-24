#include "rov_auv2_estimation/config.h"

#include <yaml-cpp/yaml.h>

namespace rov_auv2
{
namespace
{
Vec3 vector3(const YAML::Node &node)
{
  const auto values = node.as<std::array<double, 3>>();
  return Vec3(values[0], values[1], values[2]);
}
} // namespace

SessionConfig loadConfig(const std::string &file)
{
  const auto root = YAML::LoadFile(file);
  if (root["frame"].as<std::string>() != "FRD" ||
      root["clock"].as<std::string>() != "synchronized_us")
  {
    throw std::invalid_argument("只接受 FRD 与已同步的微秒源时钟");
  }
  SessionConfig cfg;
  auto &a = cfg.adapter;
  auto &e = cfg.estimator;
  const auto time = root["timing"];
  const auto p = root["pressure"];
  const auto d = root["dvl"];
  const auto init = root["alignment"];
  const auto noise = root["noise"];
  const auto tilt = root["tilt"];
  a.gravity_m_s2 = e.gravity_m_s2 = root["gravity_m_s2"].as<double>();
  cfg.status_timeout_us = time["status_timeout_us"].as<Time>();
  a.max_age_us = e.imu_timeout_us = time["max_age_us"].as<Time>();
  a.max_clock_lead_us = time["max_clock_lead_us"].as<Time>();
  a.max_imu_interval_us = e.max_step_us = time["max_imu_interval_us"].as<Time>();
  a.gyro_coverage_tolerance_us = time["gyro_coverage_tolerance_us"].as<Time>();
  a.accel_coverage_tolerance_us = time["accel_coverage_tolerance_us"].as<Time>();
  // 旧的单次试验 YAML 没有这两项，回放时继续严格拒绝缺帧。
  // 只对缺少字段使用默认值，显式写错类型必须在启动时报错。
  a.imu_short_gap_period_us =
      time["imu_short_gap_period_us"] ? time["imu_short_gap_period_us"].as<Time>() : 0;
  if (time["imu_gap_recovery_us"])
  {
    cfg.imu_gap_recovery_us = time["imu_gap_recovery_us"].as<Time>();
  }
  e.history_us = time["history_us"].as<Time>();
  e.alignment_samples = init["samples"].as<int>();
  e.alignment_duration_us = init["min_duration_us"].as<Time>();
  e.alignment_gyro_limit_rad_s = init["gyro_limit_rad_s"].as<double>();
  e.alignment_accel_tolerance_m_s2 = init["accel_tolerance_m_s2"].as<double>();
  e.alignment_accel_scatter_m_s2 = init["max_scatter_m_s2"].as<double>();
  e.initial_yaw_rad = init["relative_yaw_rad"].as<double>();
  e.initial_variance = init["variances"].as<std::array<double, 5>>();
  e.noise = {noise["gyro"].as<double>(), noise["accel"].as<double>(),
             noise["gyro_bias"].as<double>(), noise["accel_bias"].as<double>()};

  a.water_id = p["water_id"].as<std::uint32_t>();
  a.air_id = p["air_id"].as<std::uint32_t>();
  a.density_kg_m3 = p["density_kg_m3"].as<double>();
  a.max_air_age_us = p["max_air_age_us"].as<Time>();
  a.max_sample_delay_us = p["max_sample_delay_us"].as<Time>();
  cfg.pressure_variance_m2 = p["variance_m2"].as<double>();
  e.depth_nis_gate = p["nis_gate"].as<double>();
  e.pressure_arm_frd_m = vector3(p["arm_frd_m"]);
  e.depth_timeout_us = p["timeout_us"].as<Time>();
  // 保留旧录包配置的行为。只有新版 YAML 显式声明后才参与两项更新。
  e.depth_recovery_us = p["recovery_us"] ? p["recovery_us"].as<Time>() : 0;
  // 第一版按时长恢复的配置没有这两个字段，也要检查相邻压力是否相容。
  if (p["recovery_margin_m"])
  {
    e.recovery_margin_m = p["recovery_margin_m"].as<double>();
  }
  if (p["recovery_speed_m_s"])
  {
    e.recovery_speed_m_s = p["recovery_speed_m_s"].as<double>();
  }
  e.tilt_enabled = false;
  if (tilt)
  {
    e.tilt_enabled = tilt["enabled"].as<bool>();
    e.tilt_still_us = tilt["still_us"].as<Time>();
    e.tilt_interval_us = tilt["interval_us"].as<Time>();
    if (tilt["conflict_us"])
    {
      e.tilt_conflict_us = tilt["conflict_us"].as<Time>();
    }
    e.tilt_gyro_limit_rad_s = tilt["gyro_limit_rad_s"].as<double>();
    e.tilt_accel_tolerance_m_s2 = tilt["accel_tolerance_m_s2"].as<double>();
    if (tilt["transverse_limit_m_s2"])
    {
      e.tilt_transverse_limit_m_s2 = tilt["transverse_limit_m_s2"].as<double>();
    }
    e.tilt_variance_m2_s4 = tilt["variance_m2_s4"].as<double>();
    e.tilt_nis_gate = tilt["nis_gate"].as<double>();
  }
  cfg.dvl_enabled = d["enabled"].as<bool>();
  e.dvl_arm_frd_m = vector3(d["arm_frd_m"]);
  e.dvl_nis_gate = d["nis_gate"].as<double>();
  e.dvl_lock_samples = d["lock_samples"].as<int>();
  e.gyro_variance = d["gyro_variance"].as<double>();
  e.dvl_timeout_us = d["timeout_us"].as<Time>();
  const auto rotation = d["rotation_frd_sensor"].as<std::array<double, 9>>();
  cfg.rotation_frd_dvl =
      Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(rotation.data());
  return cfg;
}
} // namespace rov_auv2
