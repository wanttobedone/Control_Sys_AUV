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
  SessionConfig cfg{};
  auto &e = cfg.estimator;
  e.gravity_m_s2 = root["gravity_m_s2"].as<double>();

  const auto timing = root["timing"];
  e.imu_gap_us = timing["imu_gap_us"].as<Time>();
  e.history_us = timing["history_us"].as<Time>();
  cfg.status_timeout_us = timing["status_timeout_us"].as<Time>();

  const auto initial = root["initial"];
  e.initial_yaw_rad = initial["yaw_rad"].as<double>();
  e.initial_variance = initial["variances"].as<std::array<double, 5>>();

  const auto noise = root["noise"];
  e.noise = {noise["gyro"].as<double>(), noise["accel"].as<double>(),
             noise["gyro_bias"].as<double>(), noise["accel_bias"].as<double>()};

  const auto still = root["gyro_bias"];
  e.still_us = still["still_us"].as<Time>();
  e.still_gyro_rad_s = still["gyro_limit_rad_s"].as<double>();
  e.still_accel_m_s2 = still["accel_tolerance_m_s2"].as<double>();
  e.still_scatter_m_s2 = still["max_scatter_m_s2"].as<double>();
  e.still_rate_rad_s = still["max_rate_rad_s"].as<double>();
  e.learned_bias_variance = still["variance"].as<double>();

  const auto tilt = root["tilt"];
  e.tilt_interval_us = tilt["interval_us"].as<Time>();
  e.tilt_variance_m2_s4 = tilt["variance_m2_s4"].as<double>();
  e.tilt_motion_weight = tilt["motion_weight"].as<double>();

  const auto pressure = root["pressure"];
  cfg.water_id = pressure["water_id"].as<std::uint32_t>();
  cfg.density_kg_m3 = pressure["density_kg_m3"].as<double>();
  cfg.pressure_variance_m2 = pressure["variance_m2"].as<double>();
  e.depth_timeout_us = pressure["timeout_us"].as<Time>();
  e.depth_reset_after = pressure["reset_after"].as<int>();
  e.depth_nis_gate = pressure["nis_gate"].as<double>();
  e.pressure_arm_frd_m = vector3(pressure["arm_frd_m"]);

  const auto dvl = root["dvl"];
  cfg.dvl_enabled = dvl["enabled"].as<bool>();
  const auto rotation = dvl["rotation_frd_sensor"].as<std::array<double, 9>>();
  cfg.rotation_frd_dvl =
      Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(rotation.data());
  e.dvl_arm_frd_m = vector3(dvl["arm_frd_m"]);
  e.dvl_timeout_us = dvl["timeout_us"].as<Time>();
  e.dvl_gyro_variance = dvl["gyro_variance"].as<double>();
  e.dvl_nis_gate = dvl["nis_gate"].as<double>();
  e.zero_speed_variance = dvl["zero_speed_variance"].as<double>();
  e.restart_speed_variance = dvl["restart_speed_variance"].as<double>();
  return cfg;
}
} // namespace rov_auv2
