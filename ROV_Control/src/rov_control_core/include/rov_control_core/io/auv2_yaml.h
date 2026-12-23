#pragma once
#include "rov_control_core/tracking/auv2_allocator.h"
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace rov_control_core
{
// YAML 仅由工具和测试读取。编号必须匹配每一行，禁止静默把换行当作重新接线。
inline Auv2Geometry readAuv2Geometry(const YAML::Node &root)
{
  Auv2Geometry geometry;
  const auto rows = root["thrusters"];
  if (root["frame"].as<std::string>() != "FRD" ||
      root["profile"].as<std::string>() != "offline_geometry" || !rows.IsSequence() ||
      rows.size() != 8)
  {
    throw std::invalid_argument("离线算例需要 FRD 和八行桨表");
  }
  const auto ref = root["reference_frd_m"].as<std::array<double, 3>>();
  const auto scales = root["error_scale"].as<std::array<double, 6>>();
  geometry.reference_frd_m = Eigen::Map<const Eigen::Vector3d>(ref.data());
  geometry.error_scale = Eigen::Map<const BodyWrench>(scales.data());
  for (std::size_t i = 0; i < 8; ++i)
  {
    const auto row = rows[i];
    const auto id = "T" + std::to_string(i + 1);
    if (!row.IsSequence() || row.size() != 9 || row[0].as<std::string>() != id)
    {
      throw std::invalid_argument("桨表列数或编号错误，期望 " + id);
    }
    auto &t = geometry.thrusters[i];
    for (std::size_t j = 0; j < 3; ++j)
    {
      t.position_frd_m(j) = row[j + 1].as<double>();
      t.axis_frd(j) = row[j + 4].as<double>();
    }
    t.min_N = row[7].as<double>();
    t.max_N = row[8].as<double>();
  }
  return geometry;
}
} // namespace rov_control_core
