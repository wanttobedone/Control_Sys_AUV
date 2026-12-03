/**
 * 示例和ROS配置入口共用的模型YAML读取。读文件由调用方完成，本头只转换字段。
 * 消费者显式链接yaml-cpp；纯数学库不调用这些函数，不依赖ROS或文件系统。
 */
#pragma once
#include "rov_control_core/prediction/hippo_dynamics.h"
#include <charconv>
#include <cmath>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace rov_control_core
{
// YAML 的有符号转换可能把负整数变成极大无符号数；这里逐字符限定为十进制正整数。
inline std::size_t readCount(const YAML::Node &node, const std::string &name)
{
  const std::string text = node.as<std::string>();
  std::size_t value = 0;
  const auto parsed = std::from_chars(text.data(), text.data() + text.size(), value);
  if (parsed.ec != std::errc() || parsed.ptr != text.data() + text.size() || value == 0)
  {
    throw std::invalid_argument(name + "必须为可表示的正整数");
  }
  return value;
}

inline double readScalar(const YAML::Node &node, const std::string &name)
{
  const double value = node.as<double>();
  if (!std::isfinite(value))
  {
    throw std::invalid_argument(name + "必须为有限数");
  }
  return value;
}

inline Eigen::Vector3d readVector3(const YAML::Node &node, const std::string &name)
{
  if (!node.IsSequence() || node.size() != 3)
  {
    throw std::invalid_argument(name + "必须恰好有3个分量");
  }
  Eigen::Vector3d value;
  for (std::size_t i = 0; i < 3; ++i)
  {
    value[static_cast<Eigen::Index>(i)] = readScalar(node[i], name);
  }
  return value;
}

inline HippoModelParams readModelParams(const YAML::Node &model)
{
  HippoModelParams p;
  p.mass_kg = readScalar(model["mass_kg"], "mass_kg");
  const auto inertia = model["inertia_B_kgm2"];
  if (!inertia.IsSequence() || inertia.size() != 3)
  {
    throw std::invalid_argument("inertia_B_kgm2必须是3×3行矩阵");
  }
  for (std::size_t i = 0; i < 3; ++i)
  {
    p.inertia_B_kgm2.row(static_cast<Eigen::Index>(i)) =
        readVector3(inertia[i], "inertia_B_kgm2行").transpose();
  }
  p.linear_damping_Ns_per_m = readVector3(model["linear_damping_Ns_per_m"], "平移阻尼");
  p.angular_damping_Nms_per_rad = readVector3(model["angular_damping_Nms_per_rad"], "转动阻尼");
  p.added_mass_linear_kg = readVector3(model["added_mass_linear_kg"], "added_mass_linear");
  p.added_mass_angular_kgm2 = readVector3(model["added_mass_angular_kgm2"], "added_mass_angular");
  p.gravity_mps2 = readScalar(model["gravity_mps2"], "gravity_mps2");
  p.buoyancy_force_N = readScalar(model["buoyancy_force_N"], "buoyancy_force_N");
  p.buoyancy_center_B_m = readVector3(model["buoyancy_center_B_m"], "浮心位置");
  p.full_submergence_z_W_m = readScalar(model["full_submergence_z_W_m"], "完全浸没上界");
  return p;
}
} // namespace rov_control_core
