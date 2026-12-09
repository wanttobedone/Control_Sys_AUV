/** 配置入口：ROS参数 → 有单位的数学/执行配置。核心权重与原数值例子逐项对应。 */
#include "rov_control_core/io/model_yaml.h"
#include "rov_control_core/planning/workspace_bounds.h"
#include "rov_control_ros/nmpc_node.h"
#include <cmath>

namespace rov_control_ros
{
using namespace rov_control_core;
Status validateRuntimeConfig(const NmpcRuntimeConfig &c)
{
  const auto control = validateConfig(c.control);
  if (!control.ok())
    return control;
  const auto execution =
      validateExecutionLimits(c.execution, c.control.integration.sample_period_s);
  if (!execution.ok())
    return execution;
  if (c.reference_mode != "line" && c.reference_mode != "fixed_s")
    return {ErrorCode::INVALID_ARGUMENT, "reference_mode 支持 line 或 fixed_s"};
  if (!std::isfinite(c.s_curve_offset_ratio) || c.s_curve_offset_ratio <= 0.0 ||
      !std::isfinite(c.s_curve_start_speed_mps) || c.s_curve_start_speed_mps < 0.0 ||
      !std::isfinite(c.s_curve_start_heading_rad) || c.s_curve_start_heading_rad < 0.0 ||
      c.s_curve_start_heading_rad >= std::acos(0.0))
    return {ErrorCode::INVALID_LIMITS, "检查 S 弯横向偏移比、起步速度和允许航向误差 [0,π/2)"};
  if (c.world_frame.empty() || c.body_frame.empty() || c.home_frame.empty() ||
      c.world_frame == c.body_frame || c.home_frame == c.world_frame ||
      c.home_frame == c.body_frame)
    return {ErrorCode::INVALID_ARGUMENT, "世界/机体/home坐标名必须明确且不同"};
  if (!c.bounds.min_W.allFinite() || !c.bounds.max_W.allFinite() ||
      (c.bounds.max_W.array() <= c.bounds.min_W.array()).any() ||
      !std::isfinite(c.stop_origin_z_W_m))
    return {ErrorCode::INVALID_ARGUMENT, "活动盒或停试高度无效"};
  for (double value : {c.motion.min_duration_s, c.motion.v_max_mps, c.motion.a_max_mps2,
                       c.max_speed_mps, c.max_tilt_rad, c.max_angular_speed_radps})
    if (!std::isfinite(value) || value <= 0)
      return {ErrorCode::INVALID_ARGUMENT, "运动/运行限制必须为有限正数"};
  return {};
}
NmpcRuntimeConfig loadNmpcConfig(rclcpp::Node &node)
{
  NmpcRuntimeConfig c;
  const auto filename = node.declare_parameter<std::string>("model_file", "");
  if (filename.empty())
    throw std::invalid_argument("需要model_file指向Hippo模型YAML");
  const auto yaml = YAML::LoadFile(filename);
  c.model = readModelParams(yaml["model"]);
  c.quaternion.min_norm = readScalar(yaml["quaternion"]["min_norm"], "min_norm");
  c.quaternion.norm_tolerance = readScalar(yaml["quaternion"]["norm_tolerance"], "norm_tolerance");
  auto scalar = [&](const char *name, double value)
  { return node.declare_parameter<double>(name, value); };
  auto vector = [&](const char *name, const Eigen::VectorXd &defaults)
  {
    const std::vector<double> fallback(defaults.data(), defaults.data() + defaults.size());
    const auto values = node.declare_parameter<std::vector<double>>(name, fallback);
    if (values.size() != fallback.size())
      throw std::invalid_argument(std::string(name) + " 分量数错误");
    Eigen::VectorXd out = Eigen::Map<const Eigen::VectorXd>(values.data(), values.size());
    if (!out.allFinite())
      throw std::invalid_argument(std::string(name) + " 包含非有限值");
    return out;
  };
  c.model.gravity_mps2 = scalar("gravity_mps2", 9.80);
  c.world_frame = node.declare_parameter<std::string>("world_frame", "map");
  c.body_frame = node.declare_parameter<std::string>("body_frame", "uuv00/base_link");
  c.home_frame = node.declare_parameter<std::string>("home_frame", "uuv00/home");
  c.shadow = node.declare_parameter<bool>("shadow_mode", true);
  c.reference_mode = node.declare_parameter<std::string>("reference_mode", "line");
  c.s_curve_offset_ratio = scalar("s_curve_offset_ratio", 0.14);
  c.s_curve_start_speed_mps = scalar("s_curve_start_speed_mps", 0.03);
  c.s_curve_start_heading_rad = scalar("s_curve_start_heading_rad", 0.20);
  c.control.horizon = node.declare_parameter<int>("horizon", 30);
  c.control.integration.sample_period_s = scalar("sample_period_s", 0.05);
  const int substeps = node.declare_parameter<int>("substeps", 4);
  if (substeps <= 0)
    throw std::invalid_argument("substeps必须为正整数");
  c.control.integration.substeps = static_cast<std::size_t>(substeps);
  c.control.max_command = scalar("max_thruster_command", 0.4);
  c.control.expand_functions = node.declare_parameter<bool>("expand_functions", false);
  c.control.jit_functions = node.declare_parameter<bool>("jit_functions", false);
  c.control.jit_working_directory =
      node.declare_parameter<std::string>("jit_working_directory", "");
  c.control.tracking_scale = vector("tracking_scale", c.control.tracking_scale);
  c.control.tracking_weight = vector("tracking_weight", c.control.tracking_weight);
  c.control.input_scale = vector("input_scale", c.control.input_scale);
  c.control.change_scale = vector("change_scale", c.control.change_scale);
  c.control.input_weight = vector("input_weight", c.control.input_weight);
  c.control.change_weight = vector("change_weight", c.control.change_weight);
  c.control.defect_tolerance = vector("defect_tolerance", c.control.defect_tolerance);
  c.control.terminal_weight = scalar("terminal_weight", 1);
  c.control.force_tolerance_N = scalar("force_tolerance_N", 1e-6);
  c.control.solver_tolerance = scalar("solver_tolerance", 1e-7);
  c.control.max_iterations = node.declare_parameter<int>("max_iterations", 100);
  c.control.cpu_budget_s = scalar("cpu_budget_s", 3);
  c.execution.compute_budget_ms = scalar("compute_budget_ms", 45);
  c.execution.max_publish_lateness_s = scalar("max_publish_lateness_s", 0.005);
  c.execution.max_prediction_s = scalar("max_prediction_s", 0.070);
  c.execution.max_state_age_s = scalar("max_state_age_s", 0.020);
  c.execution.max_receive_gap_s = scalar("max_receive_gap_s", 0.250);
  c.execution.max_position_error_m = scalar("max_position_error_m", 0.010);
  c.execution.max_attitude_error_rad = scalar("max_attitude_error_rad", 0.05235987755982989);
  c.execution.max_velocity_error_mps = scalar("max_velocity_error_mps", 0.020);
  c.execution.max_angular_error_radps = scalar("max_angular_error_radps", 0.10);
  c.bounds.min_W = vector("workspace_min_W", Eigen::Vector3d(1, 1, -1));
  c.bounds.max_W = vector("workspace_max_W", Eigen::Vector3d(3, 3, -0.15));
  c.stop_origin_z_W_m = scalar("stop_origin_z_W_m", -0.15);
  c.max_speed_mps = scalar("max_actual_speed_mps", 1);
  c.max_tilt_rad = scalar("max_tilt_rad", 0.4);
  c.max_angular_speed_radps = scalar("max_angular_speed_radps", 2);
  c.motion.min_duration_s = scalar("move_s", 12);
  c.motion.v_max_mps = scalar("v_max_mps", 0.10);
  c.motion.a_max_mps2 = scalar("a_max_mps2", 0.10);
  const auto valid = validateRuntimeConfig(c);
  if (!valid.ok())
    throw std::invalid_argument(valid.message);
  return c;
}
} // namespace rov_control_ros
