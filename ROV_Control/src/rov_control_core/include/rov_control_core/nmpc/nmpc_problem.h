/**
 * Hippo 多重打靶问题。启动时建好函数与约束，周期中只更换反馈和参考。
 * 决策向量顺序为 [x0,u0,x1,u1,...,xN]，每个 x 为13维、每个 u 为4维。
 */
#pragma once
#include "rov_control_core/prediction/rk4_predictor.h"
#include "rov_control_core/tracking/hippo_allocator.h"
#include <casadi/casadi.hpp>
#include <cstdint>

namespace rov_control_core
{
struct NmpcConfig
{
  int horizon = 30;
  IntegrationSettings integration;
  double max_command = 0.4;
  // 位置[m]、速度[m/s]、姿态[rad]、角速度[rad/s]的归一化尺度和组权重。
  Eigen::Vector4d tracking_scale{0.05, 0.04, 0.08726646259971647, 0.10};
  Eigen::Vector4d tracking_weight = Eigen::Vector4d::Ones();
  Eigen::Vector4d input_scale{2, 0.020, 0.14, 0.14};
  Eigen::Vector4d change_scale{1, 0.010, 0.070, 0.070};
  Eigen::Vector4d input_weight = Eigen::Vector4d::Constant(0.2);
  Eigen::Vector4d change_weight = Eigen::Vector4d::Ones();
  double terminal_weight = 1;
  // 初态与打靶缺陷依次按位置[m]、四元数、机体速度[m/s]、角速度[rad/s]验收。
  Eigen::Vector4d defect_tolerance = Eigen::Vector4d::Constant(1e-6);
  double force_tolerance_N = 1e-6;
  double solver_tolerance = 1e-7;
  int max_iterations = 100;
  double cpu_budget_s = 3;
  // 只改变CasADi求值表示，不改变目标/约束/导数算法。原模式保留作性能对照。
  bool expand_functions = false;
  // 初始化时编译CasADi求值函数；每周期继续调用同一个IPOPT对象。
  // JIT工作目录须由入口创建在/tmp/rov-nmpc-*下，且作为本进程cwd；核心不改变cwd。
  bool jit_functions = false;
  std::string jit_working_directory;
};

struct CycleInput
{
  std::uint64_t task = 0;
  std::uint64_t cycle = 0;
  double time_s = 0;
  // 优化起点：离线入口直接给反馈，ROS入口给计划执行时刻的估计；调用方记录来源。
  AuvCtrlStateVector state = AuvCtrlStateVector::Zero();
  std::vector<ReferenceSample> reference;
  // 上次施加值由控制器在 reset/commitApplied 中保存；每个周期只读一份历史。
};

struct NlpProblem
{
  casadi::MXDict expressions;
  std::vector<double> lower, upper; // 与 g 的各行一一对应，等式两界都为零。
};

Eigen::Vector4d wrenchVector(const ControlInput &input);
ControlInput controlFromVector(const Eigen::Vector4d &value);
Status validateConfig(const NmpcConfig &config);
// 已验证的物理模型和积分配置 → 可求导单步，输出13个状态及每子步5个浮心余量。
casadi::Function buildStepFunction(const HippoDynamics &model, const IntegrationSettings &settings);
// x 的相邻状态节点须服从单步映射，单桨约束使用缩放前的反算推力[N]。
NlpProblem buildProblem(const NmpcConfig &config, const casadi::Function &step,
                        const Eigen::Matrix4d &force_from_wrench, double force_limit_N);
// 填入13维反馈、4维历史输入、每个参考的11个值；首节点和末节点都需要参考。
Result<std::vector<double>> packParameters(const CycleInput &cycle, const ControlInput &previous,
                                           const NmpcConfig &config,
                                           const QuaternionSettings &checks);
} // namespace rov_control_core
