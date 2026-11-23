/**
 * Hippo 连续动力学：给定状态/物理输入，计算瞬时变化率。
 *
 * W 为 Z 向上的世界系，B 为 FLU 机体系；B 原点假设与质心重合。
 * 模型对应当前 USTROV 的恒浮力、水动力耦合及四输入接口。
 * 不读取时钟、不订阅 ROS、不做控制分配，也不选择最优输入。
 * 完整推导和参数来源见 docs/PATH_TRACKING_DESIGN.md §7.2。
 */
#ifndef ROV_CONTROL_CORE_HIPPO_DYNAMICS_H_
#define ROV_CONTROL_CORE_HIPPO_DYNAMICS_H_

#include "rov_control_core/types.h"

namespace rov_control_core
{
using AuvCtrlStateVector = Eigen::Matrix<double, 13, 1>;

// 所有预测函数共用这一顺序；Eigen::Quaterniond::coeffs() 是 xyzw，不能直接复制。
namespace prediction_index
{
constexpr Eigen::Index POSITION = 0;
constexpr Eigen::Index QUATERNION = 3;
constexpr Eigen::Index VELOCITY = 7;
constexpr Eigen::Index ANGULAR_VELOCITY = 10;
} // namespace prediction_index

struct ControlInput
{
  double force_x_N = 0.0;
  Eigen::Vector3d torque_B_Nm = Eigen::Vector3d::Zero();
};

struct QuaternionSettings
{
  double norm_tolerance = 1e-3; // 外部初态允许的 |norm(q)-1|，不用于 RK4 中间状态
  double min_norm = 1e-12;      // 低于此值不能可靠规范化
};

struct HippoModelParams
{
  // 默认零质量/惯量会被 create 拒绝，调用者必须提供明确的物理参数。
  double mass_kg = 0.0;
  Eigen::Matrix3d inertia_B_kgm2 = Eigen::Matrix3d::Zero();
  Eigen::Vector3d linear_damping_Ns_per_m = Eigen::Vector3d::Zero();
  Eigen::Vector3d angular_damping_Nms_per_rad = Eigen::Vector3d::Zero();
  Eigen::Vector3d added_mass_linear_kg = Eigen::Vector3d::Zero();
  Eigen::Vector3d added_mass_angular_kgm2 = Eigen::Vector3d::Zero();
  double gravity_mps2 = 9.81;
  // 浮力独立配置：Gazebo 插件使用的 link 质量不必等于整机刚体质量。
  double buoyancy_force_N = 0.0;
  Eigen::Vector3d buoyancy_center_B_m = Eigen::Vector3d::Zero();
  double full_submergence_z_W_m = -0.1; // 浮心高度不得超过此值，单位 m
};

struct ModelEvaluation
{
  // 四块单位依次为 m/s、1/s、m/s²、rad/s²。
  AuvCtrlStateVector dx_dt = AuvCtrlStateVector::Zero();
  Eigen::Vector3d propulsion_force_B_N = Eigen::Vector3d::Zero();
  Eigen::Vector3d propulsion_torque_B_Nm = Eigen::Vector3d::Zero();
  Eigen::Vector3d hydrodynamic_force_B_N = Eigen::Vector3d::Zero();
  Eigen::Vector3d hydrodynamic_torque_B_Nm = Eigen::Vector3d::Zero();
  Eigen::Vector3d hydrostatic_force_B_N = Eigen::Vector3d::Zero();
  Eigen::Vector3d buoyancy_torque_B_Nm = Eigen::Vector3d::Zero();
  Eigen::Vector3d total_force_B_N = Eigen::Vector3d::Zero();
  Eigen::Vector3d total_torque_B_Nm = Eigen::Vector3d::Zero();
  double submergence_margin_m = 0.0; // 高度上界减浮心世界高度；负值表示出模型适用域
};

// 在配置入口及独立 packState 调用处校验，避免无效容差放过坏初态。
Status validateQuaternionSettings(const QuaternionSettings &settings);
// RobotState 的 v_W 转成 v_B；stamp_ns 由上层保管，不进入动力学状态。
Result<AuvCtrlStateVector> packState(const RobotState &state,
                                     const QuaternionSettings &settings = {});

class HippoDynamics
{
public:
  // 输入：刚体/水动力/静水参数及四元数检查设置。
  // 输出：已校验参数并缓存惯量逆矩阵的模型，或明确错误；没有可变控制历史。
  static Result<HippoDynamics> create(const HippoModelParams &params,
                                      const QuaternionSettings &settings = {});
  // 输入：p_W/q_WB/v_B/omega_B组成的13维状态，以及Fx[N]/三轴力矩[N·m]。
  // 输出：13维变化率、机体系分项力/矩及浮心高度余量；不改变传入状态。
  // 调用者：RK4各阶段、模型测试；输入由调用者选择，本函数不做优化/限幅。
  // RK4 中间点允许非单位四元数：R 使用单位化副本，qdot 使用原始分量。
  // 可计算恒浮力模型在水面外的数学延拓，但明确返回负的适用域余量。
  Result<ModelEvaluation> evaluate(const AuvCtrlStateVector &state,
                                   const ControlInput &input) const;
  const HippoModelParams &params() const;
  const QuaternionSettings &quaternionSettings() const;

private:
  HippoDynamics(const HippoModelParams &params, const QuaternionSettings &settings,
                const Eigen::Matrix3d &inverseInertia);
  HippoModelParams params_;
  QuaternionSettings quaternion_settings_;
  Eigen::Matrix3d inverse_inertia_B_; // create 中求一次，模型评估时只乘矩阵
};
} // namespace rov_control_core
#endif
