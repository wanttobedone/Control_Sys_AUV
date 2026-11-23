#include "rov_control_core/prediction/hippo_dynamics.h"

#include <Eigen/Cholesky>
#include <cmath>

namespace rov_control_core
{
Status validateQuaternionSettings(const QuaternionSettings &settings)
{
  if (!std::isfinite(settings.norm_tolerance) || !std::isfinite(settings.min_norm) ||
      settings.norm_tolerance < 0.0 || settings.norm_tolerance >= 1.0 || settings.min_norm <= 0.0 ||
      settings.min_norm >= 1.0 - settings.norm_tolerance)
  {
    return {ErrorCode::INVALID_ARGUMENT,
            "四元数设置要求 0<=norm_tolerance<1 且 0<min_norm<1-norm_tolerance"};
  }
  return {};
}

Result<AuvCtrlStateVector> packState(const RobotState &state, const QuaternionSettings &settings)
{
  const Status settingsStatus = validateQuaternionSettings(settings);
  if (!settingsStatus.ok())
  {
    return Result<AuvCtrlStateVector>::failure(settingsStatus.code, settingsStatus.message);
  }
  if (!state.p_W.allFinite() || !state.q_WB.coeffs().allFinite() || !state.v_W.allFinite() ||
      !state.omega_B.allFinite())
  {
    return Result<AuvCtrlStateVector>::failure(ErrorCode::NON_FINITE, "预测初态包含 NaN/Inf");
  }
  const double norm = state.q_WB.coeffs().stableNorm();
  if (!std::isfinite(norm) || norm <= settings.min_norm ||
      std::abs(norm - 1.0) > settings.norm_tolerance)
  {
    return Result<AuvCtrlStateVector>::failure(ErrorCode::INVALID_QUATERNION,
                                               "初态四元数不是容差内的单位四元数");
  }
  Eigen::Quaterniond rotation = state.q_WB;
  rotation.coeffs() /= norm;
  AuvCtrlStateVector packed = AuvCtrlStateVector::Zero();
  packed.segment<3>(prediction_index::POSITION) = state.p_W;
  packed.segment<4>(prediction_index::QUATERNION) << rotation.w(), rotation.x(), rotation.y(),
      rotation.z();
  packed.segment<3>(prediction_index::VELOCITY) = rotation.conjugate() * state.v_W;
  packed.segment<3>(prediction_index::ANGULAR_VELOCITY) = state.omega_B;
  if (!packed.allFinite())
  {
    return Result<AuvCtrlStateVector>::failure(ErrorCode::NUMERICAL_RANGE, "速度坐标转换溢出");
  }
  return Result<AuvCtrlStateVector>::success(packed);
}

HippoDynamics::HippoDynamics(const HippoModelParams &params, const QuaternionSettings &settings,
                             const Eigen::Matrix3d &inverseInertia)
    : params_(params), quaternion_settings_(settings), inverse_inertia_B_(inverseInertia)
{
}

Result<HippoDynamics> HippoDynamics::create(const HippoModelParams &params,
                                            const QuaternionSettings &settings)
{
  const Status status = validateQuaternionSettings(settings);
  if (!status.ok())
  {
    return Result<HippoDynamics>::failure(status.code, status.message);
  }
  if (!std::isfinite(params.mass_kg) || !params.inertia_B_kgm2.allFinite() ||
      !params.linear_damping_Ns_per_m.allFinite() ||
      !params.angular_damping_Nms_per_rad.allFinite() || !params.added_mass_linear_kg.allFinite() ||
      !params.added_mass_angular_kgm2.allFinite() || !std::isfinite(params.gravity_mps2) ||
      !std::isfinite(params.buoyancy_force_N) || !params.buoyancy_center_B_m.allFinite() ||
      !std::isfinite(params.full_submergence_z_W_m))
  {
    return Result<HippoDynamics>::failure(ErrorCode::NON_FINITE, "模型参数包含 NaN/Inf");
  }
  if (params.mass_kg <= 0.0 || params.gravity_mps2 <= 0.0 || params.buoyancy_force_N < 0.0 ||
      (params.linear_damping_Ns_per_m.array() < 0.0).any() ||
      (params.angular_damping_Nms_per_rad.array() < 0.0).any() ||
      (params.added_mass_linear_kg.array() < 0.0).any() ||
      (params.added_mass_angular_kgm2.array() < 0.0).any())
  {
    return Result<HippoDynamics>::failure(ErrorCode::INVALID_ARGUMENT,
                                          "质量/重力必须为正，浮力/阻尼/added_mass必须非负");
  }
  // LLT 只使用三角部分，因此必须先单独检查对称性。
  if (!params.inertia_B_kgm2.isApprox(params.inertia_B_kgm2.transpose(), 1e-12))
  {
    return Result<HippoDynamics>::failure(ErrorCode::INVALID_ARGUMENT, "惯量矩阵必须对称");
  }
  const Eigen::LLT<Eigen::Matrix3d> factor(params.inertia_B_kgm2);
  if (factor.info() != Eigen::Success)
  {
    return Result<HippoDynamics>::failure(ErrorCode::INVALID_ARGUMENT, "惯量矩阵必须正定");
  }
  const Eigen::Matrix3d inverse = factor.solve(Eigen::Matrix3d::Identity());
  if (!inverse.allFinite() || !std::isfinite(params.mass_kg * params.gravity_mps2))
  {
    return Result<HippoDynamics>::failure(ErrorCode::NUMERICAL_RANGE, "惯量求逆或重量计算溢出");
  }
  return Result<HippoDynamics>::success(HippoDynamics(params, settings, inverse));
}

const HippoModelParams &HippoDynamics::params() const
{
  return params_;
}

const QuaternionSettings &HippoDynamics::quaternionSettings() const
{
  return quaternion_settings_;
}

Result<ModelEvaluation> HippoDynamics::evaluate(const AuvCtrlStateVector &state,
                                                const ControlInput &input) const
{
  if (!state.allFinite() || !std::isfinite(input.force_x_N) || !input.torque_B_Nm.allFinite())
  {
    return Result<ModelEvaluation>::failure(ErrorCode::NON_FINITE, "模型状态或输入包含 NaN/Inf");
  }
  const Eigen::Vector4d q = state.segment<4>(prediction_index::QUATERNION);
  const double norm = q.stableNorm();
  if (!std::isfinite(norm) || norm <= quaternion_settings_.min_norm)
  {
    return Result<ModelEvaluation>::failure(ErrorCode::INVALID_QUATERNION,
                                            "模型评估的四元数范数过小或溢出");
  }
  const Eigen::Quaterniond rotation(q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm);
  const Eigen::Matrix3d R_WB = rotation.toRotationMatrix();
  const Eigen::Vector3d v_B = state.segment<3>(prediction_index::VELOCITY);
  const Eigen::Vector3d omega_B = state.segment<3>(prediction_index::ANGULAR_VELOCITY);

  ModelEvaluation out;
  out.propulsion_force_B_N.x() = input.force_x_N;
  out.propulsion_torque_B_Nm = input.torque_B_Nm;

  // 与外部插件逐项对应：added_mass 在此仅用于速度耦合，不再加进加速度惯量。
  const Eigen::Vector3d addedLinearMomentum = params_.added_mass_linear_kg.cwiseProduct(v_B);
  const Eigen::Vector3d addedAngularMomentum =
      params_.added_mass_angular_kgm2.cwiseProduct(omega_B);
  out.hydrodynamic_force_B_N = -params_.linear_damping_Ns_per_m.cwiseProduct(v_B);
  out.hydrodynamic_force_B_N -= addedLinearMomentum.cross(omega_B);
  out.hydrodynamic_torque_B_Nm = -params_.angular_damping_Nms_per_rad.cwiseProduct(omega_B);
  out.hydrodynamic_torque_B_Nm -= addedLinearMomentum.cross(v_B);
  out.hydrodynamic_torque_B_Nm -= addedAngularMomentum.cross(omega_B);

  // 重力和浮力方向先在 W 中写出，再旋转到 B；浮心偏置产生恢复力矩。
  const double weight_N = params_.mass_kg * params_.gravity_mps2;
  const Eigen::Vector3d netHydrostatic_W(0.0, 0.0, params_.buoyancy_force_N - weight_N);
  const Eigen::Vector3d buoyancy_W(0.0, 0.0, params_.buoyancy_force_N);
  out.hydrostatic_force_B_N = R_WB.transpose() * netHydrostatic_W;
  out.buoyancy_torque_B_Nm = params_.buoyancy_center_B_m.cross(R_WB.transpose() * buoyancy_W);
  out.total_force_B_N =
      out.propulsion_force_B_N + out.hydrodynamic_force_B_N + out.hydrostatic_force_B_N;
  out.total_torque_B_Nm =
      out.propulsion_torque_B_Nm + out.hydrodynamic_torque_B_Nm + out.buoyancy_torque_B_Nm;

  // 位置变化率在 W 表达；速度变化率在旋转的 B 表达，必须减去 omega×v。
  out.dx_dt.segment<3>(prediction_index::POSITION) = R_WB * v_B;
  out.dx_dt.segment<3>(prediction_index::VELOCITY) = out.total_force_B_N / params_.mass_kg;
  out.dx_dt.segment<3>(prediction_index::VELOCITY) -= omega_B.cross(v_B);
  const Eigen::Vector3d angularMomentum = params_.inertia_B_kgm2 * omega_B;
  const Eigen::Vector3d accelerationTorque = out.total_torque_B_Nm - omega_B.cross(angularMomentum);
  out.dx_dt.segment<3>(prediction_index::ANGULAR_VELOCITY) =
      inverse_inertia_B_ * accelerationTorque;

  // Hamilton、B→W、wxyz：qdot = 0.5*q⊗[0,omega_B]。
  // 使用原临时 q，避免在 RK4 阶段把四个分量分别裁剪或改变符号。
  const Eigen::Vector3d qVector = q.tail<3>();
  out.dx_dt[prediction_index::QUATERNION] = -0.5 * qVector.dot(omega_B);
  out.dx_dt.segment<3>(prediction_index::QUATERNION + 1) =
      0.5 * (q[0] * omega_B + qVector.cross(omega_B));

  const Eigen::Vector3d buoyancyOffset_W = R_WB * params_.buoyancy_center_B_m;
  const double buoyancyHeight_W = state[prediction_index::POSITION + 2] + buoyancyOffset_W.z();
  out.submergence_margin_m = params_.full_submergence_z_W_m - buoyancyHeight_W;
  if (!out.dx_dt.allFinite() || !out.total_force_B_N.allFinite() ||
      !out.total_torque_B_Nm.allFinite() || !std::isfinite(out.submergence_margin_m))
  {
    return Result<ModelEvaluation>::failure(ErrorCode::NUMERICAL_RANGE, "动力学计算溢出");
  }
  return Result<ModelEvaluation>::success(out);
}
} // namespace rov_control_core
