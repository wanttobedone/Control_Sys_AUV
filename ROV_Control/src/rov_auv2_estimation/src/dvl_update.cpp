#include "rov_auv2_estimation/dvl_update.h"
#include "ug_estimation/core/eskf.h"
#include "ug_estimation/core/quaternion_utils.h"
#include <Eigen/Cholesky>
#include <cmath>

namespace rov_auv2
{
DvlPrediction predictDvl(const ug_ekf::State &state, const ug_ekf::Vec3 &gyro,
                         const ug_ekf::Vec3 &arm)
{
  // R 把 FRD 旋到 NED。DVL 量到的是传感器点的速度，需加角速度叉乘杆臂。
  const auto R = state.q_NB.toRotationMatrix();
  const ug_ekf::Vec3 v_base = R.transpose() * state.v_NED;
  DvlPrediction out;
  out.velocity_frd = v_base + (gyro - state.b_g).cross(arm);
  out.H.setZero();
  out.H.block<3, 3>(0, ug_ekf::kIdxDeltaV) = R.transpose();
  // 右误差下，-δθ×v = v×δθ，-δbg×r = r×δbg。两项均为正号。
  out.H.block<3, 3>(0, ug_ekf::kIdxDeltaTh) = ug_ekf::Hat(v_base);
  out.H.block<3, 3>(0, ug_ekf::kIdxDeltaBg) = ug_ekf::Hat(arm);
  return out;
}
} // namespace rov_auv2

namespace ug_ekf
{
bool Eskf::updateDvl(double t, const Vec3 &velocity, const Mat3 &R, const Vec3 &gyro,
                     const Vec3 &arm, double gyro_variance, double nis_gate)
{
  // 本地扩展仅处理已通过对底锁、坐标转换和时效检查的样本。R 单位 (m/s)^2。
  auto reject = [this]()
  {
    ++diag_.reject_dvl;
    return false;
  };
  if (!initialized_ || t_prev_ < 0 || !std::isfinite(t) || std::abs(t - t_prev_) > 1e-7 ||
      !velocity.allFinite() || !gyro.allFinite() || !arm.allFinite() ||
      !std::isfinite(gyro_variance) || gyro_variance < 0 || !std::isfinite(nis_gate) ||
      nis_gate <= 0 || !R.allFinite() || !R.isApprox(R.transpose(), 1e-9) ||
      Eigen::LLT<Mat3>(R).info() != Eigen::Success)
  {
    return reject();
  }
  const auto model = rov_auv2::predictDvl(x_, gyro, arm);
  const auto &H = model.H;
  const Vec3 innovation = velocity - model.velocity_frd;
  // 外层给定单次角速度样本方差，杆臂放大该项。这里采用独立噪声近似。
  const Mat3 J = Hat(arm);
  const Mat3 noise = R + gyro_variance * J * J.transpose();
  const Mat3 S = H * P_ * H.transpose() + noise;
  const Eigen::LLT<Mat3> factor(S);
  if (!S.allFinite() || factor.info() != Eigen::Success)
  {
    return reject();
  }
  diag_.last_nis_dvl = innovation.dot(factor.solve(innovation));
  if (!std::isfinite(diag_.last_nis_dvl) || diag_.last_nis_dvl > nis_gate)
  {
    return reject();
  }

  // 同原核心一样做 Joseph 更新，交给 applyCorrection 完成注入和协方差重置。
  const Eigen::Matrix<double, 15, 3> K = factor.solve(H * P_).transpose();
  const Mat15 IKH = Mat15::Identity() - K * H;
  const Mat15 next = IKH * P_ * IKH.transpose() + K * noise * K.transpose();
  if (!applyCorrection(K * innovation, next))
  {
    return reject();
  }
  ++diag_.accept_dvl;
  return true;
}
} // namespace ug_ekf
