// ug_estimation/core/eskf.h
//
// 平台无关 ESKF 主类，部分仅声明，实现分阶段填充
// API 不暴露 ROS 类型，不抛异常，不分配堆。

#pragma once

#include "ug_estimation/core/types.h"

namespace ug_ekf {

class Eskf {
 public:
  Eskf();

  // 一次性初始化 
  void initialize(const InitParams& params, const State& x0, const Mat15& P0);

  // IMU 推进
  // 输入FRD 系角速度、比力（含重力）；t 为传感器时间戳 (s)
  // 绝对时间保持 double；先作差再转 Scalar，避免长时 FP32 丢失 IMU 周期。
  void predictImu(double t, const Vec3& gyro_FRD, const Vec3& accel_FRD);

  // AUV2 本地扩展。按外压源时间判断连续拒收时长，沿用 updateDepth 的恢复公式。
  // 到时只允许本次观测在再次被 NIS 拒绝时恢复，普通接受仍优先。
  void prepareDepthRecovery(bool continuous, bool elapsed)
  {
    if (!continuous)
    {
      diag_.depth_reject_streak = 0;
    }
    params_.depth_reset_streak = continuous && elapsed ? 1 : 0;
  }

  // 测量更新，返回是否被接受 (false = NIS 拒绝)
  // AUV2 本地扩展。缺少有效对底速度时限制校正分量，仍用完整状态预测测点深度。
  bool updateDepth(Scalar t, Scalar depth_m, Scalar R, bool vertical_only = false);
  // accel 找平：低加速度段用重力方向约束 roll/pitch（yaw 不可观）。
  // R_tilt 为每轴比力测量方差 (m/s^2)^2，需含残余线加速度的保守膨胀。
  // 调用方负责运动门控（|‖a‖-g|<ε_a 且 |gyro|<ε_ω）。
  bool updateAccelTilt(Scalar t, const Vec3& accel_FRD, Scalar R_tilt);
  bool updateMag  (Scalar t, const Vec3& mag_FRD, Scalar R_yaw);
  bool updateGps(double t, const Vec2& antennaNE, const Mat2& R);
  // 显式水平重锚定；保留速度均值、深度、姿态、偏置和 IMU 时间基准。
  bool resetHorizontalPosition(const Vec2& antennaNE, const Mat2& R);
  bool updateGpsVelocity(double t, const Vec2& antennaVelocityNE, const Mat2& R,
                         const Vec3& gyro_FRD);
  // 长失锁时原子恢复p/v；未知速度仅建立一次宽先验，保留垂向/姿态/偏置。
  bool reanchorHorizontal(const Vec2& antennaNE, const Mat2& positionR,
                           const Vec2& antennaVelocityNE, const Mat2& velocityR,
                           bool velocity_measured, const Vec3& gyro_FRD);
  // 只检查需要保留的状态/P块；水平数值损坏不应阻止局部恢复。
  bool horizontalRecoveryReady() const;
  // AUV2 本地扩展。t 与最近一次预测同刻，速度是 DVL 感测点的对底速度。
  bool updateDvl(double t, const Vec3 &v_FRD, const Mat3 &R, const Vec3 &gyro_FRD,
                 const Vec3 &arm_FRD, double gyro_variance, double nis_gate);

  // 静态对齐，从静止段累积 accel/gyro/mag 估计初始 RPY 与 b_g
  // 内部不分配；wrapper 持有定长缓冲区指针传入
  // ROS里面用，下面的是嵌入式里面用的
  void staticAlign(const Vec3* acc_buf, const Vec3* gyro_buf,
                   const Vec3* mag_buf, std::size_t n);

  // 静态对齐（增量版，O(1) RAM）：直接传静止段均值。
  // mag_mean 为 nullptr 时 yaw 回退 init_yaw_ned_rad。
  // 嵌入式 wrapper 用累加和/计数即可，无需缓存全部样本。
  void staticAlignFromMeans(const Vec3& acc_mean, const Vec3& gyro_mean,
                            const Vec3* mag_mean);

  // 访问器
  const State&        state()       const { return x_; }
  const Mat15&        covariance()  const { return P_; }
  const Diagnostics&  diag()        const { return diag_; }
  bool                initialized() const { return initialized_; }

 private:
  bool applyCorrection(const Vec15& dx, const Mat15& joseph_covariance);
  void enforceSymmetry();

  State        x_;
  Mat15        P_ = Mat15::Identity();
  InitParams   params_{};
  Diagnostics  diag_{};
  bool         initialized_ = false;
  double       t_prev_ = -1.0;
};

}  // namespace ug_ekf
