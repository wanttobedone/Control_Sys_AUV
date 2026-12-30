// 水平加速、转向和升沉时，重力校正不能把假倾角带进姿态。
// 真值始终水平，200 Hz IMU，20 Hz 水压，水压比发布早 8.86 ms 采样，与本艇探头相同。
#include "rov_auv2_estimation/config.h"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <gtest/gtest.h>
#include <iostream>

namespace rov_auv2
{
namespace
{
const double pi = std::acos(-1.);

struct Angles
{
  double peak = 0.;    // 2 s 机动期间的最大俯仰误差，度
  double after10 = 0.; // 停止后 10 s、60 s 的俯仰误差
  double after60 = 0.;
  double final_depth_m = 0.;
  double max_heave_error_m = 0.;
  int invalid_steps = 0;
  int rejected = 0;
  int recoveries = 0;
};

enum class Pressure
{
  Flat,     // 深度不变
  RampOnly, // 只有水压匀速变 10 cm，IMU 看不到
  Heave,    // 真的下沉 10 cm，水压与 IMU 相符
  StepOnly  // 只有水压突跳 20 cm 并保持
};

// 静止 wait_steps 帧后，先以 x m/s² 加速 1 s，再以 x*second 加速 1 s，然后停住 60 s。
Angles trial(int wait_steps, double x, int second, Pressure mode = Pressure::Flat)
{
  const auto cfg = loadConfig(AUV2_CONFIG).estimator;
  AuvEskf f(cfg);
  int start = -1;
  Angles a;
  for (int i = 0; i < 22000; ++i)
  {
    ImuSample imu;
    imu.stamp_us = 1000000 + Time(i) * 5000;
    imu.gyro_dt_us = 5000;
    const int n = start < 0 ? -1 : i - start;
    const bool moving = n >= 0 && n < 400;
    if (moving)
    {
      imu.accel_frd_m_s2.x() = n < 200 ? x : x * second;
      if (mode != Pressure::Flat)
      {
        imu.gyro_frd_rad_s.z() = .10;
      }
    }
    imu.accel_frd_m_s2.z() = -cfg.gravity_m_s2;
    // 真升沉用半周期余弦，从 0 下沉到 10 cm，起止速度均为 0。IMU 用同一条曲线的二阶导数。
    if (mode == Pressure::Heave && moving)
    {
      imu.accel_frd_m_s2.z() += .05 * std::pow(pi / 2., 2) * std::cos(pi * n / 400.);
    }
    f.onImu(imu);
    if (i % 10 == 0)
    {
      const double progress = std::clamp((n * 5000. - 8860.) / 2000000., 0., 1.);
      double h = 0.;
      if (mode == Pressure::Heave)
      {
        h = .05 * (1. - std::cos(pi * progress));
      }
      else if (mode == Pressure::RampOnly)
      {
        h = .10 * progress;
      }
      else if (mode == Pressure::StepOnly && progress > .25)
      {
        h = .20;
      }
      f.onDepth({imu.stamp_us - 8860, h, .0025});
    }
    const auto state = f.estimate();
    if (start < 0 && state.attitude_valid && state.depth_valid)
    {
      start = i + wait_steps;
    }
    if (n < 0)
    {
      continue;
    }
    if (!state.attitude_valid)
    {
      ADD_FAILURE() << "姿态中断，步 " << n;
      return a;
    }
    if (!state.depth_valid)
    {
      ++a.invalid_steps;
    }
    else if (mode == Pressure::Heave)
    {
      const double truth = .05 * (1. - std::cos(pi * std::min(n / 400., 1.)));
      a.max_heave_error_m = std::max(a.max_heave_error_m, std::abs(state.depth_m - truth));
    }
    const double pitch =
        std::asin(std::clamp(-state.q_local_frd.toRotationMatrix()(2, 0), -1., 1.)) * 180. / pi;
    if (moving)
    {
      a.peak = std::max(a.peak, std::abs(pitch));
    }
    if (n == 2400)
    {
      a.after10 = pitch;
    }
    if (n == 12400)
    {
      a.after60 = pitch;
      a.final_depth_m = state.depth_m;
      a.rejected = state.diagnostics.reject_depth;
      a.recoveries = state.diagnostics.depth_reset_count;
      EXPECT_TRUE(state.depth_valid);
      EXPECT_EQ(Eigen::LLT<ug_ekf::Mat15>(f.covariance()).info(), Eigen::Success);
      return a;
    }
  }
  ADD_FAILURE() << "没有跑到停止后 60 s";
  return a;
}

TEST(Motion, HorizontalPulses)
{
  // 开始估计后静止 0.25～30 s 再动。先加速再减速，或只加速。
  for (int wait : {50, 400, 1000, 2000, 6000})
  {
    for (int second : {-1, 0})
    {
      for (double x : {1., 1.5})
      {
        const auto a = trial(wait, x, second);
        std::cout << "pulse," << wait / 200. << ',' << second << ',' << x << ',' << a.peak << ','
                  << a.after10 << ',' << a.after60 << '\n';
        EXPECT_LT(a.peak, .3);
        EXPECT_EQ(a.invalid_steps, 0);
        EXPECT_LT(std::abs(a.after60), .05);
      }
    }
  }
}

TEST(Motion, PressureAndHeaveDuringTurn)
{
  for (const auto mode : {Pressure::RampOnly, Pressure::Heave, Pressure::StepOnly})
  {
    const auto a = trial(50, 1., -1, mode);
    std::cout << "turn," << static_cast<int>(mode) << ',' << a.peak << ',' << a.after10 << ','
              << a.after60 << ',' << a.final_depth_m << ',' << a.max_heave_error_m << ','
              << a.invalid_steps << ',' << a.rejected << ',' << a.recoveries << '\n';
    EXPECT_LT(a.peak, .3);
    EXPECT_LT(std::abs(a.after60), .05);
    EXPECT_NEAR(a.final_depth_m, mode == Pressure::StepOnly ? .20 : .10, .001);
    EXPECT_EQ(a.invalid_steps, 0);
    if (mode != Pressure::StepOnly)
    {
      EXPECT_LT(a.max_heave_error_m, .005);
    }
  }
}
} // namespace
} // namespace rov_auv2
