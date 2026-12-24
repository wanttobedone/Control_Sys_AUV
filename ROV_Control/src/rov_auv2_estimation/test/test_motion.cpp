// 回归 12 月 24 日的水平加速反例。模拟输出只验证理想输入下的算法行为。
// 固定真值水平，按实际 200 Hz IMU、20 Hz 外压和延迟观测检查传播与重放。
#include "rov_auv2_estimation/config.h"
#include <algorithm>
#include <cmath>
#include <gtest/gtest.h>
#include <iostream>

namespace rov_auv2
{
namespace
{
struct Angles
{
  double peak = 0.;
  double after10 = 0.;
  double after60 = 0.;
  double final_depth_m = 0.;
  double max_heave_error_m = 0.;
  int invalid_steps = 0;
  int rejected = 0;
  int recoveries = 0;
};

enum class Pressure
{
  Flat,
  RampOnly,
  Heave,
  StepOnly
};

Angles trial(bool correction, int wait_steps, double x, int second, Pressure mode = Pressure::Flat)
{
  auto cfg = loadConfig(AUV2_CONFIG).estimator;
  cfg.tilt_enabled = correction;
  AuvEskf f(cfg);
  int start = -1;
  Angles a;
  for (int i = 0; i < 22000; ++i)
  {
    ImuSample imu;
    imu.stamp_us = 1000000 + Time(i) * 5000;
    imu.gyro_dt_us = 5000;
    const int n = start < 0 ? -1 : i - start;
    if (n >= 0 && n < 400)
    {
      imu.accel_frd_m_s2.x() = n < 200 ? x : x * second;
      if (mode != Pressure::Flat)
      {
        imu.gyro_frd_rad_s.z() = .10;
      }
    }
    imu.accel_frd_m_s2.z() = -cfg.gravity_m_s2;
    // 真升沉用半周期余弦，从 0 缓慢下沉到 10 cm，起止速度均为 0。
    // 压力用采样时刻的位置，IMU 用同一条曲线的二阶导数，单位 m/s²。
    const double pi = std::acos(-1.);
    if (mode == Pressure::Heave && n >= 0 && n < 400)
    {
      imu.accel_frd_m_s2.z() += .05 * std::pow(pi / 2., 2) * std::cos(pi * n / 400.);
    }
    f.onImu(imu);
    if (i % 10 == 0 && f.aligned())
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
    const auto state = f.estimate(imu.stamp_us);
    if (start < 0 && state.attitude_valid && state.depth_valid)
    {
      start = i + wait_steps;
    }
    if (n >= 0)
    {
      if (!state.attitude_valid || state.resets)
      {
        ADD_FAILURE() << "意外中断，步 " << n;
        break;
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
          std::asin(std::clamp(-state.q_local_frd.toRotationMatrix()(2, 0), -1., 1.)) * 180. /
          std::acos(-1.);
      if (n < 400)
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
        EXPECT_TRUE(f.covariance().isApprox(f.covariance().transpose(), 1e-12));
        EXPECT_EQ(Eigen::LLT<ug_ekf::Mat15>(f.covariance()).info(), Eigen::Success);
        return a;
      }
    }
  }
  ADD_FAILURE() << "未完整运行到停车后 60 s";
  return a;
}

TEST(Motion, FortyHorizontalPulseCases)
{
  // 同一组阶跃分别开关重力校正，区分加计误校正和惯导传播误差。
  for (int wait : {50, 400, 1000, 2000, 6000})
  {
    for (int second : {-1, 0})
    {
      for (double x : {1., 1.5})
      {
        for (bool enable : {false, true})
        {
          const auto a = trial(enable, wait, x, second);
          std::cout << "pulse," << wait / 200. << ',' << second << ',' << x << ',' << enable << ','
                    << a.peak << ',' << a.after10 << ',' << a.after60 << '\n';
          EXPECT_LT(a.peak, .3);
          EXPECT_EQ(a.invalid_steps, 0);
          EXPECT_LT(std::abs(a.after60), .05);
        }
      }
    }
  }
}

TEST(Motion, PressureAndHeaveDuringTurn)
{
  // 真值保持水平。区分水压单独变化、与 IMU 相符的升沉和持续压力突跳。
  for (const auto mode : {Pressure::RampOnly, Pressure::Heave, Pressure::StepOnly})
  {
    const auto a = trial(true, 50, 1., -1, mode);
    std::cout << "turn," << static_cast<int>(mode) << ',' << a.peak << ',' << a.after10 << ','
              << a.after60 << ',' << a.final_depth_m << ',' << a.max_heave_error_m << ','
              << a.invalid_steps << ',' << a.rejected << ',' << a.recoveries << '\n';
    EXPECT_LT(a.peak, .3);
    EXPECT_LT(std::abs(a.after60), .05);
    EXPECT_NEAR(a.final_depth_m, mode == Pressure::StepOnly ? .20 : .10, .001);
    if (mode == Pressure::StepOnly)
    {
      // 创新被拒收时允许深度暂时失效，仍须恢复且姿态一直有效。
      EXPECT_GT(a.rejected, 0);
      EXPECT_LT(a.invalid_steps, 250);
    }
    else
    {
      EXPECT_EQ(a.invalid_steps, 0);
      EXPECT_LT(a.max_heave_error_m, .005);
    }
  }
}
} // namespace
} // namespace rov_auv2
