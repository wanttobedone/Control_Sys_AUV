#include "rov_auv2_estimation/auv_eskf.h"
#include "rov_auv2_estimation/dvl_update.h"
#include "ug_estimation/core/quaternion_utils.h"
#include <Eigen/Cholesky>
#include <gtest/gtest.h>

namespace rov_auv2
{
namespace
{
constexpr Time origin = 1797488777924183;
ImuSample imu(int step)
{
  ImuSample z;
  z.stamp_us = origin + step * Time(5000);
  z.gyro_dt_us = 5000;
  z.accel_frd_m_s2.z() = -9.81;
  return z;
}
EstimatorConfig settings()
{
  EstimatorConfig c;
  c.alignment_samples = 10;
  c.dvl_lock_samples = 1;
  return c;
}
void alignFlat(AuvEskf &filter)
{
  for (int i = 0; i < 10; ++i)
  {
    filter.onImu(imu(i));
  }
  ASSERT_TRUE(filter.aligned());
}

TEST(Estimator, TiltAtStartAndRateBias)
{
  AuvEskf f(settings());
  // 同时存在倾角、沿重力方向的模长误差和固定陀螺零偏。水平先验会使此测试失败。
  const Eigen::Quaterniond q =
      Eigen::AngleAxisd(.12, Vec3::UnitY()) * Eigen::AngleAxisd(-.21, Vec3::UnitX());
  for (int i = 0; i < 500; ++i)
  {
    auto z = imu(i);
    z.accel_frd_m_s2 = q.conjugate() * Vec3(0, 0, -9.93);
    z.gyro_frd_rad_s = Vec3(.002, -.001, .003);
    f.onImu(z);
  }
  const auto state = f.estimate(imu(499).stamp_us);
  ASSERT_TRUE(state.attitude_valid);
  EXPECT_LT(state.q_local_frd.angularDistance(q), 1e-10);
  EXPECT_LT(state.omega_frd_rad_s.norm(), 1e-10);
  EXPECT_FALSE(state.absolute_heading_valid);
  EXPECT_FALSE(state.xy_valid);
  EXPECT_FALSE(state.depth_valid);
  EXPECT_FALSE(state.velocity_valid);
  EXPECT_TRUE(std::isnan(state.depth_m));
  EXPECT_FALSE(f.estimate(imu(600).stamp_us).attitude_valid);
}

TEST(Estimator, WeightUnequalWindowsAndRequireEnoughElapsedTime)
{
  auto cfg = settings();
  cfg.alignment_samples = 2;
  cfg.alignment_duration_us = 10000;
  AuvEskf f(cfg);
  // 窗口为 5、4、6 ms，第二帧有 +0.015 rad/s，其余为零，故初始零偏为 0.004。
  for (int i = 0; i < 3; ++i)
  {
    auto z = imu(i);
    if (i == 1)
    {
      z.gyro_frd_rad_s.y() = .015;
      z.stamp_us -= 1000;
      z.gyro_dt_us = 4000;
    }
    if (i == 2)
    {
      z.gyro_dt_us = 6000;
    }
    f.onImu(z);
    EXPECT_EQ(f.aligned(), i == 2);
  }
  EXPECT_NEAR(f.estimate(imu(2).stamp_us).omega_frd_rad_s.y(), -.004, 1e-12);
}

TEST(Estimator, StationaryGateAndGyroPropagation)
{
  AuvEskf f(settings());
  for (int i = 0; i < 20; ++i)
  {
    auto s = imu(i);
    s.gyro_frd_rad_s.z() = .2;
    f.onImu(s);
  }
  EXPECT_FALSE(f.aligned());
  for (int i = 20; i < 30; ++i)
  {
    f.onImu(imu(i));
  }
  for (int i = 30; i < 230; ++i)
  {
    auto s = imu(i);
    s.gyro_frd_rad_s.z() = .3;
    f.onImu(s);
  }
  const Eigen::Quaterniond yaw(Eigen::AngleAxisd(.3, Vec3::UnitZ()));
  EXPECT_LT(f.estimate(imu(229).stamp_us).q_local_frd.angularDistance(yaw), 1e-10);
  EXPECT_EQ(f.onImu(imu(228)), Check::Late);
  EXPECT_EQ(f.onImu(imu(300)), Check::Gap);
  EXPECT_FALSE(f.aligned());
}

TEST(Estimator, DepthAtSensorAndOutliers)
{
  auto cfg = settings();
  cfg.pressure_arm_frd_m.z() = .2;
  AuvEskf f(cfg);
  alignFlat(f);
  // 原点在水面而探头在其下 20 cm。若外层和 ESKF 各扣一次，会出现 -0.2 m。
  f.onDepth({imu(10).stamp_us, .2, 1e-4});
  f.onImu(imu(10));
  const auto a = f.estimate(imu(10).stamp_us);
  ASSERT_TRUE(a.depth_valid);
  EXPECT_NEAR(a.depth_m, 0, 1e-12);
  for (int i = 11; i < 81; ++i)
  {
    f.onDepth({imu(i).stamp_us, 100, 1e-4});
    f.onImu(imu(i));
  }
  const auto b = f.estimate(imu(80).stamp_us);
  EXPECT_EQ(b.diagnostics.accept_depth, 1u);
  EXPECT_EQ(b.diagnostics.reject_depth, 70u);
  EXPECT_EQ(b.diagnostics.depth_reset_count, 0u);
  EXPECT_FALSE(b.depth_valid);
  EXPECT_TRUE(b.attitude_valid);
  EXPECT_TRUE(std::isnan(b.depth_m));
}

TEST(Estimator, DelayedReplayMatchesChronologicalOrder)
{
  AuvEskf forward(settings()), late(settings());
  alignFlat(forward);
  alignFlat(late);
  const Time stamp = imu(20).stamp_us + 2500;
  const DepthSample z{stamp, 0.08, .0025};
  const DvlSample v{stamp, true, Vec3(.03, -.04, .01), .001 * Mat3::Identity()};
  const DepthSample next{imu(24).stamp_us, .085, .0025};
  forward.onDepth(z);
  forward.onDvl(v);
  forward.onDepth(next);
  for (int i = 10; i <= 45; ++i)
  {
    auto s = imu(i);
    s.gyro_frd_rad_s.y() = .15;
    forward.onImu(s);
    late.onImu(s);
  }
  ASSERT_EQ(late.onDepth(next), Check::Ok);
  ASSERT_EQ(late.onDvl(v), Check::Ok);
  ASSERT_EQ(late.onDepth(z), Check::Ok);
  EXPECT_EQ(late.onDepth(z), Check::Late);
  const auto a = forward.estimate(imu(45).stamp_us);
  const auto b = late.estimate(imu(45).stamp_us);
  EXPECT_GT(b.replayed_steps, 0u);
  EXPECT_EQ(b.diagnostics.accept_depth, 2u);
  EXPECT_EQ(b.diagnostics.accept_dvl, 1u);
  EXPECT_TRUE(a.velocity_frd_m_s.isApprox(b.velocity_frd_m_s, 1e-10));
  EXPECT_NEAR(a.depth_m, b.depth_m, 1e-10);
  EXPECT_LT(a.q_local_frd.angularDistance(b.q_local_frd), 1e-10);
  EXPECT_TRUE(forward.covariance().isApprox(late.covariance(), 1e-10));
  EXPECT_TRUE(late.covariance().isApprox(late.covariance().transpose(), 1e-13));
  EXPECT_EQ(Eigen::LLT<ug_ekf::Mat15>(late.covariance()).info(), Eigen::Success);
  for (int i = 46; i < 150; ++i)
  {
    late.onImu(imu(i));
  }
  EXPECT_EQ(late.onDepth(z), Check::Late);
  EXPECT_EQ(late.onDepth({imu(250).stamp_us, 0, .1}), Check::Stale);
}

TEST(Estimator, DvlJacobianByFiniteDifferences)
{
  ug_ekf::State x;
  x.v_NED = Vec3(.2, -.5, .35);
  x.b_g = Vec3(.001, -.003, .01);
  x.q_NB = Eigen::AngleAxisd(.5, Vec3::UnitZ()) * Eigen::AngleAxisd(-.4, Vec3::UnitY());
  const Vec3 arm(.15, -.08, .1), gyro(.5, .3, -.2);
  const auto h = predictDvl(x, gyro, arm);
  const double eps = 1e-6;
  // 数值扰动与右乘注入完全相同。对每一列单独验证，尤其是姿态、陀螺偏置的正负号。
  for (int i = 0; i < 15; ++i)
  {
    auto calc = [&](double sign) -> Vec3
    {
      auto y = x;
      const Vec3 inc = sign * eps * Vec3::Unit(i % 3);
      if (i < 3)
      {
        y.p_NED += inc;
      }
      else if (i < 6)
      {
        y.v_NED += inc;
      }
      else if (i < 9)
      {
        y.q_NB = y.q_NB * ug_ekf::ExpQ(inc);
      }
      else if (i < 12)
      {
        y.b_g += inc;
      }
      else
      {
        y.b_a += inc;
      }
      return y.q_NB.conjugate() * y.v_NED + (gyro - y.b_g).cross(arm);
    };
    const Vec3 numerical = (calc(1) - calc(-1)) / (2 * eps);
    EXPECT_LT((numerical - h.H.col(i)).norm(), 1e-8) << i;
  }
}

TEST(Estimator, LostLockWinsAtSameTimestampAndRequiresFreshFrames)
{
  auto cfg = settings();
  cfg.dvl_lock_samples = 3;
  AuvEskf f(cfg);
  alignFlat(f);
  for (int i = 10; i <= 12; ++i)
  {
    f.onDvl({imu(i).stamp_us, true, Vec3::Zero(), .001 * Mat3::Identity()});
    f.onImu(imu(i));
  }
  const Time loss = imu(12).stamp_us;
  ASSERT_TRUE(f.estimate(loss).velocity_valid);
  ASSERT_EQ(f.onDvl({loss, false}), Check::Ok);
  EXPECT_FALSE(f.estimate(loss).velocity_valid);
  EXPECT_EQ(f.estimate(loss).diagnostics.accept_dvl, 0u);
  EXPECT_EQ(f.onDvl({loss, true, Vec3::Zero(), .001 * Mat3::Identity()}), Check::Late);
  for (int i = 13; i <= 15; ++i)
  {
    f.onDvl({imu(i).stamp_us, true, Vec3::Zero(), .001 * Mat3::Identity()});
    f.onImu(imu(i));
    EXPECT_EQ(f.estimate(imu(i).stamp_us).velocity_valid, i == 15);
  }
}

TEST(Estimator, DvlRotationNoTranslationAndLockLoss)
{
  auto cfg = settings();
  cfg.dvl_arm_frd_m = Vec3(.2, 0, 0);
  cfg.dvl_lock_samples = 3;
  AuvEskf f(cfg);
  alignFlat(f);
  for (int i = 10; i < 20; ++i)
  {
    auto s = imu(i);
    s.gyro_frd_rad_s.z() = .5;
    // 绕艇原点转动，DVL 测点向右 0.1 m/s，而原点速度为零。
    f.onDvl({s.stamp_us, true, Vec3(0, .1, 0), .001 * Mat3::Identity()});
    f.onImu(s);
    const auto a = f.estimate(s.stamp_us);
    EXPECT_EQ(a.velocity_valid, i >= 12);
    if (a.velocity_valid)
    {
      EXPECT_LT(a.velocity_frd_m_s.norm(), 1e-9);
    }
  }
  auto t = imu(20).stamp_us;
  f.onDvl({t, false});
  f.onImu(imu(20));
  EXPECT_FALSE(f.estimate(t).velocity_valid);
  for (int i = 21; i <= 23; ++i)
  {
    t = imu(i).stamp_us;
    f.onDvl({t, true, Vec3(100, 0, 0), .001 * Mat3::Identity()});
    f.onImu(imu(i));
    EXPECT_FALSE(f.estimate(t).velocity_valid);
  }
  EXPECT_EQ(f.estimate(t).diagnostics.reject_dvl, 1u);
}
} // namespace
} // namespace rov_auv2
