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

TEST(Estimator, DepthRecoveryUsesSourceTimeAndKeepsAttitude)
{
  auto cfg = settings();
  cfg.pressure_arm_frd_m.z() = .2;
  cfg.initial_variance[0] = .8;
  cfg.initial_variance[1] = .3;
  AuvEskf f(cfg);
  alignFlat(f);
  // 先得到有效的零深度。100 ms 起，感压面报 4.2 m，故障注入只用于验证失锁恢复。
  // 20 Hz 下第 20 个拒收样本距第一个才 950 ms，第 21 个才满 1 s。
  for (int i = 10; i <= 220; ++i)
  {
    if (i % 10 == 0)
    {
      f.onDepth({imu(i).stamp_us, i == 10 ? .2 : 4.2, 1e-4});
    }
    ASSERT_EQ(f.onImu(imu(i)), Check::Ok);
    const auto state = f.estimate(imu(i).stamp_us);
    EXPECT_EQ(state.diagnostics.depth_reset_count, i < 220 ? 0u : 1u);
    ASSERT_TRUE(state.attitude_valid);
    if (i > 60)
    {
      EXPECT_FALSE(state.depth_valid);
    }
  }
  const auto recovered = f.estimate(imu(220).stamp_us);
  EXPECT_EQ(recovered.diagnostics.reject_depth, 21u);
  EXPECT_EQ(recovered.diagnostics.accept_depth, 1u);
  EXPECT_EQ(recovered.resets, 0u);
  EXPECT_DOUBLE_EQ(f.covariance()(2, 2), .8);
  EXPECT_DOUBLE_EQ(f.covariance()(5, 5), .3);
  for (int i = 221; i <= 230; ++i)
  {
    f.onImu(imu(i));
  }
  // 恢复后的第一条正常压力恰好迟到，须在源时刻重放。杆臂只扣一次。
  ASSERT_EQ(f.onDepth({imu(230).stamp_us, 4.2, 1e-4}), Check::Ok);
  const auto next = f.estimate(imu(230).stamp_us);
  ASSERT_TRUE(next.depth_valid);
  EXPECT_NEAR(next.depth_m, 4.0, 1e-10);
  EXPECT_NEAR(next.vertical_speed_m_s, 0.0, 1e-10);
  EXPECT_EQ(next.diagnostics.accept_depth, 2u);
  EXPECT_EQ(next.diagnostics.depth_reset_count, 1u);
  EXPECT_GT(next.depth_variance_m2, 0);
  EXPECT_EQ(Eigen::LLT<ug_ekf::Mat15>(f.covariance()).info(), Eigen::Success);
}

TEST(Estimator, DepthRecoveryCannotSpanFaultSilenceOrAcceptedReading)
{
  // 每 100 ms 一次水压。先制造两段各不足 1 s 的拒收，运行到末尾。
  // 源故障、长时间无数据、正常接受都必须打断计时。关闭恢复时再长也不置位。
  // 最后一组在恰满 1 s 时收到正常压力，必须先尝试正常融合，不能无条件恢复。
  for (int mode = 0; mode < 5; ++mode)
  {
    SCOPED_TRACE(mode);
    auto cfg = settings();
    if (mode == 3)
    {
      cfg.depth_recovery_us = 0;
    }
    AuvEskf f(cfg);
    alignFlat(f);
    for (int i = 10; i <= 320; ++i)
    {
      if (i % 20 == 0 && !(mode == 1 && i >= 140 && i <= 180))
      {
        const Time fault = mode == 0 && i >= 160 ? imu(155).stamp_us : 0;
        const bool normal = (mode == 2 && i == 160) || (mode == 4 && i == 220);
        const double depth = normal ? 0 : 10;
        f.onDepth({imu(i).stamp_us, depth, .0025, fault});
      }
      ASSERT_EQ(f.onImu(imu(i)), Check::Ok);
    }
    const auto state = f.estimate(imu(320).stamp_us);
    EXPECT_EQ(state.diagnostics.depth_reset_count, 0u);
    EXPECT_EQ(state.diagnostics.accept_depth, mode == 2 || mode == 4 ? 1u : 0u);
    EXPECT_TRUE(state.attitude_valid);
    EXPECT_FALSE(state.depth_valid);
  }
}

TEST(Estimator, DepthRecoveryNeedsConsistentReadings)
{
  // 先正常融合 2 s，再让探头在 4 m 和 6 m 之间每 50 ms 交替。
  // 各帧都够新且均被拒收，但相邻测量矛盾，不能合在一起触发深度恢复。
  AuvEskf f(settings());
  alignFlat(f);
  for (int i = 10; i <= 1220; ++i)
  {
    if (i % 10 == 0)
    {
      double depth = 0;
      if (i > 410)
      {
        // 第 1010 步是最后的 4 m，此后稳定在 4 m，满 1 s 才能恢复。
        depth = i < 1010 && i % 20 == 0 ? 6 : 4;
      }
      ASSERT_EQ(f.onDepth({imu(i).stamp_us, depth, 1e-4}), Check::Ok);
    }
    ASSERT_EQ(f.onImu(imu(i)), Check::Ok);
    const auto state = f.estimate(imu(i).stamp_us);
    ASSERT_TRUE(state.attitude_valid);
    ASSERT_EQ(state.diagnostics.depth_reset_count, i < 1210 ? 0u : 1u) << i;
    if (i > 460)
    {
      ASSERT_EQ(state.depth_valid, i == 1220) << i;
    }
  }
  EXPECT_NEAR(f.estimate(imu(1220).stamp_us).depth_m, 4., 1e-8);
}

TEST(Estimator, DepthConsistencyUsesSamplingInterval)
{
  // 每步 IMU 间隔 5 ms。第 420 步起外压对应 4 m，过 0.5 s 再跳 0.40 m。
  // 20 Hz 时允许差 0.30 m，第二次跳变须重新计时。10 Hz 时允许差 0.45 m，
  // 可沿用原计时。这两个速率都应按源时间累计 1 s，不能按收到的帧数累计。
  for (int stride : {10, 20})
  {
    SCOPED_TRACE(stride);
    AuvEskf f(settings());
    alignFlat(f);
    const int reset_step = (stride == 10 ? 520 : 420) + 200;
    for (int i = 10; i <= reset_step + stride; ++i)
    {
      if (i % stride == 0)
      {
        double depth = 0.;
        if (i >= 420)
        {
          depth = i < 520 ? 4. : 4.4;
        }
        ASSERT_EQ(f.onDepth({imu(i).stamp_us, depth, 1e-4}), Check::Ok);
      }
      ASSERT_EQ(f.onImu(imu(i)), Check::Ok);
      const auto state = f.estimate(imu(i).stamp_us);
      ASSERT_EQ(state.diagnostics.depth_reset_count, i < reset_step ? 0u : 1u) << i;
    }
    EXPECT_NEAR(f.estimate(imu(reset_step + stride).stamp_us).depth_m, 4.4, 1e-8);
  }
}

TEST(Estimator, TiltCorrectsDriftOnlyAtRest)
{
  auto cfg = settings();
  // 专项检查原滤波器纠偏能力。下方人为引入 0.0566 rad（约 0.55 m/s²）
  // 的两轴误差，须显式允许这么大的偏差进入观测，默认门限的边界另测。
  cfg.tilt_transverse_limit_m_s2 = 0.60;
  AuvEskf active(cfg);
  cfg.tilt_enabled = false;
  AuvEskf reference(cfg);
  alignFlat(active);
  alignFlat(reference);
  // 模拟两个轴各出现 0.04 rad 的转角积分误差。随后重力方向恢复稳定。
  for (int i = 10; i <= 250; ++i)
  {
    auto sample = imu(i);
    if (i < 50)
    {
      sample.gyro_frd_rad_s = Vec3(.2, -.2, 0);
    }
    ASSERT_EQ(active.onImu(sample), Check::Ok);
    ASSERT_EQ(reference.onImu(sample), Check::Ok);
    if (i < 90)
    {
      EXPECT_EQ(active.estimate(sample.stamp_us).diagnostics.accept_tilt, 0u);
    }
  }
  const auto a = active.estimate(imu(250).stamp_us);
  const auto b = reference.estimate(imu(250).stamp_us);
  // 第 90 步首次校正，之后每 10 步一次，共 17 次。
  EXPECT_EQ(a.diagnostics.accept_tilt, 17u);
  EXPECT_EQ(b.diagnostics.accept_tilt, 0u);
  EXPECT_NEAR(b.q_local_frd.angularDistance(Eigen::Quaterniond::Identity()), std::sqrt(.0032),
              1e-8);
  EXPECT_LT(a.q_local_frd.angularDistance(Eigen::Quaterniond::Identity()), .01);
  EXPECT_FALSE(a.absolute_heading_valid);
  EXPECT_FALSE(a.xy_valid);
}

TEST(Estimator, HorizontalAccelerationCannotMasqueradeAsTiltAndCorrectionResumes)
{
  // 水平比力 1 m/s² 与重力的合量仍能通过原模长门。姿态真值始终水平。
  for (const Vec3 &accel : {Vec3(1., 0., 0.), Vec3(-1., 0., 0.), Vec3(0., .4, 0.)})
  {
    AuvEskf f(settings());
    alignFlat(f);
    for (int i = 10; i <= 209; ++i)
    {
      auto s = imu(i);
      s.accel_frd_m_s2 += accel;
      ASSERT_EQ(f.onImu(s), Check::Ok);
    }
    const auto moving = f.estimate(imu(209).stamp_us);
    EXPECT_TRUE(moving.attitude_valid);
    EXPECT_EQ(moving.diagnostics.accept_tilt, 0u);
    EXPECT_EQ(moving.tilt_motion_skips, 200u);
    EXPECT_LT(moving.q_local_frd.angularDistance(Eigen::Quaterniond::Identity()), 1e-8);
    for (int i = 210; i <= 250; ++i)
    {
      f.onImu(imu(i));
    }
    EXPECT_EQ(f.estimate(imu(250).stamp_us).diagnostics.accept_tilt, 1u);
  }
}

TEST(Estimator, RealPitchRotationIsPreserved)
{
  AuvEskf f(settings());
  alignFlat(f);
  // 用 0.2 rad/s 真实俯仰 1 s，停止后重力约束应继续工作，不能拉回水平。
  for (int i = 10; i < 310; ++i)
  {
    auto s = imu(i);
    const double pitch = std::min(i - 9, 200) * .001;
    s.gyro_frd_rad_s.y() = i < 210 ? .2 : 0.;
    s.accel_frd_m_s2 = Eigen::AngleAxisd(-pitch, Vec3::UnitY()) * Vec3(0, 0, -9.81);
    ASSERT_EQ(f.onImu(s), Check::Ok);
  }
  const auto z = f.estimate(imu(309).stamp_us);
  EXPECT_GT(z.diagnostics.accept_tilt, 0u);
  const Eigen::Quaterniond truth(Eigen::AngleAxisd(.2, Vec3::UnitY()));
  EXPECT_LT(z.q_local_frd.angularDistance(truth), .002);
  auto bad = settings();
  bad.tilt_transverse_limit_m_s2 = 0.;
  EXPECT_THROW(AuvEskf{bad}, std::invalid_argument);
}

TEST(Estimator, MotionBlocksTiltAndInvalidDirectionIsRejected)
{
  AuvEskf f(settings());
  alignFlat(f);
  for (int i = 10; i < 200; ++i)
  {
    auto sample = imu(i);
    if (i < 70)
    {
      sample.accel_frd_m_s2.z() -= 1.0;
    }
    else if (i < 140)
    {
      sample.gyro_frd_rad_s.z() = .05;
    }
    else
    {
      // 模长看似正常，实际比力方向倒置。方向检查在调用核心前就会撤下校正。
      sample.accel_frd_m_s2.z() = 9.81;
    }
    f.onImu(sample);
  }
  const auto state = f.estimate(imu(199).stamp_us);
  EXPECT_EQ(state.diagnostics.accept_tilt, 0u);
  EXPECT_EQ(state.diagnostics.reject_tilt, 0u);
  EXPECT_EQ(state.tilt_motion_skips, 190u);
  EXPECT_TRUE(state.attitude_valid);
}

TEST(Estimator, OneMissingPeriodWithPressureInsideTheInterval)
{
  // 适配层已允许一次正向缺口。两条真实陀螺样本相距 10 ms，后者积分仍为 5 ms。
  // 让压力采样时刻落在缺少的前半步。压力晚到时，回放必须分段推进相同的总时长。
  AuvEskf ordered(settings()), delayed(settings());
  alignFlat(ordered);
  alignFlat(delayed);
  const DepthSample depth{imu(11).stamp_us - 8860, 0.016, 0.0025};
  ASSERT_EQ(ordered.onDepth(depth), Check::Ok);
  for (int i = 11; i <= 14; ++i)
  {
    auto sample = imu(i);
    sample.gyro_frd_rad_s.y() = 0.25;
    ASSERT_EQ(ordered.onImu(sample), Check::Ok);
    ASSERT_EQ(delayed.onImu(sample), Check::Ok);
  }
  ASSERT_EQ(delayed.onDepth(depth), Check::Ok);
  const auto a = ordered.estimate(imu(14).stamp_us);
  const auto b = delayed.estimate(imu(14).stamp_us);
  ASSERT_TRUE(a.depth_valid && b.depth_valid);
  EXPECT_EQ(b.replayed_steps, 4u);
  EXPECT_EQ(b.diagnostics.accept_depth, 1u);
  EXPECT_EQ(b.last_depth_us, depth.stamp_us);
  EXPECT_NEAR(a.depth_m, b.depth_m, 1e-12);
  EXPECT_LT(a.q_local_frd.angularDistance(b.q_local_frd), 1e-12);
  EXPECT_TRUE(ordered.covariance().isApprox(delayed.covariance(), 1e-12));
}

TEST(Estimator, DelayedReplayMatchesChronologicalOrder)
{
  auto cfg = settings();
  // 缩短静止观察时间，让重放跨过多次倾角更新，验证静止计时和更新时刻一同回滚。
  cfg.tilt_still_us = 20000;
  cfg.tilt_interval_us = 10000;
  AuvEskf forward(cfg), late(cfg);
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
    s.gyro_frd_rad_s.y() = .015;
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
  EXPECT_EQ(a.diagnostics.accept_tilt, 16u); // 第 14、16、…、44 步
  EXPECT_EQ(b.diagnostics.accept_tilt, a.diagnostics.accept_tilt);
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

TEST(Estimator, DepthUsesLockAtSampleTimeEvenOnReplay)
{
  // 非零前向杆臂让水压与俯仰直接相关。只有已经采用且未过期的对底速度才允许全量修正。
  // 同戳失锁、迟到压力和后续重新锁底均应按历史快照执行。
  for (int mode = 0; mode < 4; ++mode)
  {
    auto cfg = settings();
    cfg.tilt_enabled = false;
    cfg.pressure_arm_frd_m = Vec3(.25, 0, 0);
    cfg.dvl_timeout_us = 50000;
    AuvEskf ordered(cfg), delayed(cfg);
    alignFlat(ordered);
    alignFlat(delayed);
    const auto t = imu(30).stamp_us;
    const DepthSample depth{t, .10, .0025};
    const DvlSample lock{imu(mode == 2 ? 19 : 20).stamp_us, true, Vec3::Zero(),
                         .001 * Mat3::Identity()};
    const DvlSample loss{t, false};
    for (auto *f : {&ordered, &delayed})
    {
      if (mode != 0)
      {
        ASSERT_EQ(f->onDvl(lock), Check::Ok);
      }
    }
    if (mode == 3)
    {
      ASSERT_EQ(ordered.onDvl(loss), Check::Ok);
    }
    ASSERT_EQ(ordered.onDepth(depth), Check::Ok);
    for (int i = 10; i <= 35; ++i)
    {
      ASSERT_EQ(ordered.onImu(imu(i)), Check::Ok);
      ASSERT_EQ(delayed.onImu(imu(i)), Check::Ok);
    }
    // 第 1 组刚好在 50 ms 有效边界。第 2 组在观测前 55 ms 锁底，已经超时。
    const auto before = ordered.estimate(imu(35).stamp_us);
    ASSERT_TRUE(before.depth_valid);
    EXPECT_NEAR(before.depth_m, .10, .002);
    EXPECT_EQ(before.q_local_frd.angularDistance(Eigen::Quaterniond::Identity()) > 1e-6, mode == 1);
    const DvlSample relock{imu(34).stamp_us, true, Vec3::Zero(), .001 * Mat3::Identity()};
    ASSERT_EQ(ordered.onDvl(relock), Check::Ok);
    ASSERT_EQ(delayed.onDvl(relock), Check::Ok);
    ASSERT_EQ(delayed.onDepth(depth), Check::Ok);
    if (mode == 3)
    {
      ASSERT_EQ(delayed.onDvl(loss), Check::Ok);
    }
    const auto a = ordered.estimate(imu(35).stamp_us);
    const auto b = delayed.estimate(imu(35).stamp_us);
    EXPECT_EQ(b.diagnostics.accept_depth, 1u);
    EXPECT_TRUE(b.velocity_valid);
    EXPECT_LT(a.q_local_frd.angularDistance(b.q_local_frd), 1e-12);
    EXPECT_NEAR(a.depth_m, b.depth_m, 1e-12);
    EXPECT_TRUE(ordered.covariance().isApprox(delayed.covariance(), 1e-12));
    EXPECT_EQ(Eigen::LLT<ug_ekf::Mat15>(delayed.covariance()).info(), Eigen::Success);
  }
}

TEST(Estimator, LatePressurePreservesPastTiltRecoveryPermission)
{
  // 先上锁形成纠偏条件，在解锁之后才收到纠偏前的水压。历史重放仍须在同一帧纠偏。
  AuvEskf ordered(settings()), delayed(settings());
  alignFlat(ordered);
  alignFlat(delayed);
  const DepthSample pressure{imu(640).stamp_us - 1000, .02, .0025};
  for (int i = 10; i <= 685; ++i)
  {
    auto sample = imu(i);
    if (i < 50)
    {
      sample.gyro_frd_rad_s.y() = .175;
    }
    sample.disarmed_since_us = i < 660 ? origin : 0;
    if (i == 639)
    {
      ASSERT_EQ(ordered.onDepth(pressure), Check::Ok);
    }
    ASSERT_EQ(ordered.onImu(sample), Check::Ok);
    ASSERT_EQ(delayed.onImu(sample), Check::Ok);
  }
  ASSERT_EQ(delayed.onDepth(pressure), Check::Ok);
  const auto a = ordered.estimate(imu(685).stamp_us);
  const auto b = delayed.estimate(imu(685).stamp_us);
  EXPECT_GT(a.tilt_weak_updates, 0u);
  EXPECT_GT(b.replayed_steps, 0u);
  EXPECT_EQ(a.tilt_weak_updates, b.tilt_weak_updates);
  EXPECT_EQ(a.tilt_degraded, b.tilt_degraded);
  EXPECT_LT(a.q_local_frd.angularDistance(b.q_local_frd), 1e-12);
  EXPECT_TRUE(ordered.covariance().isApprox(delayed.covariance(), 1e-12));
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
