// 估计核心。IMU 固定 200 Hz，除非注明，艇静止且水平。
#include "rov_auv2_estimation/config.h"
#include "rov_auv2_estimation/dvl_update.h"
#include "ug_estimation/core/quaternion_utils.h"
#include <Eigen/Cholesky>
#include <gtest/gtest.h>

namespace rov_auv2
{
namespace
{
constexpr Time origin = 1797488777924183; // 与实机同量级的微秒时间戳
constexpr double degree = 3.14159265358979323846 / 180.0;

Time at(int step)
{
  return origin + step * Time(5000);
}

ImuSample imu(int step)
{
  ImuSample z;
  z.stamp_us = at(step);
  z.gyro_dt_us = 5000;
  z.accel_frd_m_s2.z() = -9.81;
  return z;
}

EstimatorConfig settings()
{
  return loadConfig(AUV2_CONFIG).estimator;
}

// 送入第 first 到 last 帧静止数据。
void rest(AuvEskf &f, int first, int last)
{
  for (int i = first; i <= last; ++i)
  {
    ASSERT_EQ(f.onImu(imu(i)), Check::Ok);
  }
}

double yawOf(const AuvEskf &f)
{
  const Mat3 r = f.estimate().q_local_frd.toRotationMatrix();
  return std::atan2(r(1, 0), r(0, 0));
}

double tiltErrorDeg(const AuvEskf &f, const Eigen::Quaterniond &truth)
{
  const Vec3 a = f.estimate().q_local_frd.conjugate() * Vec3::UnitZ();
  const Vec3 b = truth.conjugate() * Vec3::UnitZ();
  return std::atan2(a.cross(b).norm(), a.dot(b)) / degree;
}

DvlSample bottomSpeed(Time stamp, const Vec3 &velocity)
{
  return {stamp, velocity, .001 * Mat3::Identity()};
}

TEST(Estimator, FirstFrameGivesTilt)
{
  // 比力模长故意不等于 g，倾角只看方向，应与真值相同。
  AuvEskf f(settings());
  EXPECT_FALSE(f.estimate().attitude_valid);
  const Eigen::Quaterniond q =
      Eigen::AngleAxisd(.12, Vec3::UnitY()) * Eigen::AngleAxisd(-.21, Vec3::UnitX());
  auto z = imu(0);
  z.accel_frd_m_s2 = q.conjugate() * Vec3(0, 0, -9.93);
  ASSERT_EQ(f.onImu(z), Check::Ok);
  const auto state = f.estimate();
  ASSERT_TRUE(state.attitude_valid);
  EXPECT_LT(state.q_local_frd.angularDistance(q), 1e-10);
  EXPECT_FALSE(state.depth_valid);
  EXPECT_FALSE(state.velocity_valid);
  EXPECT_TRUE(std::isnan(state.depth_m));
  EXPECT_FALSE(state.velocity_frd_m_s.allFinite());
}

TEST(Estimator, LearnsGyroBiasOnceStill)
{
  const Vec3 bias(.002, -.001, .003);
  AuvEskf f(settings());
  for (int i = 0; i <= 1001; ++i)
  {
    auto z = imu(i);
    z.gyro_frd_rad_s = bias;
    ASSERT_EQ(f.onImu(z), Check::Ok);
    ASSERT_TRUE(f.estimate().attitude_valid);
    // 第一帧只用来起步，静止从第二帧计时，满 5 s 的那一帧学到零偏。
    ASSERT_EQ(f.estimate().bias_learned, i == 1001) << i;
  }
  EXPECT_LT(f.estimate().omega_frd_rad_s.norm(), 1e-12);
}

TEST(Estimator, SlowTurnIsNotBias)
{
  // 1.1°/s 低于静止判据的 0.03 rad/s，但均值超过 0.01 rad/s，不能当成零偏减掉。
  AuvEskf f(settings());
  ASSERT_EQ(f.onImu(imu(0)), Check::Ok);
  for (int i = 1; i <= 4000; ++i)
  {
    auto z = imu(i);
    z.gyro_frd_rad_s.z() = .02;
    ASSERT_EQ(f.onImu(z), Check::Ok);
  }
  EXPECT_FALSE(f.estimate().bias_learned);
  EXPECT_NEAR(yawOf(f), .4, 1e-3); // 0.02 rad/s 转 20 s
}

TEST(Estimator, SilenceUpToHalfSecondIsBridged)
{
  // 匀速转动时，两端平均就是真实角速度，补出来的航向应与没丢帧相同。
  for (int missing : {1, 20, 90, 99})
  {
    SCOPED_TRACE(missing);
    AuvEskf f(settings());
    for (int i = 0; i <= 300; ++i)
    {
      if (i > 100 && i <= 100 + missing)
      {
        continue;
      }
      auto z = imu(i);
      z.gyro_frd_rad_s.z() = i == 0 ? 0. : .4;
      ASSERT_EQ(f.onImu(z), Check::Ok);
    }
    EXPECT_NEAR(yawOf(f), .4 * 1.5, 1e-3);
  }
}

TEST(Estimator, LongerSilenceRestartsTiltAndKeepsYaw)
{
  // 间隔 0.505 s 才算断流。期间艇从水平变成横滚 20°，恢复后的第一帧就要给出新的倾角。
  AuvEskf f(settings());
  ASSERT_EQ(f.onImu(imu(0)), Check::Ok);
  for (int i = 1; i <= 200; ++i)
  {
    auto z = imu(i);
    z.gyro_frd_rad_s.z() = .5;
    ASSERT_EQ(f.onImu(z), Check::Ok);
  }
  ASSERT_EQ(f.onDepth({at(200), .3, .0025}), Check::Ok);
  ASSERT_TRUE(f.estimate().depth_valid);
  const Eigen::Quaterniond tilted(Eigen::AngleAxisd(20 * degree, Vec3::UnitX()));
  auto z = imu(301);
  z.accel_frd_m_s2 = tilted.conjugate() * Vec3(0, 0, -9.81);
  ASSERT_EQ(f.onImu(z), Check::Gap);
  EXPECT_TRUE(f.estimate().attitude_valid);
  EXPECT_LT(tiltErrorDeg(f, tilted), .1);
  EXPECT_NEAR(yawOf(f), .5, 1e-3);
  EXPECT_FALSE(f.estimate().depth_valid);
  ASSERT_EQ(f.onDepth({at(302), .3, .0025}), Check::Ok);
  z.stamp_us = at(302);
  ASSERT_EQ(f.onImu(z), Check::Ok);
  EXPECT_TRUE(f.estimate().depth_valid);
}

TEST(Estimator, LateFrameIsDroppedAndClockJumpRestarts)
{
  AuvEskf f(settings());
  rest(f, 0, 100);
  EXPECT_EQ(f.onImu(imu(100)), Check::Late);
  EXPECT_EQ(f.onImu(imu(60)), Check::Late);
  EXPECT_EQ(f.stampUs(), at(100));
  // 飞控重启后时间从头数。跳回去的第一帧就接上，不等时间追到原来的地方。
  auto z = imu(0);
  z.stamp_us = 3000000;
  EXPECT_EQ(f.onImu(z), Check::Gap);
  z.stamp_us += 5000;
  EXPECT_EQ(f.onImu(z), Check::Ok);
  EXPECT_TRUE(f.estimate().attitude_valid);
  EXPECT_EQ(f.estimate().resets, 0u);
}

TEST(Estimator, ClippedAccelKeepsGyro)
{
  // 磕碰时加计读数作废，陀螺仍是好的。0.5 s 内转 0.3 rad，姿态应跟上。
  AuvEskf f(settings());
  auto first = imu(0);
  first.accel_valid = false;
  EXPECT_EQ(f.onImu(first), Check::Waiting); // 第一帧要靠重力定倾角
  EXPECT_FALSE(f.running());
  rest(f, 1, 400);
  for (int i = 401; i <= 500; ++i)
  {
    auto z = imu(i);
    z.gyro_frd_rad_s.x() = .6;
    z.accel_frd_m_s2 = Vec3(150, -150, 40);
    z.accel_valid = false;
    ASSERT_EQ(f.onImu(z), Check::Clipped);
    ASSERT_TRUE(f.estimate().attitude_valid);
  }
  EXPECT_LT(tiltErrorDeg(f, Eigen::Quaterniond(Eigen::AngleAxisd(.3, Vec3::UnitX()))), .1);
}

TEST(Estimator, RecalibrationForgetsOnlyThatBias)
{
  const Vec3 bias(.003, -.002, .004);
  const auto cfg = settings();
  AuvEskf f(cfg);
  for (int i = 0; i <= 1100; ++i)
  {
    auto z = imu(i);
    z.gyro_frd_rad_s = bias;
    f.onImu(z);
  }
  ASSERT_TRUE(f.estimate().bias_learned);
  const auto before = f.estimate().q_local_frd;
  const double accel_bias_variance = f.covariance()(14, 14);
  // 飞控校准后读数已经是零。旧零偏还在的话，角速度会多出一个 -bias。
  auto z = imu(1101);
  z.gyro_calibration = 1;
  ASSERT_EQ(f.onImu(z), Check::Ok);
  EXPECT_LT(f.estimate().omega_frd_rad_s.norm(), 1e-6);
  EXPECT_LT(f.estimate().q_local_frd.angularDistance(before), 1e-4);
  EXPECT_FALSE(f.estimate().bias_learned);
  EXPECT_NEAR(f.covariance()(9, 9), cfg.initial_variance[3], 1e-6);
  EXPECT_NEAR(f.covariance()(14, 14), accel_bias_variance, 1e-4); // 远小于重置后的初值
  z.stamp_us = at(1102);
  z.accel_calibration = 1;
  ASSERT_EQ(f.onImu(z), Check::Ok);
  EXPECT_NEAR(f.covariance()(12, 12), cfg.initial_variance[4], 1e-6);
  EXPECT_LT(f.estimate().q_local_frd.angularDistance(before), 1e-4);
}

TEST(Estimator, TiltErrorIsPulledBackByGravity)
{
  // 陀螺凭空多出 0.2 rad/s、持续 0.5 s，积分出 5.7° 的假倾角。之后静止，重力应把它拉回来。
  AuvEskf f(settings());
  rest(f, 0, 400);
  for (int i = 401; i <= 500; ++i)
  {
    auto z = imu(i);
    z.gyro_frd_rad_s.y() = .2;
    ASSERT_EQ(f.onImu(z), Check::Ok);
  }
  const Eigen::Quaterniond level = Eigen::Quaterniond::Identity();
  const double wrong = tiltErrorDeg(f, level);
  EXPECT_GT(wrong, 3.);
  rest(f, 501, 501 + 20 * 200);
  EXPECT_LT(tiltErrorDeg(f, level), 1.);
}

TEST(Estimator, RealPitchRotationIsPreserved)
{
  // 真实俯仰 0.2 rad/s 转 1 s 后停住，重力方向与姿态一致，不能被拉回水平。
  AuvEskf f(settings());
  rest(f, 0, 9);
  for (int i = 10; i < 310; ++i)
  {
    auto s = imu(i);
    const double pitch = std::min(i - 9, 200) * .001;
    s.gyro_frd_rad_s.y() = i < 210 ? .2 : 0.;
    s.accel_frd_m_s2 = Eigen::AngleAxisd(-pitch, Vec3::UnitY()) * Vec3(0, 0, -9.81);
    ASSERT_EQ(f.onImu(s), Check::Ok);
  }
  const auto z = f.estimate();
  EXPECT_GT(z.diagnostics.accept_tilt, 0u);
  EXPECT_LT(z.q_local_frd.angularDistance(Eigen::Quaterniond(Eigen::AngleAxisd(.2, Vec3::UnitY()))),
            .002);
}

TEST(Estimator, DepthIsAtTheOriginNotTheProbe)
{
  // 原点在水面，探头在它下方 20 cm，读数 0.2 m。杆臂只应扣一次。
  auto cfg = settings();
  cfg.pressure_arm_frd_m.z() = .2;
  AuvEskf f(cfg);
  EXPECT_EQ(f.onDepth({at(0), .2, 1e-4}), Check::Waiting);
  rest(f, 0, 9);
  ASSERT_EQ(f.onDepth({at(10), .2, 1e-4}), Check::Ok);
  rest(f, 10, 10);
  ASSERT_TRUE(f.estimate().depth_valid);
  EXPECT_NEAR(f.estimate().depth_m, 0, 1e-12);
}

TEST(Estimator, TenRejectsInARowFollowTheProbe)
{
  // 20 Hz 水压。先在 0 m 稳定，再一直报 4 m。前 9 次拒收，第 10 次改以探头为准。
  // 全程不到 1 s，深度和姿态都不应失效。
  AuvEskf f(settings());
  int step = 0;
  auto pressure = [&](double depth)
  {
    rest(f, step + 1, step + 10);
    step += 10;
    ASSERT_EQ(f.onDepth({at(step), depth, 1e-4}), Check::Ok);
    ASSERT_TRUE(f.estimate().attitude_valid);
    ASSERT_TRUE(f.estimate().depth_valid);
  };
  rest(f, 0, 0);
  for (int i = 0; i < 40; ++i)
  {
    pressure(0.);
  }
  for (int i = 0; i < 9; ++i)
  {
    pressure(4.);
  }
  EXPECT_NEAR(f.estimate().depth_m, 0., .01);
  pressure(0.); // 中间来一次正常的，重新数起
  for (int i = 0; i < 9; ++i)
  {
    pressure(4.);
  }
  EXPECT_NEAR(f.estimate().depth_m, 0., .01);
  EXPECT_EQ(f.estimate().diagnostics.depth_reset_count, 0u);
  pressure(4.);
  EXPECT_NEAR(f.estimate().depth_m, 4., 1e-9);
  EXPECT_EQ(f.estimate().diagnostics.depth_reset_count, 1u);
  pressure(4.);
  EXPECT_NEAR(f.estimate().depth_m, 4., 1e-6);
  EXPECT_LT(tiltErrorDeg(f, Eigen::Quaterniond::Identity()), 1e-6);
  EXPECT_EQ(Eigen::LLT<ug_ekf::Mat15>(f.covariance()).info(), Eigen::Success);
}

TEST(Estimator, PressureInsideAMissingPeriod)
{
  // 第 10 帧丢失，水压采样恰好落在它前面。压力按时到和晚到，结果必须相同。
  AuvEskf ordered(settings()), delayed(settings());
  rest(ordered, 0, 9);
  rest(delayed, 0, 9);
  const DepthSample depth{at(11) - 8860, 0.016, 0.0025};
  ASSERT_EQ(ordered.onDepth(depth), Check::Ok);
  for (int i = 11; i <= 14; ++i)
  {
    auto sample = imu(i);
    sample.gyro_frd_rad_s.y() = 0.25;
    ASSERT_EQ(ordered.onImu(sample), Check::Ok);
    ASSERT_EQ(delayed.onImu(sample), Check::Ok);
  }
  ASSERT_EQ(delayed.onDepth(depth), Check::Ok);
  const auto a = ordered.estimate();
  const auto b = delayed.estimate();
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
  // 同一批水压和 DVL，一次按时到，一次等 IMU 走完再倒着到。重力校正也要按当时的时刻重做。
  AuvEskf forward(settings()), late(settings());
  rest(forward, 0, 9);
  rest(late, 0, 9);
  const DepthSample z{at(20) + 2500, 0.08, .0025};
  const DvlSample v = bottomSpeed(z.stamp_us, Vec3(.03, -.04, .01));
  const DepthSample next{at(24), .085, .0025};
  forward.onDepth(z);
  forward.onDvl(v);
  forward.onDepth(next);
  for (int i = 10; i <= 45; ++i)
  {
    auto s = imu(i);
    s.gyro_frd_rad_s.y() = .015;
    ASSERT_EQ(forward.onImu(s), Check::Ok);
    ASSERT_EQ(late.onImu(s), Check::Ok);
  }
  ASSERT_EQ(late.onDepth(next), Check::Ok);
  ASSERT_EQ(late.onDvl(v), Check::Ok);
  ASSERT_EQ(late.onDepth(z), Check::Ok);
  const auto a = forward.estimate();
  const auto b = late.estimate();
  EXPECT_GT(b.replayed_steps, 0u);
  EXPECT_EQ(b.diagnostics.accept_tilt, a.diagnostics.accept_tilt);
  EXPECT_EQ(b.diagnostics.accept_depth, 2u);
  EXPECT_EQ(b.diagnostics.accept_dvl, 1u);
  EXPECT_TRUE(a.velocity_frd_m_s.isApprox(b.velocity_frd_m_s, 1e-10));
  EXPECT_NEAR(a.depth_m, b.depth_m, 1e-10);
  EXPECT_LT(a.q_local_frd.angularDistance(b.q_local_frd), 1e-10);
  EXPECT_TRUE(forward.covariance().isApprox(late.covariance(), 1e-10));
  EXPECT_EQ(Eigen::LLT<ug_ekf::Mat15>(late.covariance()).info(), Eigen::Success);
  // 早于 300 ms 历史，或比最新 IMU 晚 300 ms 以上的，没法重算，只丢这一条。
  rest(late, 46, 150);
  EXPECT_EQ(late.onDepth(z), Check::Late);
  EXPECT_EQ(late.onDepth({at(250), 0, .1}), Check::Late);
  EXPECT_TRUE(late.estimate().attitude_valid);
}

TEST(Estimator, DepthUsesDvlStateAtSampleTimeEvenOnReplay)
{
  // 探头在前方 25 cm，深度与俯仰直接相关。只有采样那一刻有可用的对底速度，才允许深度改姿态。
  // mode 0 没有 DVL，1 恰好在有效期内，2 刚过有效期。
  for (int mode = 0; mode < 3; ++mode)
  {
    SCOPED_TRACE(mode);
    auto cfg = settings();
    cfg.pressure_arm_frd_m = Vec3(.25, 0, 0);
    cfg.dvl_timeout_us = 50000;
    AuvEskf ordered(cfg), delayed(cfg);
    rest(ordered, 0, 9);
    rest(delayed, 0, 9);
    const DepthSample depth{at(30), .10, .0025};
    if (mode != 0)
    {
      const auto lock = bottomSpeed(at(mode == 1 ? 20 : 19), Vec3::Zero());
      ASSERT_EQ(ordered.onDvl(lock), Check::Ok);
      ASSERT_EQ(delayed.onDvl(lock), Check::Ok);
    }
    ASSERT_EQ(ordered.onDepth(depth), Check::Ok);
    rest(ordered, 10, 35);
    rest(delayed, 10, 35);
    ASSERT_TRUE(ordered.estimate().depth_valid);
    EXPECT_EQ(tiltErrorDeg(ordered, Eigen::Quaterniond::Identity()) > 1e-6, mode == 1);
    // 压力晚到时 DVL 已经重新锁底，仍要按采样那一刻处理。
    const auto relock = bottomSpeed(at(34), Vec3::Zero());
    ASSERT_EQ(ordered.onDvl(relock), Check::Ok);
    ASSERT_EQ(delayed.onDvl(relock), Check::Ok);
    ASSERT_EQ(delayed.onDepth(depth), Check::Ok);
    const auto a = ordered.estimate();
    const auto b = delayed.estimate();
    EXPECT_EQ(b.diagnostics.accept_depth, 1u);
    EXPECT_TRUE(b.velocity_valid);
    EXPECT_LT(a.q_local_frd.angularDistance(b.q_local_frd), 1e-12);
    EXPECT_NEAR(a.depth_m, b.depth_m, 1e-12);
    EXPECT_TRUE(ordered.covariance().isApprox(delayed.covariance(), 1e-12));
  }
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

TEST(Estimator, DvlArmAndSingleBadFrame)
{
  // 绕艇原点转动，前方 20 cm 的 DVL 测到向右 0.1 m/s，原点速度应为零。
  auto cfg = settings();
  cfg.dvl_arm_frd_m = Vec3(.2, 0, 0);
  AuvEskf f(cfg);
  rest(f, 0, 9);
  auto turn = [&](int i)
  {
    auto s = imu(i);
    s.gyro_frd_rad_s.z() = .5;
    return s;
  };
  for (int i = 10; i <= 60; ++i)
  {
    // 第 40 帧是 100 m/s 的野值，只丢它自己，前后的速度一直有效。
    ASSERT_EQ(f.onImu(turn(i)), Check::Ok);
    ASSERT_EQ(f.onDvl(bottomSpeed(at(i), Vec3(i == 40 ? 100. : 0., .1, 0))), Check::Ok);
    ASSERT_TRUE(f.estimate().velocity_valid);
    ASSERT_LT(f.estimate().velocity_frd_m_s.norm(), 2e-3);
  }
  EXPECT_EQ(f.estimate().diagnostics.reject_dvl, 1u);
  // 0.5 s 没有可用的才无效。恢复后的第一帧就有效。
  for (int i = 61; i <= 160; ++i)
  {
    ASSERT_EQ(f.onImu(turn(i)), Check::Ok);
    ASSERT_TRUE(f.estimate().velocity_valid);
  }
  ASSERT_EQ(f.onImu(turn(161)), Check::Ok);
  EXPECT_FALSE(f.estimate().velocity_valid);
  EXPECT_FALSE(f.estimate().velocity_frd_m_s.allFinite());
  ASSERT_EQ(f.onDvl(bottomSpeed(at(161), Vec3(0, .1, 0))), Check::Ok);
  EXPECT_TRUE(f.estimate().velocity_valid);
}

TEST(Estimator, FirstDvlAfterTwoMinutesGivesMeasuredSpeed)
{
  // 加计有 0.05 m/s² 的水平零偏，两分钟没有对底速度。第一帧 DVL 报前进 0.8 m/s，
  // 速度应直接等于测量，姿态不跟着跳。
  AuvEskf f(settings());
  int i = 0;
  for (; i <= 24000; ++i)
  {
    auto z = imu(i);
    z.accel_frd_m_s2.x() += .05;
    f.onImu(z);
  }
  const auto before = f.estimate().q_local_frd;
  const Vec3 speed(.8, 0, 0);
  ASSERT_EQ(f.onDvl(bottomSpeed(at(i - 1), speed)), Check::Ok);
  ASSERT_TRUE(f.estimate().velocity_valid);
  EXPECT_LT((f.estimate().velocity_frd_m_s - speed).norm(), .01);
  EXPECT_LT(f.estimate().q_local_frd.angularDistance(before), .1 * degree);
  EXPECT_EQ(Eigen::LLT<ug_ekf::Mat15>(f.covariance()).info(), Eigen::Success);
}
} // namespace
} // namespace rov_auv2
