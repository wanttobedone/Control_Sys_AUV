#include "rov_auv2_estimation/config.h"
#include <cmath>
#include <gtest/gtest.h>
#include <utility>

namespace rov_auv2
{
namespace
{
RawImu stationary(Time t, std::uint32_t span_us = 5000)
{
  RawImu r;
  r.stamp_us = t;
  r.gyro_dt_us = r.accel_dt_us = span_us;
  r.accel_frd_m_s2.z() = -9.81;
  return r;
}

TEST(Adapter, SeparateIntervalsAndCenters)
{
  Px4SampleAdapter a(AdapterConfig{});
  auto first = stationary(100000);
  first.accel_dt_us = 6000;
  first.accel_relative_us = -1000;
  // 首帧陀螺中点为 97500，加计中点为 96000，需等到 101000 再插值。
  first.accel_frd_m_s2.x() = 1.0;
  EXPECT_TRUE(a.decodeImu(first, 100000).samples.empty());
  auto second = first;
  second.stamp_us += 5000;
  second.accel_frd_m_s2.x() = 6.0;
  auto batch = a.decodeImu(second, 105000);
  ASSERT_EQ(batch.samples.size(), 1u);
  const auto &s = batch.samples[0];
  EXPECT_EQ(s.stamp_us, 100000);
  EXPECT_EQ(s.gyro_dt_us, 5000);
  EXPECT_EQ(s.accel_left_dt_us, 6000);
  EXPECT_EQ(s.accel_left_us, 99000);
  EXPECT_EQ(s.accel_right_us, 104000);
  EXPECT_NEAR(s.accel_frd_m_s2.x(), 2.5, 1e-12);
}

TEST(Adapter, CoverageUsesBothIntegrationWindows)
{
  const auto cfg = loadConfig(AUV2_CONFIG);
  ASSERT_EQ(cfg.adapter.gyro_coverage_tolerance_us, 500);
  ASSERT_EQ(cfg.adapter.imu_short_gap_period_us, 4500);
  ASSERT_EQ(cfg.imu_gap_recovery_us, 2000000);
  // 18:05 同步偏移的最大绝对变化为 432 μs。容差两端都算完整，不能记成补帧。
  for (const Time offset : {-500, -432, 0, 432, 500})
  {
    Px4SampleAdapter a(cfg.adapter);
    a.decodeImu(stationary(100000, 4500), 100000);
    const auto next = stationary(104500 + offset, 4500);
    const auto batch = a.decodeImu(next, next.stamp_us, true);
    EXPECT_FALSE(batch.discontinuity);
    EXPECT_EQ(batch.missing_us, 0);
  }
  // 12 月 17 日包中有约 9 ms 的完整陀螺积分，加计积分长度可以不同。
  Px4SampleAdapter a(cfg.adapter);
  a.decodeImu(stationary(100000, 4500), 100000);
  auto long_step = stationary(109000, 9000);
  long_step.accel_dt_us = 7500;
  auto full = a.decodeImu(long_step, 109000, true);
  EXPECT_FALSE(full.discontinuity);
  EXPECT_EQ(full.missing_us, 0);

  // 复现 12 月 23 日 18:05 两个实测陀螺间隔和积分长度，另配 4996 μs 加计窗口。
  // 9 ms 左右的间隔仅覆盖了一半。保留原始时间与积分长度，等真实加计右端点。
  for (const auto &pair : {std::pair<Time, unsigned>{8941, 4455}, {9481, 4546}})
  {
    Px4SampleAdapter b(cfg.adapter);
    b.decodeImu(stationary(100000, 4500), 100000);
    auto next = stationary(100000 + pair.first, pair.second);
    next.accel_dt_us = 4996;
    auto batch = b.decodeImu(next, next.stamp_us, true);
    EXPECT_FALSE(batch.discontinuity);
    EXPECT_EQ(batch.missing_us, pair.first - pair.second);
    EXPECT_TRUE(batch.samples.empty());
    auto right = stationary(next.stamp_us + 4500, 4500);
    batch = b.decodeImu(right, right.stamp_us, true);
    ASSERT_FALSE(batch.samples.empty());
    EXPECT_EQ(batch.missing_us, 0);
    EXPECT_EQ(batch.samples.front().stamp_us, next.stamp_us);
    EXPECT_EQ(batch.samples.front().gyro_dt_us, pair.second);
    EXPECT_EQ(batch.samples.front().accel_right_us, right.stamp_us);
  }
}

TEST(Adapter, ShortGapCannotMaskBadWindows)
{
  // 间隔减本帧积分长度。负向重叠、略超容差、双帧缺口都不属于单帧。
  for (const Time step : {500, 3999, 5001, 8499, 9501, 13500, 20001})
  {
    SCOPED_TRACE(step);
    Px4SampleAdapter a(AdapterConfig{});
    a.decodeImu(stationary(100000, 4500), 100000);
    const auto bad = stationary(100000 + step, 4500);
    EXPECT_EQ(a.decodeImu(bad, bad.stamp_us, true).check, Check::Gap);
  }
  // 旧包同时含约 4.5、6、7.5 和 9 ms 的积分。即便两路覆盖都正好缺 4.5 ms，
  // 若缺口任一侧本身是长积分，仍按中断处理，不能仅凭残差认定是孤立短帧。
  for (const unsigned span : {5956u, 7501u, 9000u})
  {
    for (bool long_before : {false, true})
    {
      Px4SampleAdapter a(AdapterConfig{});
      a.decodeImu(stationary(100000, long_before ? span : 4500), 100000);
      const unsigned next_span = long_before ? 4500 : span;
      const auto after = stationary(100000 + 4500 + next_span, next_span);
      EXPECT_EQ(a.decodeImu(after, after.stamp_us, true).check, Check::Gap);
    }
  }
  // 只有陀螺或只有加计缺一个周期，以及两者缺口明显不一致，都要求静止重对齐。
  for (const auto &lengths : {std::pair<unsigned, unsigned>{4500, 9000}, {9000, 4500}, {4500, 900}})
  {
    Px4SampleAdapter a(AdapterConfig{});
    a.decodeImu(stationary(100000, 4500), 100000);
    auto bad = stationary(109000, lengths.first);
    bad.accel_dt_us = lengths.second;
    EXPECT_TRUE(a.decodeImu(bad, 109000, true).discontinuity);
  }
  Px4SampleAdapter a(AdapterConfig{});
  a.decodeImu(stationary(100000, 4500), 100000);
  auto clipped = stationary(109000, 4500);
  clipped.accel_clip = 1;
  EXPECT_EQ(a.decodeImu(clipped, 109000, true).check, Check::Clipped);
  a.decodeImu(stationary(120000, 4500), 120000);
  auto changed = stationary(129000, 4500);
  changed.gyro_calibration = 2;
  EXPECT_EQ(a.decodeImu(changed, 129000, true).check, Check::Recalibrated);
}

TEST(Adapter, BrokenCoverageCalibrationAndClipping)
{
  Px4SampleAdapter a(AdapterConfig{});
  auto in = stationary(100000);
  ASSERT_EQ(a.decodeImu(in, 100100).samples.size(), 1u);
  EXPECT_EQ(a.decodeImu(in, 100200).check, Check::Late);
  in.stamp_us += 10000;
  EXPECT_EQ(a.decodeImu(in, 110100).check, Check::Gap);
  in.accel_relative_us = INT32_MAX;
  EXPECT_EQ(a.decodeImu(in, 110100).check, Check::Invalid);
  in = stationary(120000);
  in.gyro_clip = 1;
  EXPECT_EQ(a.decodeImu(in, 120100).check, Check::Clipped);
  in = stationary(125000);
  a.decodeImu(in, 125100);
  in.stamp_us += 5000;
  in.accel_calibration = 1;
  EXPECT_EQ(a.decodeImu(in, 130100).check, Check::Recalibrated);
  in.gyro_frd_rad_s.x() = kInvalid;
  EXPECT_EQ(a.decodeImu(in, 130100).check, Check::Invalid);
  EXPECT_EQ(a.decodeImu(stationary(1000000), 2000000).check, Check::Stale);
}

class Pressure : public testing::Test
{
protected:
  static AdapterConfig synthetic()
  {
    auto config = AdapterConfig{};
    config.water_id = 42;
    return config;
  }
  AdapterConfig cfg = synthetic();
  Px4SampleAdapter a{cfg};
  RawBaro r{1, 1002000, 1000000, 42, true, 101325, 20.0, 2};

  BaroResult send()
  {
    auto result = a.decodePressure(r, r.stamp_us, 0.0025);
    r.stamp_us += 10000;
    r.sample_us += 10000;
    return result;
  }

  void selectAir()
  {
    ASSERT_EQ(a.observeAir(cfg.air_id, 990000, 995000), Check::Ok);
    EXPECT_DOUBLE_EQ(a.surfacePa(), 101300.0);
  }
};

TEST_F(Pressure, FirstExternalSampleUsesFixedPressure)
{
  // 即使没有取过零点也能换算，缺空气选源时仍然禁止输出。
  EXPECT_EQ(send().check, Check::AirSelection);
  selectAir();
  const auto first = send();
  ASSERT_TRUE(first.sample);
  EXPECT_NEAR(first.sample->depth_m, 25.0 / 9810.0, 1e-12);
  r.device_id = cfg.air_id;
  EXPECT_FALSE(send().sample);
  EXPECT_EQ(a.observeAir(42, r.sample_us, r.stamp_us), Check::AirSelection);
  r.device_id = 42;
  EXPECT_EQ(send().check, Check::AirSelection);
}

TEST_F(Pressure, PressureDifferenceAndInstanceOrder)
{
  // 反转发布顺序，外压现在是实例 0。取 1000 kg/m³ 的淡水，水面压不为零。
  r.instance = 0;
  selectAir();
  for (double h : {0.1, 0.2, 0.0, -0.05})
  {
    r.pressure_pa = 101300 + 9810 * h;
    const auto z = send();
    ASSERT_TRUE(z.sample);
    EXPECT_NEAR(z.sample->depth_m, h, 1e-12);
  }
  r.instance = 1;
  EXPECT_EQ(send().check, Check::SourceConflict);
  EXPECT_DOUBLE_EQ(a.surfacePa(), 101300.0);
}

TEST_F(Pressure, AirSelectionChangeCannotRenewOldPressure)
{
  selectAir();
  const auto old = r;
  ASSERT_TRUE(send().sample);
  EXPECT_EQ(a.observeAir(42, 1005000, 1005000), Check::AirSelection);
  EXPECT_EQ(a.observeAir(cfg.air_id, 1006000, 1006000), Check::Ok);
  EXPECT_EQ(a.decodePressure(old, 1007000, .0025).check, Check::Late);
  EXPECT_TRUE(send().sample);
}

TEST_F(Pressure, SixFieldsAndBusFault)
{
  r.is_external.reset();
  selectAir();
  ASSERT_TRUE(send().sample);
  r.error_count = 3;
  EXPECT_EQ(send().check, Check::ErrorIncrease);
  EXPECT_EQ(send().check, Check::Ok);
  r.error_count = 0;
  EXPECT_EQ(send().check, Check::CounterReset);
  EXPECT_EQ(send().check, Check::Ok);
}

TEST_F(Pressure, SourceAndTimestampFaults)
{
  selectAir();
  const auto good = r;
  EXPECT_TRUE(send().sample);
  EXPECT_EQ(a.decodePressure(good, r.stamp_us, 0.0025).check, Check::Late);
  r.temperature_c = kInvalid;
  EXPECT_EQ(send().check, Check::Invalid);
  r.temperature_c = 20;
  r.stamp_us += 127000000;
  // 同步偏移让原本缺失的采样时间也变成非零值，仍须检查测量年龄。
  a.observeAir(cfg.air_id, r.stamp_us, r.stamp_us);
  EXPECT_EQ(send().check, Check::Stale);
  r.sample_us = r.stamp_us - 5000;
  r.is_external = false;
  EXPECT_EQ(send().check, Check::SourceConflict);
  r.is_external = true;
  EXPECT_EQ(send().check, Check::Ok);
}

TEST_F(Pressure, RepeatedSamplesAtDepthNeverBecomeSurface)
{
  // 5 m 时约 150 kPa，高于旧水面初筛上限。仅检查感压面换算，不假定 ESKF 已完成对齐。
  selectAir();
  r.pressure_pa = 101300.0 + 5.0 * 9810.0;
  for (int i = 0; i < 30; ++i)
  {
    const auto z = send();
    ASSERT_TRUE(z.sample);
    EXPECT_NEAR(z.sample->depth_m, 5.0, 1e-12);
  }
  Px4SampleAdapter restarted{cfg};
  restarted.observeAir(cfg.air_id, r.sample_us, r.stamp_us);
  const auto z = restarted.decodePressure(r, r.stamp_us, 0.0025);
  ASSERT_TRUE(z.sample);
  EXPECT_NEAR(z.sample->depth_m, 5.0, 1e-12);
}

TEST_F(Pressure, RejectBadScaleAndNonFinite)
{
  selectAir();
  for (double invalid : {9943.0, 0.0, 3000001.0, kInvalid})
  {
    r.pressure_pa = invalid;
    EXPECT_EQ(send().check, Check::Invalid);
  }
  r.pressure_pa = 101300;
  const auto z = send();
  ASSERT_TRUE(z.sample);
  EXPECT_DOUBLE_EQ(z.sample->depth_m, 0.0);
}

TEST_F(Pressure, AirSilenceAndBusErrorKeepReference)
{
  selectAir();
  r.pressure_pa = 102281;
  ASSERT_TRUE(send().sample);
  r.stamp_us += 900000;
  r.sample_us += 900000;
  EXPECT_EQ(send().check, Check::AirSelection);
  a.observeAir(cfg.air_id, r.sample_us, r.stamp_us);
  ASSERT_TRUE(send().sample);
  ++r.error_count;
  EXPECT_EQ(send().check, Check::ErrorIncrease);
  const auto after = send();
  ASSERT_TRUE(after.sample);
  EXPECT_NEAR(after.sample->depth_m, 0.1, 1e-12);
}

TEST_F(Pressure, FiveHertzIsNotAStaleSample)
{
  // 相邻样本相隔 200 ms，但每帧到达时只过了 2 ms。两者不能混用。
  selectAir();
  ASSERT_TRUE(send().sample);
  r.stamp_us += 190000;
  r.sample_us += 190000;
  EXPECT_EQ(send().check, Check::Ok);
  EXPECT_EQ(a.decodePressure(r, r.stamp_us + 200000, 0.0025).check, Check::Stale);
}

TEST(Adapter, DvlRotationAndValidity)
{
  Px4SampleAdapter a(AdapterConfig{});
  const Vec3 v(1, 0, 0);
  const Mat3 cov = Vec3(1, 2, 3).asDiagonal();
  const Mat3 rotation = Eigen::AngleAxisd(std::acos(-1.0) / 2, Vec3::UnitZ()).toRotationMatrix();
  DvlSample z;
  EXPECT_EQ(a.decodeDvl(500, 600, true, v, cov, rotation, z), Check::Ok);
  EXPECT_TRUE(z.velocity_frd_m_s.isApprox(Vec3::UnitY()));
  EXPECT_NEAR(z.covariance_frd(0, 0), 2.0, 1e-12);
  EXPECT_EQ(a.decodeDvl(500, 600, true, v, -cov, rotation, z), Check::Invalid);
  EXPECT_EQ(a.decodeDvl(500, 600, true, v, cov, -rotation, z), Check::Invalid);
  EXPECT_EQ(a.decodeDvl(500, 600, false, v, cov, rotation, z), Check::LostLock);
  EXPECT_FALSE(z.bottom_lock);
}

TEST(Session, MissingStatusNoStateAndClockReset)
{
  auto cfg = loadConfig(AUV2_CONFIG);
  cfg.estimator.alignment_samples = 4;
  cfg.estimator.alignment_duration_us = 0;
  EstimationSession run(cfg);
  EXPECT_DOUBLE_EQ(run.surfacePa(), 101300.0);
  EXPECT_FALSE(run.locked(100000));
  EXPECT_EQ(run.onImu(stationary(100000), 100000), Check::Waiting);
  run.onStatus(101000, true, 101000);
  for (Time t = 105000; t <= 135000; t += 5000)
  {
    run.onImu(stationary(t), t);
  }
  const auto snap = run.estimate(135000);
  EXPECT_TRUE(snap.attitude_valid);
  EXPECT_FALSE(snap.depth_valid);
  EXPECT_FALSE(snap.xy_valid);
  EXPECT_TRUE(std::isnan(snap.depth_m));
  EXPECT_FALSE(run.estimate(2000000).attitude_valid);
  EXPECT_FALSE(run.locked(2000000));
  run.onStatus(2010000, true, 2010000);
  EXPECT_FALSE(run.estimate(10000).attitude_valid);
  EXPECT_EQ(run.counts().clock_resets, 1u);
  EXPECT_FALSE(run.locked(10000));
  run.onStatus(20000, true, 20000);
  run.onStatus(21000, false, 21000);
  EXPECT_FALSE(run.locked(21000));
  EXPECT_EQ(run.counts().armed_reports, 1u);
}

TEST(Session, ClockStartAndLossCountOnlyRealTransitions)
{
  EstimationSession s(loadConfig(AUV2_CONFIG));
  for (int i = 0; i < 25; ++i)
  {
    EXPECT_FALSE(s.estimate(0).attitude_valid);
  }
  EXPECT_EQ(s.counts().clock_resets, 0u);
  ASSERT_EQ(s.onStatus(100000, true, 100000), Check::Ok);
  EXPECT_TRUE(s.locked(100000));
  s.estimate(0);
  s.estimate(0);
  EXPECT_EQ(s.counts().clock_resets, 1u);
  EXPECT_FALSE(s.locked(100000));
  EXPECT_FALSE(s.estimate(110000).attitude_valid);
}

TEST(Session, UnconfiguredPressureRemainsObservable)
{
  auto cfg = loadConfig(AUV2_CONFIG);
  EXPECT_EQ(cfg.adapter.water_id, 5142033u); // 本艇配置采用实机核对过的外压探头
  cfg.adapter.water_id = 0;                  // 本用例检查未选外压源时的行为
  EstimationSession r(cfg);
  r.onStatus(500000, true, 500000);
  RawBaro sample{1, 503000, 502000, 42, true, 101325, 20.0, 2};
  EXPECT_EQ(r.onPressure(sample, 504000), Check::Unconfigured);
  EXPECT_EQ(r.pressureSources()[0].packets, 0u);
  const auto &d = r.pressureSources()[1];
  EXPECT_EQ(d.last.device_id, 42u);
  EXPECT_EQ(d.error_increase, 0u);
  EXPECT_EQ(d.received_us, 504000);
  sample.error_count = 4;
  r.onPressure(sample, 505000);
  EXPECT_EQ(d.error_increase, 2u);
  sample.error_count = 0;
  r.onPressure(sample, 506000);
  EXPECT_TRUE(d.counter_reset);
  EXPECT_DOUBLE_EQ(r.surfacePa(), 101300.0);
  EXPECT_FALSE(r.estimate(510000).depth_valid);
  r.invalidateSource();
  EXPECT_EQ(d.packets, 0u);
}

TEST(Session, StaleArmedDoesNotEraseAlignedStateAndSourceResetStillInvalidates)
{
  auto cfg = loadConfig(AUV2_CONFIG);
  cfg.estimator.alignment_samples = 2;
  cfg.estimator.alignment_duration_us = 0;
  EstimationSession r(cfg);
  r.onStatus(500000, true, 500000);
  r.onImu(stationary(505000), 505000);
  r.onImu(stationary(510000), 510000);
  EXPECT_TRUE(r.estimate(510000).attitude_valid);
  r.onStatus(490000, false, 511000);
  EXPECT_FALSE(r.locked(511000));
  EXPECT_FALSE(r.statusFresh(511000));
  EXPECT_EQ(r.onStatus(500000, true, 512000), Check::Late);
  EXPECT_EQ(r.onStatus(520000, true, 520000), Check::Ok);
  EXPECT_TRUE(r.estimate(520000).attitude_valid);
  EXPECT_EQ(r.estimate(520000).resets, 0u);
  // IMU 仍须逐步连续覆盖，与是否收到状态无关。
  r.onImu(stationary(515000), 520000);
  r.onImu(stationary(520000), 520000);
  r.onImu(stationary(525000), 525000);
  r.onImu(stationary(530000), 530000);
  EXPECT_TRUE(r.estimate(530000).attitude_valid);
  EXPECT_EQ(r.onImu(stationary(100000), 535000), Check::Stale);
  EXPECT_FALSE(r.estimate(535000).attitude_valid);
  r.invalidateSource();
  EXPECT_FALSE(r.locked(535000));
}

TEST(Session, TiltRecoveryRequiresContinuousDisarmedQuietTime)
{
  // 两类输入用相同的出厂门限。0.2 s 内人为多积了 2°，或真实水平加速
  // 0.343 m/s²。二者在静止姿态附近给出近乎相同的比力方向差。
  enum class Case { Rest, Armed, Unknown, Interrupted, Jolt, Acceleration, LargeError, Bias };
  for (const auto mode : {Case::Rest, Case::Armed, Case::Unknown, Case::Interrupted,
                          Case::Jolt, Case::Acceleration, Case::LargeError, Case::Bias})
  {
    auto cfg = loadConfig(AUV2_CONFIG);
    cfg.estimator.alignment_samples = 10;
    cfg.estimator.alignment_duration_us = 0;
    EstimationSession s(cfg);
    for (int i = 0; i <= 2050; ++i)
    {
      const Time t = 1000000 + Time(i) * 5000;
      const bool accel = mode == Case::Acceleration;
      if (i == 0 || (mode != Case::Unknown && (i % 40 == 0 || i == 10)))
      {
        const bool locked = i < 10 || (mode != Case::Armed && !accel &&
                                       !(mode == Case::Interrupted && i == 600));
        ASSERT_EQ(s.onStatus(t, locked, t), Check::Ok);
      }
      auto sample = stationary(t);
      if (mode == Case::Bias)
      {
        // 对齐学得 0.029 rad/s，随后交替加减 0.002 rad/s。原始值会反复
        // 越过 0.03，但去偏后角速率始终很小，不应打断静止纠偏计时。
        sample.gyro_frd_rad_s.x() = .029 + (i < 10 ? 0. : (i % 2 ? .002 : -.002));
      }
      if (i >= 10 && i < 50 && !accel)
      {
        const double deg = mode == Case::LargeError ? 5. : 2.;
        sample.gyro_frd_rad_s.y() = deg * std::acos(-1.) / (180. * .2);
      }
      if (i >= 50 && accel)
      {
        sample.accel_frd_m_s2.x() = .343;
      }
      if (i == 610 && mode == Case::Jolt)
      {
        sample.accel_frd_m_s2.z() += .2;
      }
      s.onImu(sample, t);
      if (i < 10)
      {
        continue;
      }
      const auto z = s.estimate(t);
      ASSERT_TRUE(z.attitude_valid);
      ASSERT_EQ(z.resets, 0u);
      if (i < 650 || ((mode == Case::Interrupted || mode == Case::Jolt) && i < 1200))
      {
        ASSERT_EQ(z.tilt_weak_updates, 0u);
      }
      if (i == 2050)
      {
        const bool recover = mode == Case::Rest || mode == Case::Interrupted ||
                             mode == Case::Jolt || mode == Case::Bias;
        const auto angle = z.q_local_frd.angularDistance(Eigen::Quaterniond::Identity()) *
                           180. / std::acos(-1.);
        EXPECT_EQ(z.tilt_weak_updates > 0, recover);
        EXPECT_EQ(z.tilt_degraded, !recover);
        const double expected = recover || accel ? 0. : (mode == Case::LargeError ? 5. : 2.);
        EXPECT_NEAR(angle, expected, .10);
        std::cout << "tilt," << static_cast<int>(mode) << ',' << angle << ','
                  << z.tilt_weak_updates << ',' << z.tilt_degraded << '\n';
      }
    }
  }
}

TEST(Session, DelayedStatusDistinguishesAlignmentFromNormalArming)
{
  for (const Time armed : {1010000, 1016000})
  {
    SessionConfig cfg;
    cfg.estimator.alignment_samples = 4;
    EstimationSession s(cfg);
    s.onStatus(999000, true, 999000);
    for (Time t = 1000000; t <= 1015000; t += 5000)
    {
      s.onImu(stationary(t), t);
    }
    ASSERT_TRUE(s.estimate(1015000).attitude_valid);
    s.onStatus(armed, false, 1017000);
    EXPECT_EQ(s.estimate(1017000).attitude_valid, armed > 1015000);
  }
}

TEST(Session, LateArmedRevokesOnlyRecentWeakCorrection)
{
  // 在积分产生 2° 误差后持续静止。4.25 s 处满 3 s，解锁报告的采样
  // 时刻略早于这次弱纠偏。两路会话仅改变该报告比 IMU 晚到 60 ms 这一点。
  auto cfg = loadConfig(AUV2_CONFIG);
  cfg.estimator.alignment_samples = 10;
  cfg.estimator.alignment_duration_us = 0;
  for (const bool known : {true, false})
  {
    EstimationSession ordered(cfg), delayed(cfg);
    constexpr Time stamp = 4240000;
    for (int i = 0; i <= 675; ++i)
    {
      const Time now = 1000000 + Time(i) * 5000;
      if (now < stamp && i % 40 == 0)
      {
        ordered.onStatus(now, true, now);
        delayed.onStatus(now, true, now);
      }
      if (now == stamp)
      {
        ordered.onStatus(stamp, false, now, known);
      }
      if (now == stamp + 60000)
      {
        ASSERT_GT(delayed.estimate(now).tilt_weak_updates, 0u);
        delayed.onStatus(stamp, false, now, known);
      }
      auto sample = stationary(now);
      if (i >= 10 && i < 50)
      {
        sample.gyro_frd_rad_s.y() = 2. * std::acos(-1.) / (180. * .2);
      }
      ordered.onImu(sample, now);
      delayed.onImu(sample, now);
      if (i == 670)
      {
        // 再重放一次压力，撤回的权限不能复活。
        for (auto *session : {&ordered, &delayed})
        {
          session->onAir(cfg.adapter.air_id, now, now);
          const RawBaro r{1, stamp, stamp - 500, cfg.adapter.water_id, true, 101300., 20., 0};
          EXPECT_EQ(session->onPressure(r, now), Check::Ok);
        }
      }
    }
    const auto a = ordered.estimate(4375000);
    const auto b = delayed.estimate(4375000);
    EXPECT_TRUE(a.attitude_valid && b.attitude_valid);
    EXPECT_EQ(b.resets, 0u);
    EXPECT_TRUE(b.tilt_degraded);
    EXPECT_EQ(b.tilt_weak_updates, 0u);
    EXPECT_EQ(a.tilt_motion_skips, b.tilt_motion_skips);
    EXPECT_LT(a.q_local_frd.angularDistance(b.q_local_frd), 1e-10);
  }
}

TEST(Session, LatePressureDoesNotReplaceNewerRawReading)
{
  auto cfg = loadConfig(AUV2_CONFIG);
  EstimationSession s(cfg);
  s.onStatus(1000000, true, 1000000);
  s.onAir(cfg.adapter.air_id, 1000000, 1000000);
  const RawBaro newer{1, 1010000, 1009500, cfg.adapter.water_id, true, 101300., 20., 2};
  const RawBaro older{1, 1005000, 1004500, cfg.adapter.water_id, true, 101200., 20., 1};
  s.onPressure(newer, 1010000);
  EXPECT_EQ(s.onPressure(older, 1015000), Check::Late);
  const auto &p = s.pressureSources()[1];
  EXPECT_EQ(p.packets, 2u);
  EXPECT_EQ(p.last.sample_us, newer.sample_us);
  EXPECT_EQ(p.received_us, 1010000);
  EXPECT_EQ(p.last.error_count, newer.error_count);
  EXPECT_FALSE(p.counter_reset);
}

TEST(Session, ArmedAndUnknownPreserveAlignedSensorsButNeverInitialize)
{
  auto cfg = loadConfig(AUV2_CONFIG);
  cfg.estimator.alignment_samples = 4;
  cfg.estimator.alignment_duration_us = 0;
  cfg.status_timeout_us = 50000;
  cfg.dvl_enabled = true;
  EstimationSession s(cfg);
  s.onStatus(1000000, false, 1000000);
  for (Time t = 1000000; t < 1050000; t += 5000)
  {
    EXPECT_EQ(s.onImu(stationary(t), t), Check::Waiting);
  }
  EXPECT_FALSE(s.estimate(1045000).attitude_valid);
  // 静止对齐后先模拟解锁，随后让状态过期，再恢复上锁。期间同一批传感器不断流。
  s.onStatus(1050000, true, 1050000);
  for (Time t = 1050000; t <= 1250000; t += 5000)
  {
    if (t == 1075000)
    {
      ASSERT_TRUE(s.estimate(t).attitude_valid);
      s.onStatus(t, false, t);
    }
    if (t == 1240000)
    {
      s.onStatus(t, true, t);
    }
    s.onImu(stationary(t), t);
    if (t >= 1080000 && t % 20000 == 0)
    {
      EXPECT_EQ(s.onAir(cfg.adapter.air_id, t, t), Check::Ok);
      const RawBaro baro{1, t, t - 500, cfg.adapter.water_id, true, 101300., 20., 0};
      EXPECT_EQ(s.onPressure(baro, t), Check::Ok);
      EXPECT_EQ(s.onDvl(t, true, Vec3::Zero(), .01 * Mat3::Identity(), t), Check::Ok);
    }
    if (t >= 1075000)
    {
      const auto z = s.estimate(t);
      EXPECT_TRUE(z.attitude_valid);
      EXPECT_EQ(s.locked(t), t >= 1240000);
      EXPECT_EQ(s.statusFresh(t), t <= 1125000 || t >= 1240000);
      EXPECT_EQ(z.resets, 0u);
      if (t >= 1140000)
      {
        EXPECT_TRUE(z.depth_valid);
        EXPECT_TRUE(z.velocity_valid);
      }
    }
  }
  s.onStatus(1251000, false, 1251000, false);
  EXPECT_FALSE(s.statusFresh(1251000));
  EXPECT_TRUE(s.estimate(1251000).attitude_valid);
  // 整段 IMU 超时后即使继续送入静止样本，也不能在解锁中重学零偏。
  s.onStatus(1500000, false, 1500000);
  for (Time t = 1500000; t <= 1540000; t += 5000)
  {
    s.onImu(stationary(t), t);
  }
  EXPECT_FALSE(s.estimate(1540000).attitude_valid);
  EXPECT_EQ(s.estimate(1540000).resets, 1u);
  EXPECT_EQ(s.counts().imu_interruptions_after_alignment, 1u);
}

TEST(Session, StaleBurstCountsOnceAndRequiresRealignment)
{
  SessionConfig cfg;
  cfg.estimator.alignment_samples = 3;
  EstimationSession r(cfg);
  r.onStatus(1000000, true, 1000000);
  for (Time t = 1000000; t <= 1010000; t += 5000)
  {
    r.onImu(stationary(t), t);
  }
  ASSERT_TRUE(r.estimate(1010000).attitude_valid);
  // 接收端时间突然前跳，75 个排队样本均已过期。必须拒绝全部样本且只断一次。
  for (int k = 0; k < 75; ++k)
  {
    EXPECT_EQ(r.onImu(stationary(1015000 + 5000 * k), 1600000 + k), Check::Stale);
  }
  const auto after = r.estimate(1600100);
  EXPECT_EQ(r.counts().imu_interruptions, 1u);
  EXPECT_EQ(r.counts().imu_rejected, 75u);
  EXPECT_EQ(r.counts().stale_imu_packets, 75u);
  EXPECT_EQ(after.resets, 1u);
  EXPECT_FALSE(after.attitude_valid);
  for (int k = 0; k < 3; ++k)
  {
    const Time t = 1610000 + k * 5000;
    r.onImu(stationary(t), t);
    EXPECT_EQ(r.estimate(t).attitude_valid, k == 2);
  }
  EXPECT_EQ(r.counts().last_imu_fault, Check::Stale);
  EXPECT_EQ(r.counts().last_imu_fault_us, 1600074);
  auto clipped = stationary(1625000);
  clipped.gyro_clip = 1;
  r.onImu(clipped, 1625000);
  EXPECT_EQ(r.counts().imu_interruptions, 2u);
  EXPECT_FALSE(r.estimate(1625000).attitude_valid);
}

TEST(Session, OnlyIsolatedGapsAfterAlignment)
{
  auto cfg = loadConfig(AUV2_CONFIG);
  cfg.estimator.alignment_samples = 3;
  cfg.estimator.alignment_duration_us = 0;
  EstimationSession s(cfg);
  s.onStatus(1000000, true, 1000000);
  s.onImu(stationary(1000000), 1000000);
  // 首次对齐前丢包仍然重头收集。启动中断不计入运行中断。
  EXPECT_EQ(s.onImu(stationary(1010000), 1010000), Check::Gap);
  for (Time t = 1015000; t <= 1025000; t += 5000)
  {
    s.onImu(stationary(t), t);
    EXPECT_EQ(s.estimate(t).attitude_valid, t == 1025000);
  }
  EXPECT_EQ(s.counts().imu_interruptions, 1u);
  EXPECT_EQ(s.counts().imu_interruptions_after_alignment, 0u);
  EXPECT_EQ(s.counts().imu_short_gaps, 0u);

  // 实测积分 5 ms，但相邻时刻差 10 ms。零阶保持用 0.4 rad/s 推进 10 ms，
  // 预期绕下轴旋转 0.004 rad，只传入一条实测样本，不增加对齐或传播帧数。
  const auto before = s.counts().imu_steps;
  auto turn = stationary(1035000);
  turn.gyro_frd_rad_s.z() = 0.4;
  ASSERT_EQ(s.onImu(turn, 1035000), Check::Ok);
  const auto state = s.estimate(1035000);
  ASSERT_TRUE(state.attitude_valid);
  const Eigen::Quaterniond expected(Eigen::AngleAxisd(0.004, Vec3::UnitZ()));
  EXPECT_LT(state.q_local_frd.angularDistance(expected), 1e-10);
  EXPECT_TRUE(s.imuDegraded());
  EXPECT_EQ(s.counts().imu_steps, before + 1);
  EXPECT_EQ(s.counts().last_gap_missing_us, 5000);
  EXPECT_EQ(s.counts().last_short_gap_us, 1035000);
  EXPECT_EQ(s.onImu(turn, 1035100), Check::Late);
  EXPECT_EQ(s.counts().imu_short_gaps, 1u);

  // 重复包没有刷新时基。再缺一帧不能连续近似，真正中断后也要保留历史计数。
  EXPECT_EQ(s.onImu(stationary(1045000), 1045000), Check::Gap);
  EXPECT_FALSE(s.estimate(1045000).attitude_valid);
  EXPECT_FALSE(s.imuDegraded());
  EXPECT_EQ(s.counts().imu_interruptions, 2u);
  EXPECT_EQ(s.counts().imu_interruptions_after_alignment, 1u);
  EXPECT_EQ(s.counts().imu_short_gaps, 1u);
  EXPECT_EQ(s.counts().last_short_gap_us, 1035000);
}

TEST(Session, RecoveryRequiresFreshSourceTime)
{
  auto cfg = loadConfig(AUV2_CONFIG);
  cfg.estimator.alignment_samples = 2;
  cfg.estimator.alignment_duration_us = 0;
  EstimationSession s(cfg);
  s.onStatus(1000000, true, 1000000);
  s.onImu(stationary(1000000), 1000000);
  s.onImu(stationary(1005000), 1005000);
  s.onImu(stationary(1015000), 1015000);
  ASSERT_TRUE(s.imuDegraded());
  // 每 5 ms 一帧，收到第 400 帧恰好满 2 s。上锁状态在这期间持续刷新。
  for (int k = 1; k <= 400; ++k)
  {
    const Time t = 1015000 + 5000 * k;
    if (k % 100 == 0)
    {
      s.onStatus(t, true, t);
    }
    s.onImu(stationary(t), t);
    EXPECT_EQ(s.imuDegraded(), k < 400);
  }
  EXPECT_EQ(s.onImu(stationary(3025000), 3025000), Check::Ok);
  EXPECT_EQ(s.counts().imu_short_gaps, 2u);
  EXPECT_TRUE(s.imuDegraded());
  EXPECT_EQ(s.estimate(3025000).resets, 0u);
  s.onStatus(3026000, false, 3026000);
  EXPECT_TRUE(s.imuDegraded());
  EXPECT_TRUE(s.estimate(3026000).attitude_valid);

  // 缺口后第一帧的源时刻相差 2 s 整时允许再次近似，早 1 μs 则仍在恢复期。
  for (const Time delta : {-1, 0})
  {
    EstimationSession edge(cfg);
    edge.onStatus(1000000, true, 1000000);
    edge.onImu(stationary(1000000), 1000000);
    edge.onImu(stationary(1005000), 1005000);
    edge.onImu(stationary(1015000), 1015000);
    for (int k = 1; k <= 398; ++k)
    {
      const Time t = 1015000 + 5000 * k;
      if (k % 100 == 0)
      {
        edge.onStatus(t, true, t);
      }
      edge.onImu(stationary(t), t);
    }
    const Time second = 3015000 + delta;
    edge.onImu(stationary(second), second);
    EXPECT_EQ(edge.counts().imu_short_gaps, delta == 0 ? 2u : 1u);
    EXPECT_EQ(edge.estimate(second).attitude_valid, delta == 0);
    EXPECT_EQ(edge.counts().imu_interruptions_after_alignment, delta == 0 ? 0u : 1u);
  }
}

TEST(Session, AcceptedClockLeadKeepsAttitudeValid)
{
  auto cfg = loadConfig(AUV2_CONFIG);
  cfg.estimator.alignment_samples = 2;
  cfg.estimator.alignment_duration_us = 0;
  ASSERT_EQ(cfg.adapter.max_clock_lead_us, 2000);
  for (const Time lead : {300, 2000, 2001})
  {
    EstimationSession s(cfg);
    s.onStatus(1000000, true, 1000000);
    s.onImu(stationary(1000000), 1000000);
    s.onImu(stationary(1005000), 1005000);
    ASSERT_TRUE(s.estimate(1005000).attitude_valid);
    // 源时钟略领先，积分窗口本身完全连续。判定有效性时应沿用输入的 2 ms 上限。
    const Time received = 1010000 - lead;
    const bool accepted = lead <= cfg.adapter.max_clock_lead_us;
    EXPECT_EQ(s.onImu(stationary(1010000), received), accepted ? Check::Ok : Check::Stale);
    const auto z = s.estimate(received);
    EXPECT_EQ(z.attitude_valid, accepted);
    EXPECT_EQ(s.counts().imu_interruptions_after_alignment, accepted ? 0u : 1u);
    EXPECT_EQ(s.counts().imu_short_gaps, 0u);
    if (accepted)
    {
      EXPECT_EQ(z.stamp_us, 1010000);
      EXPECT_EQ(z.resets, 0u);
      // 仍按原始采样时刻判超时，不移动接收时钟，也不延长有效期。
      EXPECT_FALSE(s.estimate(1010000 + cfg.estimator.imu_timeout_us + 1).attitude_valid);
    }
  }
}

TEST(Session, SilenceResetsOnceEvenWithFreshPressure)
{
  auto cfg = loadConfig(AUV2_CONFIG);
  cfg.estimator.alignment_samples = 2;
  cfg.estimator.alignment_duration_us = 0;
  EstimationSession s(cfg);
  s.onStatus(1000000, true, 1000000);
  s.onImu(stationary(1000000), 1000000);
  s.onImu(stationary(1005000), 1005000);
  ASSERT_TRUE(s.estimate(1155000).attitude_valid);
  // 超过 150 ms 后即使没有下一帧，定时发布也应主动使状态失效。
  EXPECT_FALSE(s.estimate(1155001).attitude_valid);
  EXPECT_EQ(s.imuCheck(), Check::ImuTimeout);
  EXPECT_EQ(s.counts().last_imu_fault, Check::ImuTimeout);
  s.onAir(cfg.adapter.air_id, 1350000, 1350000);
  RawBaro baro{1, 1355000, 1350000, cfg.adapter.water_id, true, 101300, 20, 0};
  EXPECT_EQ(s.onPressure(baro, 1355000), Check::Waiting);
  EXPECT_EQ(s.estimate(1355000).resets, 1u);
  EXPECT_EQ(s.counts().imu_interruptions_after_alignment, 1u);
  EXPECT_EQ(s.counts().imu_rejected, 0u);
  // 恢复首帧已算作新起点，无须再丢一帧。
  EXPECT_EQ(s.onImu(stationary(1360000), 1360000), Check::Waiting);
  EXPECT_EQ(s.onImu(stationary(1365000), 1365000), Check::Ok);
  EXPECT_TRUE(s.estimate(1365000).attitude_valid);
  EXPECT_EQ(s.counts().imu_interruptions, 1u);
}

TEST(Session, SilenceOutlastsStatus)
{
  auto cfg = loadConfig(AUV2_CONFIG);
  cfg.estimator.alignment_samples = 2;
  cfg.estimator.alignment_duration_us = 0;
  // 实时节点有定时回调，回放期间若所有话题同时消失，下一条记录可能已超过上锁超时。
  // 同一段静默在两种路径下都要撤销上锁，只记一次中断和一次重置。
  for (bool timer : {false, true})
  {
    EstimationSession s(cfg);
    s.onStatus(1000000, true, 1000000);
    s.onImu(stationary(1000000), 1000000);
    s.onImu(stationary(1005000), 1005000);
    ASSERT_TRUE(s.estimate(1005000).attitude_valid);
    if (timer)
    {
      EXPECT_FALSE(s.estimate(1200000).attitude_valid);
    }
    EXPECT_FALSE(s.estimate(3000000).attitude_valid);
    EXPECT_FALSE(s.locked(3000000));
    EXPECT_EQ(s.counts().last_imu_fault, Check::ImuTimeout);
    EXPECT_EQ(s.counts().imu_interruptions_after_alignment, 1u);
    EXPECT_EQ(s.estimate(3000000).resets, 1u);
    s.onStatus(3001000, true, 3001000);
    // 先到一帧积压数据，它仍属于刚才的断流。两帧新实测之后才重新有效。
    EXPECT_EQ(s.onImu(stationary(1010000), 3002000), Check::Stale);
    EXPECT_EQ(s.onImu(stationary(3005000), 3005000), Check::Waiting);
    EXPECT_EQ(s.onImu(stationary(3010000), 3010000), Check::Ok);
    EXPECT_TRUE(s.estimate(3010000).attitude_valid);
    EXPECT_EQ(s.estimate(3010000).resets, 1u);
    EXPECT_EQ(s.counts().imu_interruptions, 1u);
  }
}

TEST(Session, StrictModeAndInvalidGapSettings)
{
  auto cfg = loadConfig(AUV2_CONFIG);
  cfg.estimator.alignment_samples = 2;
  cfg.estimator.alignment_duration_us = 0;
  cfg.adapter.imu_short_gap_period_us = 0;
  EstimationSession s(cfg);
  s.onStatus(1000000, true, 1000000);
  s.onImu(stationary(1000000), 1000000);
  s.onImu(stationary(1005000), 1005000);
  ASSERT_TRUE(s.estimate(1005000).attitude_valid);
  EXPECT_EQ(s.onImu(stationary(1015000), 1015000), Check::Gap);
  EXPECT_FALSE(s.estimate(1015000).attitude_valid);
  EXPECT_EQ(s.counts().imu_short_gaps, 0u);
  for (const Time invalid : {-1, 1000, 20000})
  {
    cfg.adapter.imu_short_gap_period_us = invalid;
    EXPECT_THROW(EstimationSession{cfg}, std::invalid_argument);
  }
  cfg.adapter.imu_short_gap_period_us = 4500;
  cfg.imu_gap_recovery_us = 10000;
  EXPECT_THROW(EstimationSession{cfg}, std::invalid_argument);
}

TEST(Session, WaterFaultBreaksRecoveryClock)
{
  auto cfg = loadConfig(AUV2_CONFIG);
  cfg.estimator.alignment_samples = 2;
  cfg.estimator.alignment_duration_us = 0;
  EstimationSession s(cfg);
  // 50 ms 时正常融合，100 ms 起压力跳变。700 ms 时总线错误增加一次，
  // 750 ms 才能重新计时。1750 ms 恢复垂向状态，1800 ms 才有有效深度。
  for (int i = 0; i <= 360; ++i)
  {
    const Time t = 1000000 + i * 5000;
    if (i % 50 == 0)
    {
      s.onStatus(t, true, t);
      s.onAir(cfg.adapter.air_id, t, t);
    }
    s.onImu(stationary(t), t);
    if (i > 0 && i % 10 == 0)
    {
      const double p = i >= 20 ? 101300.0 + 4 * 9810 : 101300.0;
      const RawBaro z{1, t, t - 8860, cfg.adapter.water_id, true, p, 22., i >= 140 ? 1u : 0u};
      const auto check = s.onPressure(z, t);
      EXPECT_EQ(check, i == 140 ? Check::ErrorIncrease : Check::Ok);
    }
    const auto state = s.estimate(t);
    EXPECT_EQ(state.diagnostics.depth_reset_count, i < 350 ? 0u : 1u);
    if (i >= 140 && i < 360)
    {
      EXPECT_FALSE(state.depth_valid);
      ASSERT_TRUE(state.attitude_valid);
    }
  }
  const auto final = s.estimate(2800000);
  EXPECT_TRUE(final.depth_valid);
  EXPECT_NEAR(final.depth_m, 4., 1e-6);
  EXPECT_DOUBLE_EQ(s.surfacePa(), 101300.0);
}

TEST(Session, RecoveryAndTiltSettings)
{
  auto cfg = loadConfig(AUV2_CONFIG);
  auto &p = cfg.estimator;
  EXPECT_EQ(p.depth_recovery_us, 1000000);
  EXPECT_DOUBLE_EQ(p.recovery_margin_m, .15);
  EXPECT_DOUBLE_EQ(p.recovery_speed_m_s, 3.);
  p.recovery_margin_m = kInvalid;
  EXPECT_THROW(EstimationSession{cfg}, std::invalid_argument);
  p.recovery_margin_m = .15;
  p.recovery_speed_m_s = -1;
  EXPECT_THROW(EstimationSession{cfg}, std::invalid_argument);
  p.recovery_speed_m_s = 3.;
  EXPECT_TRUE(p.tilt_enabled);
  EXPECT_EQ(p.tilt_still_us, 200000);
  EXPECT_EQ(p.tilt_interval_us, 50000);
  p.depth_recovery_us = -1;
  EXPECT_THROW(EstimationSession{cfg}, std::invalid_argument);
  p.depth_recovery_us = 0;
  p.tilt_interval_us = 0;
  EXPECT_THROW(EstimationSession{cfg}, std::invalid_argument);
  p.tilt_interval_us = 50000;
  p.tilt_accel_tolerance_m_s2 = p.gravity_m_s2;
  EXPECT_THROW(EstimationSession{cfg}, std::invalid_argument);
  p.tilt_accel_tolerance_m_s2 = .5;
  p.tilt_variance_m2_s4 = kInvalid;
  EXPECT_THROW(EstimationSession{cfg}, std::invalid_argument);
}

TEST(Session, InvalidSourceAndTimeConfiguration)
{
  auto cfg = loadConfig(AUV2_CONFIG);
  cfg.adapter.water_id = cfg.adapter.air_id;
  EXPECT_THROW(EstimationSession{cfg}, std::invalid_argument);
  cfg.adapter.water_id = 0;
  cfg.estimator.dvl_arm_frd_m.x() = kInvalid;
  EXPECT_THROW(EstimationSession{cfg}, std::invalid_argument);
}
} // namespace
} // namespace rov_auv2
