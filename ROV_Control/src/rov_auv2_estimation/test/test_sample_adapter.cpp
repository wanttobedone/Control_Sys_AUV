#include "rov_auv2_estimation/config.h"
#include <cmath>
#include <gtest/gtest.h>

namespace rov_auv2
{
namespace
{
RawImu stationary(Time t)
{
  RawImu r;
  r.stamp_us = t;
  r.gyro_dt_us = r.accel_dt_us = 5000;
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

TEST(Session, StaleArmedAndSourceResetCannotResumeOldData)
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
  EXPECT_EQ(r.onStatus(500000, true, 512000), Check::Late);
  EXPECT_EQ(r.onStatus(520000, true, 520000), Check::Ok);
  EXPECT_FALSE(r.estimate(520000).attitude_valid);
  r.onImu(stationary(525000), 525000);
  r.onImu(stationary(530000), 530000);
  EXPECT_TRUE(r.estimate(530000).attitude_valid);
  EXPECT_EQ(r.onImu(stationary(100000), 535000), Check::Stale);
  EXPECT_FALSE(r.estimate(535000).attitude_valid);
  r.invalidateSource();
  EXPECT_FALSE(r.locked(535000));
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
