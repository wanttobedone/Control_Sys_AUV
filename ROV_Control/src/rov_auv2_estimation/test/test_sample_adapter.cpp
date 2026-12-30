// 压力换算和会话层。会话层的时间都是 Jetson 时间，飞控时间戳另给。
#include "rov_auv2_estimation/config.h"
#include <cmath>
#include <gtest/gtest.h>

namespace rov_auv2
{
namespace
{
constexpr std::uint32_t kWater = 5142033; // 本艇外置 MS5837
constexpr std::uint32_t kBoard = 4028193; // 飞控板上的 MS5611

ImuSample still(Time stamp)
{
  ImuSample z;
  z.stamp_us = stamp;
  z.gyro_dt_us = 5000;
  z.accel_frd_m_s2.z() = -9.81;
  return z;
}

RawBaro baro(int instance, std::uint32_t id, Time stamp, double pascal)
{
  RawBaro z;
  z.instance = instance;
  z.sample_us = stamp;
  z.device_id = id;
  z.pressure_pa = pascal;
  z.temperature_c = 20.;
  return z;
}

// 从 first 到 last 送静止 IMU，每 50 ms 送一次水压。两个时钟相同。
// 与第一帧 IMU 同一时刻的水压没有历史可接，会被丢掉，所以从下一次开始送。
void feed(EstimationSession &s, Time first, Time last, double pascal = 101300.)
{
  for (Time t = first; t <= last; t += 5000)
  {
    ASSERT_EQ(s.onImu(still(t), t), Check::Ok) << t;
    if (t % 50000 == 0 && t != first)
    {
      ASSERT_EQ(s.onPressure(baro(1, kWater, t, pascal), t), Check::Ok) << t;
    }
  }
}

TEST(Pressure, FixedSurfaceAndDevice)
{
  DepthSample z;
  // 150350 Pa 比参考气压高 49050 Pa，除以 1000 * 9.81 正好 5 m。
  ASSERT_EQ(depthFromPressure(baro(1, kWater, 7, 150350.), kWater, 1000., 9.81, .0025, z),
            Check::Ok);
  EXPECT_DOUBLE_EQ(z.depth_m, 5.);
  EXPECT_EQ(z.stamp_us, 7);
  EXPECT_DOUBLE_EQ(z.variance_m2, .0025);
  auto check = [&](const RawBaro &raw, std::uint32_t id)
  { return depthFromPressure(raw, id, 1000., 9.81, .0025, z); };
  EXPECT_EQ(check(baro(0, kBoard, 7, 101000.), kWater), Check::OtherDevice);
  EXPECT_EQ(check(baro(1, kWater, 7, 150350.), 0), Check::Unconfigured);
  // 9943 Pa 是四桨艇上实际出现过的倍率错误，30 bar 是探头量程。
  EXPECT_EQ(check(baro(1, kWater, 7, 9943.), kWater), Check::Invalid);
  EXPECT_EQ(check(baro(1, kWater, 7, 3.1e6), kWater), Check::Invalid);
  EXPECT_EQ(check(baro(1, kWater, 7, kInvalid), kWater), Check::Invalid);
}

TEST(Session, AttitudeFromTheFirstFrameWithoutStatus)
{
  // 没有上锁状态，也没有静止等待。第一帧 IMU 有姿态，第一帧水压有深度。
  EstimationSession s(loadConfig(AUV2_CONFIG));
  const Time t = 1000000;
  EXPECT_FALSE(s.estimate(t).attitude_valid);
  EXPECT_EQ(s.imuCheck(t), Check::Waiting);
  EXPECT_EQ(s.pressureCheck(t), Check::Waiting);
  ASSERT_EQ(s.onImu(still(t), t), Check::Ok);
  EXPECT_TRUE(s.estimate(t).attitude_valid);
  EXPECT_FALSE(s.estimate(t).depth_valid);
  ASSERT_EQ(s.onPressure(baro(1, kWater, t + 5000, 111110.), t + 5000), Check::Ok);
  ASSERT_EQ(s.onImu(still(t + 5000), t + 5000), Check::Ok);
  const auto z = s.estimate(t + 5000);
  ASSERT_TRUE(z.depth_valid);
  EXPECT_NEAR(z.depth_m, 1., .01); // 高出 9810 Pa，即 1 m
}

TEST(Session, StatusIsDisplayOnly)
{
  EstimationSession s(loadConfig(AUV2_CONFIG));
  feed(s, 1000000, 2000000);
  EXPECT_FALSE(s.statusFresh(2000000));
  s.onStatus(true, true, 2000000);
  EXPECT_TRUE(s.statusFresh(2000000));
  EXPECT_TRUE(s.locked(2000000));
  s.onStatus(false, true, 2005000); // 解锁
  EXPECT_TRUE(s.statusFresh(2005000));
  EXPECT_FALSE(s.locked(2005000));
  s.onStatus(false, false, 2010000); // 飞控报了别的状态
  EXPECT_FALSE(s.statusFresh(2010000));
  s.onStatus(true, true, 2010000);
  feed(s, 2005000, 4000000);
  EXPECT_FALSE(s.statusFresh(4000000)); // 1.5 s 没有新状态
  EXPECT_FALSE(s.locked(4000000));
  EXPECT_TRUE(s.estimate(4000000).attitude_valid);
  EXPECT_TRUE(s.estimate(4000000).depth_valid);
  EXPECT_EQ(s.counts().imu_rejected, 0u);
  EXPECT_EQ(s.counts().imu_interruptions, 0u);
}

TEST(Session, SilenceInvalidatesAfterHalfSecondAndRecoversAtOnce)
{
  EstimationSession s(loadConfig(AUV2_CONFIG));
  feed(s, 1000000, 3000000);
  EXPECT_TRUE(s.estimate(3500000).attitude_valid);
  EXPECT_EQ(s.imuCheck(3500000), Check::Ok);
  const auto lost = s.estimate(3500001);
  EXPECT_FALSE(lost.attitude_valid);
  EXPECT_FALSE(lost.depth_valid);
  EXPECT_FALSE(lost.q_local_frd.coeffs().allFinite());
  EXPECT_TRUE(std::isnan(lost.depth_m));
  EXPECT_EQ(s.imuCheck(3500001), Check::Timeout);
  // 0.45 s 的空档只算一次丢帧，深度也不断。
  ASSERT_EQ(s.onImu(still(3450000), 3450000), Check::Ok);
  EXPECT_EQ(s.counts().imu_short_gaps, 1u);
  EXPECT_EQ(s.counts().imu_interruptions, 0u);
  EXPECT_TRUE(s.estimate(3450000).depth_valid);
  // 空了 2 s，来的第一帧就恢复姿态，下一次水压恢复深度。
  ASSERT_EQ(s.onImu(still(5450000), 5450000), Check::Gap);
  EXPECT_TRUE(s.estimate(5450000).attitude_valid);
  EXPECT_EQ(s.counts().imu_interruptions, 1u);
  EXPECT_EQ(s.counts().last_imu_fault, Check::Gap);
  EXPECT_EQ(s.counts().last_imu_fault_us, 5450000);
  feed(s, 5455000, 5500000);
  EXPECT_TRUE(s.estimate(5500000).depth_valid);
  EXPECT_EQ(s.estimate(5500000).resets, 0u);
}

TEST(Session, BadFrameDropsOnlyItself)
{
  // 同一段数据，一份中间夹了坏帧。坏帧之后的结果应与干净的那份完全相同。
  EstimationSession clean(loadConfig(AUV2_CONFIG)), dirty(loadConfig(AUV2_CONFIG));
  for (Time t = 1000000; t <= 2000000; t += 5000)
  {
    auto z = still(t);
    z.gyro_frd_rad_s.y() = .05;
    ASSERT_EQ(clean.onImu(z, t), Check::Ok);
    ASSERT_EQ(dirty.onImu(z, t), Check::Ok);
    if (t == 1500000)
    {
      auto bad = still(t + 1000);
      bad.gyro_frd_rad_s.x() = kInvalid;
      EXPECT_EQ(dirty.onImu(bad, t), Check::Invalid);
      EXPECT_EQ(dirty.onImu(still(0), t), Check::Invalid);
      EXPECT_EQ(dirty.onImu(z, t), Check::Late);
      EXPECT_TRUE(dirty.estimate(t).attitude_valid);
    }
  }
  EXPECT_EQ(dirty.counts().imu_rejected, 3u);
  EXPECT_EQ(dirty.counts().imu_short_gaps, 0u);
  EXPECT_EQ(dirty.counts().last_imu_fault, Check::Late);
  const auto a = clean.estimate(2000000), b = dirty.estimate(2000000);
  EXPECT_EQ(a.q_local_frd.coeffs(), b.q_local_frd.coeffs());
}

TEST(Session, FlightControllerClockNeedNotMatchJetson)
{
  // 飞控时间比 Jetson 慢一小时，中途重新对时，跳到比 Jetson 快 5 ms。姿态、深度都不应断。
  EstimationSession s(loadConfig(AUV2_CONFIG));
  Time offset = -3600000000;
  for (Time now = 7200000000; now <= 7203000000; now += 5000)
  {
    const bool jump = now == 7201500000;
    if (jump)
    {
      offset = 5000;
    }
    ASSERT_EQ(s.onImu(still(now + offset), now), jump ? Check::Gap : Check::Ok);
    if (now % 50000 == 0)
    {
      s.onPressure(baro(1, kWater, now + offset, 101300.), now);
    }
    ASSERT_TRUE(s.estimate(now).attitude_valid);
  }
  EXPECT_EQ(s.counts().imu_interruptions, 1u);
  EXPECT_TRUE(s.estimate(7203000000).depth_valid);
}

TEST(Session, PressureSilenceOnlyAffectsDepth)
{
  EstimationSession s(loadConfig(AUV2_CONFIG));
  feed(s, 1000000, 2000000);
  for (Time t = 2005000; t <= 3005000; t += 5000)
  {
    ASSERT_EQ(s.onImu(still(t), t), Check::Ok);
    // 板上气压计一直在报，不能替外置水压计续命，也不改它的检查结果。
    EXPECT_EQ(s.onPressure(baro(0, kBoard, t, 101000.), t), Check::OtherDevice);
    const auto z = s.estimate(t);
    ASSERT_TRUE(z.attitude_valid);
    ASSERT_EQ(z.depth_valid, t <= 3000000) << t; // 1 s 没有水压才无效
    ASSERT_EQ(s.pressureCheck(t), t <= 3000000 ? Check::Ok : Check::Timeout);
  }
  ASSERT_EQ(s.onPressure(baro(1, kWater, 3005000, 101300.), 3005000), Check::Ok);
  EXPECT_TRUE(s.estimate(3005000).depth_valid);
}

TEST(Session, RawReadingsShowBothDevices)
{
  // 还没填设备号时，也要能从原始读数里看到两个压力计各是谁。
  auto cfg = loadConfig(AUV2_CONFIG);
  cfg.water_id = 0;
  EstimationSession s(cfg);
  s.onPressure(baro(0, kBoard, 1000000, 101000.), 1000000);
  s.onPressure(baro(1, kWater, 1000000, 102281.), 1000000);
  const auto &r = s.pressureReadings();
  EXPECT_EQ(r[0].last.device_id, kBoard);
  EXPECT_EQ(r[1].last.device_id, kWater);
  EXPECT_DOUBLE_EQ(r[1].last.pressure_pa, 102281.);
  EXPECT_EQ(r[1].packets, 1u);
  EXPECT_EQ(s.pressureCheck(1000000), Check::Unconfigured);
}

TEST(Session, DvlRotationAndLostLock)
{
  // DVL 绕 Z 装了 90°，它的 X 轴指向艇体右侧。传感器测得 (0.6, 0, 0)，艇体应为 (0, 0.6, 0)。
  auto cfg = loadConfig(AUV2_CONFIG);
  EXPECT_EQ(EstimationSession(cfg).dvlCheck(), Check::Unconfigured);
  cfg.dvl_enabled = true;
  cfg.rotation_frd_dvl << 0, -1, 0, 1, 0, 0, 0, 0, 1;
  EstimationSession s(cfg);
  EXPECT_EQ(s.dvlCheck(), Check::Waiting);
  const Mat3 covariance = 1e-4 * Mat3::Identity();
  feed(s, 1000000, 2000000);
  ASSERT_EQ(s.onDvl(2000000, true, Vec3(.6, 0, 0), covariance), Check::Ok);
  ASSERT_TRUE(s.estimate(2000000).velocity_valid);
  EXPECT_LT((s.estimate(2000000).velocity_frd_m_s - Vec3(0, .6, 0)).norm(), .001);
  // 失锁的那一帧只是丢掉，速度在 0.5 s 内继续有效。
  feed(s, 2005000, 2500000);
  EXPECT_EQ(s.onDvl(2500000, false, Vec3::Zero(), covariance), Check::LostLock);
  EXPECT_EQ(s.dvlCheck(), Check::LostLock);
  EXPECT_TRUE(s.estimate(2500000).velocity_valid);
  feed(s, 2505000, 2505000);
  EXPECT_FALSE(s.estimate(2505000).velocity_valid);
}
} // namespace
} // namespace rov_auv2
