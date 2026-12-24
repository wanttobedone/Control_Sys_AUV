#include "rov_auv2_gateway/telemetry.h"
#include <cmath>
#include <gtest/gtest.h>
#include <sstream>
namespace rov_auv2::gateway
{
namespace
{
Report example()
{
  Report r;
  r.header.frame_id = "auv2_local_frd";
  r.header.stamp.sec = 10;
  r.report_us = 10000000;
  r.sources_consistent = true;
  r.status_fresh = true;
  r.disarmed_fresh = true;
  r.attitude_valid = true;
  // 绕 Y 转 30°，四元数的半角为 15°。
  r.q_local_frd.y = std::sin(std::acos(-1.) / 12.);
  r.q_local_frd.w = std::cos(std::acos(-1.) / 12.);
  r.depth_valid = true;
  r.depth_m = 0.3;
  r.last_depth_us = 9990000;
  r.water_device_id = 5142033;
  r.air_device_id = 4028193;
  r.air_selection_valid = true;
  r.surface_pa = 101300.;
  auto &b = r.pressure_sources[1];
  b.device_id = 5142033;
  b.packets = 1;
  b.pressure_pa = 104243.;
  b.sample_us = 9990000;
  b.check = "ok";
  return r;
}

Json::Value read(Summary &cache, TimeUs now)
{
  Json::Value doc;
  std::istringstream line(cache.buildTelemetry(now));
  line >> doc;
  EXPECT_EQ(doc["vehicle_id"].asString(), "auv2-lab");
  EXPECT_EQ(doc["origin"].asString(), "sim");
  return doc["samples"];
}

TEST(Telemetry, IndependentGroupsAndExpiry)
{
  Summary cache("auv2-lab", "test", "sim");
  auto r = example();
  cache.onEstimate(r, 10000000, 100000);
  auto v = read(cache, 100000);
  EXPECT_TRUE(v["auv_attitude"]["valid"].asBool());
  EXPECT_NEAR(v["auv_attitude"]["data"]["pitch_deg"].asDouble(), 30., 1e-7);
  EXPECT_TRUE(v["auv_attitude"]["data"]["yaw_deg"].isNull());
  EXPECT_DOUBLE_EQ(v["auv_pressure"]["data"]["pressure_pa"].asDouble(), 104243.);
  // 同戳重发时原始测量不续期。外压比 IMU 早 10 ms，先于姿态过期。
  cache.onEstimate(r, 10000000, 310000);
  v = read(cache, 340000);
  EXPECT_FALSE(v["auv_pressure"]["valid"].asBool());
  EXPECT_TRUE(v["auv_pressure"]["data"]["pressure_pa"].isNull());
  EXPECT_FALSE(v["auv_depth"]["valid"].asBool());
  EXPECT_TRUE(v["auv_attitude"]["valid"].asBool());
  EXPECT_FALSE(read(cache, 350000)["auv_attitude"]["valid"].asBool());
}

TEST(Telemetry, InvalidAtSameStampAndResets)
{
  Summary cache("auv2-lab", "test", "sim");
  auto r = example();
  cache.onEstimate(r, 10000000, 100000);
  r.attitude_valid = false;
  r.status_fresh = false;
  cache.onEstimate(r, 10000001, 100001);
  const auto lost = read(cache, 100001);
  EXPECT_FALSE(lost["auv_attitude"]["valid"].asBool());
  EXPECT_TRUE(lost["auv_estimator"]["data"]["disarmed"].isNull());
  r.attitude_valid = true;
  r.header.stamp.nanosec = 5000000;
  ++r.depth_reset_count;
  r.pressure_sources[0] = r.pressure_sources[1]; // 外压设备同时出现在两个实例，拒绝猜测。
  cache.onEstimate(r, 10005000, 105000);
  auto v = read(cache, 105000);
  EXPECT_TRUE(v["auv_attitude"]["valid"].asBool());
  EXPECT_FALSE(v["auv_depth"]["valid"].asBool());
  EXPECT_FALSE(v["auv_pressure"]["valid"].asBool());
  ++r.reset_count;
  r.header.stamp.sec = 1;
  cache.onEstimate(r, 1005000, 110000);
  EXPECT_FALSE(read(cache, 110000)["auv_attitude"]["valid"].asBool());
  r.header.stamp.nanosec = 10000000;
  cache.onEstimate(r, 1010000, 115000);
  EXPECT_TRUE(read(cache, 115000)["auv_attitude"]["valid"].asBool());
  r.sources_consistent = false;
  cache.onEstimate(r, 1010000, 115001);
  EXPECT_FALSE(read(cache, 115001)["auv_attitude"]["valid"].asBool());
}

TEST(Telemetry, StatusIndependentOfAlignmentAndImu)
{
  Summary cache("auv2-lab", "test", "sim");
  auto r = example();
  r.header.stamp.sec = 0;
  r.attitude_valid = false;
  cache.onEstimate(r, 10000000, 100000);
  const auto s = read(cache, 100001);
  EXPECT_TRUE(s["auv_estimator"]["data"]["disarmed"].asBool());
  EXPECT_FALSE(s["auv_attitude"]["valid"].asBool());
  r.report_us = 10300000;
  r.disarmed_fresh = false;
  cache.onEstimate(r, r.report_us, 400000);
  const auto v = read(cache, 400001);
  EXPECT_TRUE(v["auv_estimator"]["data"]["status_fresh"].asBool());
  EXPECT_FALSE(v["auv_estimator"]["data"]["disarmed"].asBool());
  EXPECT_TRUE(read(cache, 650000)["auv_estimator"]["data"]["disarmed"].isNull());
}

TEST(Telemetry, RejectBadQuaternionAndFalseWater)
{
  Summary cache("auv2-lab", "test", "sim");
  auto r = example();
  r.q_local_frd.w = std::numeric_limits<double>::quiet_NaN();
  r.air_device_id = r.water_device_id;
  cache.onEstimate(r, 10000000, 100000);
  const auto v = read(cache, 100000);
  EXPECT_FALSE(v["auv_attitude"]["valid"].asBool());
  EXPECT_FALSE(v["auv_pressure"]["valid"].asBool());
  EXPECT_TRUE(v["auv_attitude"]["data"]["roll_deg"].isNull());
  EXPECT_FALSE(v["auv_estimator"]["data"]["attitude_valid"].asBool());
}

TEST(Telemetry, DegradedAlertsPassThrough)
{
  Summary cache("auv2-lab", "test", "sim");
  auto r = example();
  cache.onEstimate(r, 10000000, 100000);
  auto v = read(cache, 100000);
  EXPECT_FALSE(v["auv_estimator"]["data"]["tilt_degraded"].asBool());
  EXPECT_EQ(v["auv_estimator"]["data"]["tilt_weak_updates"].asUInt64(), 0u);
  EXPECT_FALSE(v["auv_estimator"]["data"]["imu_degraded"].asBool());

  r.report_us = 10020000;
  r.header.stamp.nanosec = 20000000;
  r.tilt_degraded = true;
  r.tilt_weak_updates = 7;
  r.imu_degraded = true;
  cache.onEstimate(r, 10020000, 120000);
  v = read(cache, 120000);
  EXPECT_TRUE(v["auv_estimator"]["valid"].asBool());
  EXPECT_TRUE(v["auv_estimator"]["data"]["tilt_degraded"].asBool());
  EXPECT_EQ(v["auv_estimator"]["data"]["tilt_weak_updates"].asUInt64(), 7u);
  EXPECT_TRUE(v["auv_estimator"]["data"]["imu_degraded"].asBool());

  r.report_us = 10040000;
  r.header.stamp.nanosec = 40000000;
  r.tilt_degraded = false;
  r.tilt_weak_updates = 9;
  r.imu_degraded = false;
  cache.onEstimate(r, 10040000, 140000);
  v = read(cache, 140000);
  EXPECT_FALSE(v["auv_estimator"]["data"]["tilt_degraded"].asBool());
  EXPECT_EQ(v["auv_estimator"]["data"]["tilt_weak_updates"].asUInt64(), 9u);
  EXPECT_FALSE(v["auv_estimator"]["data"]["imu_degraded"].asBool());
}

TEST(Telemetry, AttitudeOrEstimatorFailureClearsValidityFlags)
{
  // 姿态源戳早于诊断 100 ms：先验证正常有效，再分别验证姿态先过期与估计随后过期。
  Summary cache("auv2-lab", "test", "sim");
  auto r = example();
  r.header.stamp.sec = 9;
  r.header.stamp.nanosec = 900000000;
  r.absolute_heading_valid = true;
  r.xy_valid = true;
  cache.onEstimate(r, 10000000, 100000);
  auto v = read(cache, 100000);
  EXPECT_TRUE(v["auv_estimator"]["valid"].asBool());
  EXPECT_TRUE(v["auv_attitude"]["valid"].asBool());
  EXPECT_TRUE(v["auv_estimator"]["data"]["attitude_valid"].asBool());
  EXPECT_TRUE(v["auv_estimator"]["data"]["absolute_heading_valid"].asBool());
  EXPECT_TRUE(v["auv_estimator"]["data"]["xy_valid"].asBool());
  EXPECT_FALSE(v["auv_attitude"]["data"]["yaw_deg"].isNull());

  // 姿态满 250 ms 超龄时，诊断仍新鲜并保留上锁，但不能再宣称姿态/绝对航向/定位有效。
  v = read(cache, 250000);
  EXPECT_TRUE(v["auv_estimator"]["valid"].asBool());
  EXPECT_TRUE(v["auv_estimator"]["data"]["status_fresh"].asBool());
  EXPECT_TRUE(v["auv_estimator"]["data"]["disarmed"].asBool());
  EXPECT_FALSE(v["auv_attitude"]["valid"].asBool());
  EXPECT_EQ(v["auv_attitude"]["reason"].asString(), "stale");
  EXPECT_TRUE(v["auv_attitude"]["data"]["yaw_deg"].isNull());
  EXPECT_FALSE(v["auv_estimator"]["data"]["attitude_valid"].asBool());
  EXPECT_FALSE(v["auv_estimator"]["data"]["absolute_heading_valid"].asBool());
  EXPECT_FALSE(v["auv_estimator"]["data"]["xy_valid"].asBool());

  // 估计样本自身超龄后，上锁状态与全部有效位同步撤销。
  v = read(cache, 350000);
  EXPECT_FALSE(v["auv_estimator"]["valid"].asBool());
  EXPECT_EQ(v["auv_estimator"]["reason"].asString(), "stale");
  EXPECT_FALSE(v["auv_estimator"]["data"]["status_fresh"].asBool());
  EXPECT_TRUE(v["auv_estimator"]["data"]["disarmed"].isNull());
  EXPECT_FALSE(v["auv_estimator"]["data"]["attitude_valid"].asBool());
  EXPECT_FALSE(v["auv_estimator"]["data"]["absolute_heading_valid"].asBool());
  EXPECT_FALSE(v["auv_estimator"]["data"]["xy_valid"].asBool());

  // 估计样本先于姿态超龄或无效时，同帧 auv_estimator.data.attitude_valid 也不能仍真。
  Summary est_stale("auv2-lab", "test", "sim");
  auto r2 = example();
  r2.report_us = 9900000;
  r2.absolute_heading_valid = true;
  r2.xy_valid = true;
  est_stale.onEstimate(r2, 10000000, 100000);
  v = read(est_stale, 250000);
  EXPECT_FALSE(v["auv_estimator"]["valid"].asBool());
  EXPECT_TRUE(v["auv_attitude"]["valid"].asBool());
  EXPECT_FALSE(v["auv_estimator"]["data"]["status_fresh"].asBool());
  EXPECT_TRUE(v["auv_estimator"]["data"]["disarmed"].isNull());
  EXPECT_FALSE(v["auv_estimator"]["data"]["attitude_valid"].asBool());
  EXPECT_FALSE(v["auv_estimator"]["data"]["absolute_heading_valid"].asBool());
  EXPECT_FALSE(v["auv_estimator"]["data"]["xy_valid"].asBool());

  // 估计样本本身无效（无 report_us）时，同帧也不能保留有效位或上锁显示。
  Summary est_invalid("auv2-lab", "test", "sim");
  auto r3 = example();
  r3.report_us = 0;
  r3.absolute_heading_valid = true;
  r3.xy_valid = true;
  est_invalid.onEstimate(r3, 10000000, 100000);
  v = read(est_invalid, 100000);
  EXPECT_FALSE(v["auv_estimator"]["valid"].asBool());
  EXPECT_TRUE(v["auv_attitude"]["valid"].asBool());
  EXPECT_FALSE(v["auv_estimator"]["data"]["status_fresh"].asBool());
  EXPECT_TRUE(v["auv_estimator"]["data"]["disarmed"].isNull());
  EXPECT_FALSE(v["auv_estimator"]["data"]["attitude_valid"].asBool());
  EXPECT_FALSE(v["auv_estimator"]["data"]["absolute_heading_valid"].asBool());
  EXPECT_FALSE(v["auv_estimator"]["data"]["xy_valid"].asBool());
}

TEST(Telemetry, ImuInterruptionResetKeepsFreshDisarmedStatus)
{
  Summary cache("auv2-lab", "test", "sim");
  auto r = example();
  r.absolute_heading_valid = true;
  r.xy_valid = true;
  cache.onEstimate(r, 10000000, 100000);
  auto v = read(cache, 100000);
  EXPECT_TRUE(v["auv_estimator"]["valid"].asBool());
  EXPECT_TRUE(v["auv_attitude"]["valid"].asBool());
  EXPECT_TRUE(v["auv_estimator"]["data"]["attitude_valid"].asBool());

  // 仅 IMU 中断触发滤波器重置：诊断仍新鲜，须继续正确显示上锁并清零姿态/航向/定位有效位。
  ++r.reset_count;
  r.report_us = 10200000;
  r.header.stamp.sec = 0;
  r.header.stamp.nanosec = 0;
  r.attitude_valid = false;
  r.depth_valid = false;
  r.imu_interruptions = 1;
  r.last_imu_fault = "imu_timeout";
  r.status_fresh = true;
  r.disarmed_fresh = true;
  cache.onEstimate(r, 10200000, 300000);
  v = read(cache, 300000);
  EXPECT_TRUE(v["auv_estimator"]["valid"].asBool());
  EXPECT_TRUE(v["auv_estimator"]["data"]["status_fresh"].asBool());
  EXPECT_TRUE(v["auv_estimator"]["data"]["disarmed"].asBool());
  EXPECT_EQ(v["auv_estimator"]["data"]["reset_count"].asUInt64(), 1u);
  EXPECT_EQ(v["auv_estimator"]["data"]["imu_interruptions"].asUInt64(), 1u);
  EXPECT_FALSE(v["auv_estimator"]["data"]["attitude_valid"].asBool());
  EXPECT_FALSE(v["auv_estimator"]["data"]["absolute_heading_valid"].asBool());
  EXPECT_FALSE(v["auv_estimator"]["data"]["xy_valid"].asBool());
  EXPECT_FALSE(v["auv_attitude"]["valid"].asBool());
  EXPECT_EQ(v["auv_attitude"]["reason"].asString(), "estimator_reset");
  EXPECT_FALSE(v["auv_depth"]["valid"].asBool());
  EXPECT_FALSE(v["auv_pressure"]["valid"].asBool());

  // 重新对齐恢复后，姿态与诊断有效位同步恢复。
  r.report_us = 10240000;
  r.header.stamp.sec = 10;
  r.header.stamp.nanosec = 240000000;
  r.attitude_valid = true;
  r.absolute_heading_valid = false;
  r.xy_valid = false;
  cache.onEstimate(r, 10240000, 340000);
  v = read(cache, 340000);
  EXPECT_TRUE(v["auv_attitude"]["valid"].asBool());
  EXPECT_TRUE(v["auv_estimator"]["data"]["attitude_valid"].asBool());
  EXPECT_FALSE(v["auv_estimator"]["data"]["absolute_heading_valid"].asBool());
  EXPECT_FALSE(v["auv_estimator"]["data"]["xy_valid"].asBool());

  // 时钟重置仍须整组作废，包括估计诊断与上锁状态。
  ++r.clock_resets;
  r.report_us = 10260000;
  cache.onEstimate(r, 10260000, 360000);
  v = read(cache, 360000);
  EXPECT_FALSE(v["auv_estimator"]["valid"].asBool());
  EXPECT_FALSE(v["auv_estimator"]["data"]["status_fresh"].asBool());
  EXPECT_TRUE(v["auv_estimator"]["data"]["disarmed"].isNull());
  EXPECT_FALSE(v["auv_estimator"]["data"]["attitude_valid"].asBool());
}
} // namespace
} // namespace rov_auv2::gateway
