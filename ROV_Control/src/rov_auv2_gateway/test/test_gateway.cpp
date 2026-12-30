// 估计报告到地面站 JSON 的换算。时间都是网关的单调钟，微秒。
#include "rov_auv2_gateway/telemetry.h"
#include <cmath>
#include <gtest/gtest.h>
#include <sstream>

namespace rov_auv2::gateway
{
namespace
{
constexpr std::uint32_t kWater = 5142033;
constexpr std::uint32_t kBoard = 4028193;

// 一份各项都有效的报告，水压比 IMU 早 10 ms 采样。
Report example()
{
  Report r;
  r.header.stamp.sec = 10;
  r.report_us = 10002000;
  r.status_fresh = true;
  r.disarmed_fresh = true;
  r.attitude_valid = true;
  // 绕 Y 转 30°，四元数的半角为 15°。
  r.q_local_frd.y = std::sin(std::acos(-1.) / 12.);
  r.q_local_frd.w = std::cos(std::acos(-1.) / 12.);
  r.depth_valid = true;
  r.depth_m = 0.3;
  r.vertical_speed_m_s = -0.02;
  r.water_device_id = kWater;
  r.surface_pa = 101300.;
  r.imu_check = r.pressure_check = r.last_imu_fault = "ok";
  auto &board = r.pressure_sources[0];
  board.device_id = kBoard;
  board.pressure_pa = 101000.;
  board.check = "other_device";
  auto &water = r.pressure_sources[1];
  water.device_id = kWater;
  water.packets = 1;
  water.pressure_pa = 104243.;
  water.temperature_c = 22.;
  water.sample_us = 9990000;
  water.check = "ok";
  return r;
}

Json::Value read(Summary &summary, TimeUs now)
{
  Json::Value doc;
  std::istringstream line(summary.buildTelemetry(now));
  line >> doc;
  EXPECT_EQ(doc["vehicle_id"].asString(), "auv2-lab");
  EXPECT_EQ(doc["origin"].asString(), "sim");
  return doc["samples"];
}

void expectAll(const Json::Value &samples, bool valid, const std::string &reason)
{
  for (const char *name : {"auv_estimator", "auv_attitude", "auv_depth", "auv_pressure"})
  {
    EXPECT_EQ(samples[name]["valid"].asBool(), valid) << name;
    EXPECT_EQ(samples[name]["reason"].asString(), reason) << name;
    EXPECT_EQ(samples[name]["ttl_ms"].asInt(), 250) << name;
  }
}

TEST(Telemetry, OneReportBecomesFourGroups)
{
  Summary summary("auv2-lab", "test", "sim");
  summary.onEstimate(example(), 100000);
  const auto s = read(summary, 130000);
  expectAll(s, true, "ok");
  EXPECT_EQ(s["auv_attitude"]["age_ms"].asInt(), 30);
  EXPECT_NEAR(s["auv_attitude"]["data"]["pitch_deg"].asDouble(), 30., 1e-7);
  EXPECT_NEAR(s["auv_attitude"]["data"]["roll_deg"].asDouble(), 0., 1e-7);
  EXPECT_TRUE(s["auv_attitude"]["data"]["yaw_deg"].isNull()); // 没有绝对航向
  EXPECT_DOUBLE_EQ(s["auv_depth"]["data"]["depth_m"].asDouble(), 0.3);
  EXPECT_DOUBLE_EQ(s["auv_depth"]["data"]["vertical_speed_m_s"].asDouble(), -0.02);
  EXPECT_DOUBLE_EQ(s["auv_pressure"]["data"]["pressure_pa"].asDouble(), 104243.);
  EXPECT_EQ(s["auv_pressure"]["data"]["device_id"].asUInt(), kWater);
  EXPECT_TRUE(s["auv_estimator"]["data"]["disarmed"].asBool());
  // 四组各用自己真实的时刻。
  EXPECT_EQ(s["auv_estimator"]["sample_us"].asInt64(), 10002000);
  EXPECT_EQ(s["auv_attitude"]["sample_us"].asInt64(), 10000000);
  EXPECT_EQ(s["auv_depth"]["sample_us"].asInt64(), 10000000);
  EXPECT_EQ(s["auv_pressure"]["sample_us"].asInt64(), 9990000);
}

TEST(Telemetry, StaleOnlyWhileReportsAreMissing)
{
  Summary summary("auv2-lab", "test", "sim");
  expectAll(read(summary, 5000), false, "waiting");
  auto r = example();
  summary.onEstimate(r, 100000);
  expectAll(read(summary, 349999), true, "ok");
  const auto stale = read(summary, 350000);
  expectAll(stale, false, "stale");
  EXPECT_TRUE(stale["auv_attitude"]["data"]["roll_deg"].isNull());
  EXPECT_TRUE(stale["auv_depth"]["data"]["depth_m"].isNull());
  EXPECT_TRUE(stale["auv_pressure"]["data"]["pressure_pa"].isNull());
  EXPECT_TRUE(stale["auv_estimator"]["data"]["disarmed"].isNull());
  // 估计器重启后时间和计数都从头来，第一份报告就恢复。
  r.header.stamp.sec = 1;
  r.report_us = 1002000;
  summary.onEstimate(r, 900000);
  expectAll(read(summary, 900000), true, "ok");
}

TEST(Telemetry, InvalidGroupSaysWhy)
{
  Summary summary("auv2-lab", "test", "sim");
  auto r = example();
  r.pressure_check = "timeout";
  r.depth_valid = false;
  summary.onEstimate(r, 100000);
  auto s = read(summary, 100000);
  EXPECT_TRUE(s["auv_attitude"]["valid"].asBool()); // 水压停了不影响姿态
  EXPECT_EQ(s["auv_depth"]["reason"].asString(), "timeout");
  EXPECT_FALSE(s["auv_pressure"]["valid"].asBool());
  EXPECT_EQ(s["auv_pressure"]["reason"].asString(), "timeout");

  r.pressure_check = "ok"; // 刚恢复，水压正常，等下一次水压来定深度
  summary.onEstimate(r, 100000);
  s = read(summary, 100000);
  EXPECT_EQ(s["auv_depth"]["reason"].asString(), "waiting");
  EXPECT_TRUE(s["auv_pressure"]["valid"].asBool());

  r.attitude_valid = false;
  r.imu_check = "timeout";
  r.q_local_frd.w = std::nan("");
  summary.onEstimate(r, 100000);
  s = read(summary, 100000);
  EXPECT_EQ(s["auv_attitude"]["reason"].asString(), "timeout");
  EXPECT_EQ(s["auv_depth"]["reason"].asString(), "timeout");
  EXPECT_TRUE(s["auv_attitude"]["data"]["pitch_deg"].isNull());
  EXPECT_TRUE(s["auv_estimator"]["valid"].asBool()); // 诊断和水压照常显示
  EXPECT_TRUE(s["auv_estimator"]["data"]["disarmed"].asBool());
  EXPECT_TRUE(s["auv_pressure"]["valid"].asBool());
}

TEST(Telemetry, WaterIsFoundByDeviceId)
{
  Summary summary("auv2-lab", "test", "sim");
  auto r = example();
  std::swap(r.pressure_sources[0], r.pressure_sources[1]);
  summary.onEstimate(r, 100000);
  EXPECT_DOUBLE_EQ(read(summary, 100000)["auv_pressure"]["data"]["pressure_pa"].asDouble(),
                   104243.);
  // 没配置水压计时，不拿板上气压代替。
  r.water_device_id = 0;
  r.pressure_check = "unconfigured";
  summary.onEstimate(r, 100000);
  const auto s = read(summary, 100000);
  EXPECT_FALSE(s["auv_pressure"]["valid"].asBool());
  EXPECT_EQ(s["auv_pressure"]["reason"].asString(), "unconfigured");
  EXPECT_TRUE(s["auv_pressure"]["data"]["pressure_pa"].isNull());
}

TEST(Telemetry, CountersAreShownAndDoNotBlankData)
{
  Summary summary("auv2-lab", "test", "sim");
  auto r = example();
  summary.onEstimate(r, 100000);
  r.imu_short_gaps = 12;
  r.imu_interruptions = 2;
  r.reset_count = 1;
  r.depth_reset_count = 3;
  r.last_imu_fault = "gap";
  r.last_imu_fault_us = 9000000;
  r.status_fresh = false; // 不知道是否上锁
  summary.onEstimate(r, 120000);
  const auto s = read(summary, 120000);
  expectAll(s, true, "ok");
  const auto &d = s["auv_estimator"]["data"];
  EXPECT_EQ(d["imu_short_gaps"].asUInt64(), 12u);
  EXPECT_EQ(d["imu_interruptions"].asUInt64(), 2u);
  EXPECT_EQ(d["reset_count"].asUInt64(), 1u);
  EXPECT_EQ(d["depth_reset_count"].asUInt(), 3u);
  EXPECT_EQ(d["last_imu_fault"].asString(), "gap");
  EXPECT_EQ(d["last_imu_fault_us"].asInt64(), 9000000);
  EXPECT_FALSE(d["status_fresh"].asBool());
  EXPECT_TRUE(d["disarmed"].isNull());
}
} // namespace
} // namespace rov_auv2::gateway
