#include "rov_auv2_estimation/config.h"
#include "rov_auv2_estimation/px4_io.h"
#include "rov_auv2_estimation/recording.h"
#include <chrono>
#include <cmath>
#include <filesystem>
#include <gtest/gtest.h>
#include <rosbag2_cpp/writer.hpp>

namespace rov_auv2
{
namespace
{
namespace fs = std::filesystem;
constexpr Time start = 1797488777000000;
const std::string dvl_topic = "/auv2/sensors/bottom_track";

template <class Message>
void topic(rosbag2_cpp::Writer &writer, const std::string &name, bool damage_hash = false)
{
  rosbag2_storage::TopicMetadata m;
  m.name = name;
  m.serialization_format = "cdr";
  m.type = rosidl_generator_traits::name<Message>();
  m.type_description_hash = io::expectedHash<Message>();
  if (damage_hash)
  {
    m.type_description_hash.back() = m.type_description_hash.back() == '0' ? '1' : '0';
  }
  writer.create_topic(m);
}

template <class Pressure> void markExternal(Pressure &baro, bool value)
{
  if constexpr (io::HasExternal<Pressure>::value)
  {
    baro.is_external = value;
  }
}

class RecordTest : public testing::Test
{
protected:
  void SetUp() override
  {
    const auto clock = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto folder = fs::current_path() / ("auv2_mcap_" + std::to_string(clock));
    ASSERT_TRUE(fs::create_directory(folder));
    owned_ = folder;
    path_ = (owned_ / "sample").string();
    cfg_ = loadConfig(AUV2_CONFIG);
    cfg_.adapter.water_id = 42; // 仅为合成测试探头号
    cfg_.dvl_enabled = true;
  }

  void TearDown() override
  {
    if (!owned_.empty())
    {
      fs::remove_all(owned_);
    }
  }

  void writeBag(bool damage_hash = false, bool armed = false, bool wrong_air = false,
                bool lost = false, int missing_imu = -1, int wrong_air_end = 2001)
  {
    rosbag2_cpp::Writer w;
    rosbag2_storage::StorageOptions storage;
    storage.uri = path_;
    storage.storage_id = "mcap";
    w.open(storage);
    topic<io::Status>(w, io::kStatus);
    topic<io::Imu>(w, io::kImu);
    topic<io::Baro>(w, io::kPressure[0], damage_hash);
    topic<io::Baro>(w, io::kPressure[1]);
    topic<io::Air>(w, io::kAir);
    topic<io::Bottom>(w, dvl_topic);

    // 10 s 合成真值。静止 6 s 后按半余弦曲线在 2 s 内向下移动 0.1 m，再静止 2 s。
    // 全部消息只写入文件。压力和速度在同刻 IMU 之后写入，覆盖迟到重放路径。
    const double frequency = std::acos(-1.0) / 2;
    for (int k = 0; k <= 2000; ++k)
    {
      const Time now = start + 5000 * k;
      const Time sample = now - 1000;
      const rclcpp::Time received(now * 1000, RCL_SYSTEM_TIME);
      const double t = 0.005 * k - 6;
      const bool moving = t >= 0 && t < 2;
      const double speed = moving ? 0.05 * frequency * std::sin(frequency * t) : 0;
      const double accel = moving ? 0.05 * frequency * frequency * std::cos(frequency * t) : 0;
      if (k % 100 == 0 && !(omit_status_ && k >= 1200 && k <= 1600))
      {
        io::Status status;
        status.timestamp = sample;
        status.system_id = 1;
        status.arming_state =
            armed && k == 100 ? io::Status::ARMING_STATE_ARMED : io::Status::ARMING_STATE_DISARMED;
        w.write(status, io::kStatus, received);
      }
      if (k % 40 == 0)
      {
        io::Air air;
        air.baro_device_id = wrong_air && k >= 1800 && k < wrong_air_end ? 42 : 4028193;
        air.timestamp = air.timestamp_sample = sample;
        w.write(air, io::kAir, received);
      }
      io::Imu imu;
      imu.timestamp = sample;
      imu.gyro_integral_dt = imu.accelerometer_integral_dt = 5000;
      imu.accelerometer_m_s2[2] = float(-9.81 + accel);
      if (k != missing_imu)
      {
        // 单独提前一个没有其他同刻观测的接收事件，保持顺序及源时刻不动。
        // 源时刻领先 300 μs 仍在容差内，逐条检查不能误报运行段失效。
        const auto imu_received =
            k == 1511 ? rclcpp::Time((sample - 300) * 1000, RCL_SYSTEM_TIME) : received;
        w.write(imu, io::kImu, imu_received);
      }
      if (k % 10 == 0)
      {
        // 此处外压故意占用实例 0。内置气压 101000 Pa 与外压数据分离。
        for (int i = 0; i < 2; ++i)
        {
          io::Baro baro;
          baro.timestamp = sample;
          // 候选 MS5837 驱动在发布前已回推 8860 µs。构造该历史时刻的水压，
          // 确认适配层不会把压力当作与发布同刻，或再次重复回推。
          baro.timestamp_sample = i == 0 ? sample - 8860 : sample;
          const double at_probe = t - 0.00886;
          const double probe_depth =
              at_probe <= 0 ? 0
                            : (at_probe >= 2 ? 0.1 : 0.05 * (1 - std::cos(frequency * at_probe)));
          baro.temperature = 22.0f;
          const double step = k >= 1600 ? late_depth_step_m_ : 0;
          baro.pressure = i == 0 ? float(101300 + 9810 * (probe_depth + step)) : 101000.0f;
          baro.device_id = i == 0 ? 42 : 4028193;
          markExternal(baro, i == 0);
          w.write(baro, io::kPressure[i], received);
        }
      }
      if (k % 20 == 0)
      {
        io::Bottom v;
        v.header.stamp = rclcpp::Time(sample * 1000, RCL_SYSTEM_TIME);
        v.header.frame_id = "dvl_sensor";
        v.bottom_lock = !lost || k < 1900;
        v.velocity_m_s.z = speed;
        v.covariance_m2_s2 = {.001, 0, 0, 0, .001, 0, 0, 0, .001};
        w.write(v, dvl_topic, received);
      }
    }
    w.close();
  }

  SessionConfig cfg_;
  bool omit_status_ = false;
  double late_depth_step_m_ = 0;
  std::string path_;
  fs::path owned_;
};

TEST_F(RecordTest, StatusLossOnlyFailsBenchEvidence)
{
  omit_status_ = true;
  writeBag();
  const auto r = readRecording(cfg_, path_);
  EXPECT_TRUE(r.lock_lost);
  EXPECT_TRUE(r.session.locked(r.received_us));
  EXPECT_TRUE(r.end.attitude_valid);
  EXPECT_TRUE(r.end.depth_valid);
  EXPECT_FALSE(r.continuity_lost);
  EXPECT_FALSE(r.passed);
}

TEST_F(RecordTest, KnownDepthAndDvl)
{
  writeBag();
  const auto result = readRecording(cfg_, path_);
  ASSERT_TRUE(result.passed);
  EXPECT_EQ(result.records, 21u + 51u + 2001u + 402u + 101u);
  EXPECT_EQ(result.session.counts().pressure_packets, 402u);
  EXPECT_EQ(result.session.counts().imu_steps, 2001u);
  EXPECT_DOUBLE_EQ(result.session.surfacePa(), 101300.0);
  EXPECT_EQ(result.session.pressureSources()[0].last.device_id, 42u);
  EXPECT_EQ(result.session.pressureSources()[1].last.device_id, 4028193u);
  EXPECT_EQ(result.session.pressureSources()[0].last.is_external.has_value(),
            io::Status::MESSAGE_VERSION == 5);
  EXPECT_EQ(result.end.last_depth_us, start + 10000000 - 1000 - 8860);
  EXPECT_GT(result.end.replayed_steps, result.end.diagnostics.accept_depth);
  EXPECT_GT(result.end.diagnostics.accept_depth, 20u);
  EXPECT_GT(result.end.diagnostics.accept_dvl, 20u);
  EXPECT_NEAR(result.end.depth_m, 0.1, 0.002);
  EXPECT_NEAR(result.end.velocity_frd_m_s.norm(), 0.0, 0.002);
  EXPECT_FALSE(result.end.xy_valid);
  EXPECT_FALSE(result.end.absolute_heading_valid);

  // 压力未选源时同一录包仍可独立接受姿态和对底速度，也不能拿空气压代替水压。
  cfg_.adapter.water_id = 0;
  const auto no_water = readRecording(cfg_, path_);
  EXPECT_TRUE(no_water.passed);
  EXPECT_TRUE(no_water.end.attitude_valid);
  EXPECT_FALSE(no_water.end.depth_valid);
  EXPECT_TRUE(std::isnan(no_water.end.depth_m));
  EXPECT_EQ(no_water.end.diagnostics.accept_depth, 0u);
  // 配置了不存在的外压源时，回放必须报告缺失。
  cfg_.adapter.water_id = 43;
  EXPECT_FALSE(readRecording(cfg_, path_).passed);
}

TEST_F(RecordTest, RecoveryDoesNotHideLossOrDoubleCountTilt)
{
  // 8 s 时仅对外压叠加相当于 3 m 的持续阶跃。第 9 s 触发垂向恢复，
  // 末帧深度应跟上新值。回放仍须报告中途无效，不能按末帧宣布全程通过。
  late_depth_step_m_ = 3;
  writeBag();
  const auto recovered = readRecording(cfg_, path_);
  EXPECT_FALSE(recovered.passed);
  EXPECT_TRUE(recovered.continuity_lost);
  ASSERT_TRUE(recovered.end.attitude_valid);
  ASSERT_TRUE(recovered.end.depth_valid);
  EXPECT_NEAR(recovered.end.depth_m, 3.1, .003);
  EXPECT_EQ(recovered.end.resets, 0u);
  EXPECT_EQ(recovered.end.diagnostics.depth_reset_count, 1u);
  // 对齐后约 5 s，前 0.2 s 不校正。延迟的压力和 DVL 不得让同一次更新计数两次。
  EXPECT_EQ(recovered.end.diagnostics.accept_tilt, 96u);
  cfg_.estimator.depth_recovery_us = 0;
  cfg_.estimator.tilt_enabled = false;
  const auto disabled = readRecording(cfg_, path_);
  EXPECT_FALSE(disabled.end.depth_valid);
  EXPECT_EQ(disabled.end.diagnostics.depth_reset_count, 0u);
  EXPECT_EQ(disabled.end.diagnostics.accept_tilt, 0u);
}

TEST_F(RecordTest, ShortGapAndDelayedDepthCountOnce)
{
  // k=1399 没有 IMU。k=1400 时随后到达的水压采样回推 8860 μs，
  // 落在这段 10 ms 的前半段。重放真实 IMU 时不能重复计数。
  writeBag(false, false, false, false, 1399);
  const auto result = readRecording(cfg_, path_);
  EXPECT_TRUE(result.passed);
  EXPECT_FALSE(result.continuity_lost);
  EXPECT_TRUE(result.end.attitude_valid);
  EXPECT_TRUE(result.end.depth_valid);
  EXPECT_TRUE(result.end.velocity_valid);
  EXPECT_NEAR(result.end.depth_m, 0.1, 0.002);
  EXPECT_EQ(result.session.counts().imu_steps, 2000u);
  EXPECT_EQ(result.session.counts().imu_short_gaps, 1u);
  EXPECT_EQ(result.session.counts().last_gap_missing_us, 5000);
  EXPECT_EQ(result.session.counts().last_short_gap_us, start + 7000000 - 1000);
  EXPECT_EQ(result.end.resets, 0u);
  EXPECT_FALSE(result.session.imuDegraded());

  // 同一个包关闭近似后发生重置。缩短本用例的静止对齐，使结束前足以重新对齐。
  // 末态虽已恢复，整段验收仍须失败。
  cfg_.adapter.imu_short_gap_period_us = 0;
  cfg_.estimator.alignment_duration_us = 500000;
  const auto strict = readRecording(cfg_, path_);
  ASSERT_TRUE(strict.end.attitude_valid && strict.end.depth_valid && strict.end.velocity_valid);
  EXPECT_EQ(strict.session.counts().imu_interruptions_after_alignment, 1u);
  EXPECT_TRUE(strict.continuity_lost);
  EXPECT_FALSE(strict.passed);
}

TEST_F(RecordTest, TransientAirConflictFailsDespiteRecovery)
{
  // 空气选源错误持续 200 ms，末段恢复。仅由深度有效位中途撤销就应判失败。
  writeBag(false, false, true, false, -1, 1840);
  const auto result = readRecording(cfg_, path_);
  EXPECT_TRUE(result.end.attitude_valid && result.end.depth_valid && result.end.velocity_valid);
  EXPECT_EQ(result.end.resets, 0u);
  EXPECT_TRUE(result.continuity_lost);
  EXPECT_FALSE(result.passed);
}

TEST_F(RecordTest, RefuseWrongPressureSchema)
{
  writeBag(true);
  EXPECT_THROW(readRecording(cfg_, path_), std::runtime_error);
}

TEST_F(RecordTest, NonDisarmedReportIsRememberedAfterRecovery)
{
  writeBag(false, true);
  const auto r = readRecording(cfg_, path_);
  EXPECT_TRUE(r.end.attitude_valid);
  EXPECT_EQ(r.session.counts().armed_reports, 1u);
  EXPECT_FALSE(r.passed);
}

TEST_F(RecordTest, RevokeOnlyAffectedObservations)
{
  writeBag(false, false, true, true);
  const auto r = readRecording(cfg_, path_);
  EXPECT_TRUE(r.end.attitude_valid);
  EXPECT_FALSE(r.end.depth_valid);
  EXPECT_FALSE(r.end.velocity_valid);
  EXPECT_FALSE(r.passed);
  EXPECT_EQ(r.session.airId(), 42u);
  EXPECT_DOUBLE_EQ(r.session.surfacePa(), 101300.0);
  EXPECT_FALSE(r.end.velocity_frd_m_s.allFinite());
}
} // namespace
} // namespace rov_auv2
