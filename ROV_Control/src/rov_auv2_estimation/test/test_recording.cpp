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
                bool lost = false)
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
      if (k % 100 == 0)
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
        air.baro_device_id = wrong_air && k >= 1800 ? 42 : 4028193;
        air.timestamp = air.timestamp_sample = sample;
        w.write(air, io::kAir, received);
      }
      io::Imu imu;
      imu.timestamp = sample;
      imu.gyro_integral_dt = imu.accelerometer_integral_dt = 5000;
      imu.accelerometer_m_s2[2] = float(-9.81 + accel);
      w.write(imu, io::kImu, received);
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
          baro.pressure = i == 0 ? float(101300 + 9810 * probe_depth) : 101000.0f;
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
  std::string path_;
  fs::path owned_;
};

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
