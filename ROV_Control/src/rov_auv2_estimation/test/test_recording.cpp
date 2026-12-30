// 用合成录包走一遍真实的 ROS 消息、解码、会话和估计。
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
constexpr std::uint32_t water = 42; // 仅为合成测试的探头号
constexpr std::uint32_t board = 4028193;
const std::string dvl_topic = "/auv2/sensors/bottom_track";

template <class Message>
void topic(rosbag2_cpp::Writer &writer, const std::string &name, bool damage_hash = false)
{
  rosbag2_storage::TopicMetadata m;
  m.name = name;
  m.serialization_format = "cdr";
  m.type = rosidl_generator_traits::name<Message>();
  m.type_description_hash = expectedHash<Message>();
  if (damage_hash)
  {
    m.type_description_hash.back() = m.type_description_hash.back() == '0' ? '1' : '0';
  }
  writer.create_topic(m);
}

// 录包里要制造的异常。k 为 IMU 帧号，每帧 5 ms。
struct Faults
{
  bool damage_hash = false;
  bool status = true;          // 有没有飞控状态
  int imu_missing_from = 9999; // 丢掉从这一帧起的 imu_missing_count 帧
  int imu_missing_count = 0;
  double depth_step_m = 0.0; // 8 s 起水压多出这么多，一直保持
  int bottom_lost_from = 9999;
};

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
    cfg_.water_id = water;
    cfg_.dvl_enabled = true;
  }

  void TearDown() override
  {
    if (!owned_.empty())
    {
      fs::remove_all(owned_);
    }
  }

  // 10 s 合成真值。静止 6 s 后按半余弦曲线在 2 s 内向下移动 0.1 m，再静止 2 s。
  // 压力和速度在同刻 IMU 之后写入，覆盖迟到重算的路径。
  Recording run(const Faults &faults)
  {
    fs::remove_all(path_);
    rosbag2_cpp::Writer w;
    rosbag2_storage::StorageOptions storage;
    storage.uri = path_;
    storage.storage_id = "mcap";
    w.open(storage);
    topic<io::Status>(w, io::kStatus);
    topic<io::Imu>(w, io::kImu);
    topic<io::Baro>(w, io::kPressure[0], faults.damage_hash);
    topic<io::Baro>(w, io::kPressure[1]);
    topic<io::Bottom>(w, dvl_topic);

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
      if (k % 100 == 0 && faults.status)
      {
        io::Status status;
        status.timestamp = sample;
        status.arming_state = io::Status::ARMING_STATE_DISARMED;
        w.write(status, io::kStatus, received);
      }
      if (k < faults.imu_missing_from || k >= faults.imu_missing_from + faults.imu_missing_count)
      {
        io::Imu imu;
        imu.timestamp = sample;
        imu.gyro_integral_dt = imu.accelerometer_integral_dt = 5000;
        imu.accelerometer_m_s2[2] = float(-9.81 + accel);
        w.write(imu, io::kImu, received);
      }
      if (k % 10 == 0)
      {
        // 水压故意放在话题 0，证明按设备号认，不按话题序号认。
        for (int i = 0; i < 2; ++i)
        {
          io::Baro baro;
          baro.timestamp = sample;
          // MS5837 驱动发布前已把采样时刻回推 8860 µs。
          baro.timestamp_sample = i == 0 ? sample - 8860 : sample;
          const double at_probe = t - 0.00886;
          const double probe_depth =
              at_probe <= 0 ? 0
                            : (at_probe >= 2 ? 0.1 : 0.05 * (1 - std::cos(frequency * at_probe)));
          baro.temperature = 22.0f;
          const double step = k >= 1600 ? faults.depth_step_m : 0;
          baro.pressure = i == 0 ? float(101300 + 9810 * (probe_depth + step)) : 101000.0f;
          baro.device_id = i == 0 ? water : board;
          w.write(baro, io::kPressure[i], received);
        }
      }
      if (k % 20 == 0)
      {
        io::Bottom v;
        v.header.stamp = rclcpp::Time(sample * 1000, RCL_SYSTEM_TIME);
        v.header.frame_id = "dvl_sensor";
        v.bottom_lock = k < faults.bottom_lost_from;
        v.velocity_m_s.z = speed;
        v.covariance_m2_s2 = {.001, 0, 0, 0, .001, 0, 0, 0, .001};
        w.write(v, dvl_topic, received);
      }
    }
    w.close();
    return readRecording(cfg_, path_);
  }

  SessionConfig cfg_;
  std::string path_;
  fs::path owned_;
};

TEST_F(RecordTest, KnownDepthAndDvl)
{
  const auto r = run({});
  EXPECT_TRUE(r.passed);
  EXPECT_EQ(r.records, 21u + 2001u + 402u + 101u); // 状态、IMU、两路压力、DVL
  EXPECT_EQ(r.session.counts().imu_packets, 2001u);
  EXPECT_EQ(r.session.counts().imu_rejected, 0u);
  EXPECT_EQ(r.session.pressureReadings()[0].last.device_id, water);
  EXPECT_EQ(r.session.pressureReadings()[1].last.device_id, board);
  EXPECT_EQ(r.session.pressureReadings()[0].packets, 201u);
  EXPECT_EQ(r.first_attitude_us, start - 1000); // 第一帧 IMU
  EXPECT_EQ(r.end.last_depth_us, start + 10000000 - 1000 - 8860);
  EXPECT_NEAR(r.end.depth_m, 0.1, 0.002);
  EXPECT_NEAR(r.end.velocity_frd_m_s.norm(), 0.0, 0.002);
  EXPECT_TRUE(r.session.locked(r.received_us));

  // 没有水压计时，姿态和对底速度照常可用，深度始终无效，不拿板上气压代替。
  cfg_.water_id = 0;
  const auto no_water = readRecording(cfg_, path_);
  EXPECT_TRUE(no_water.passed);
  EXPECT_FALSE(no_water.end.depth_valid);
  EXPECT_EQ(no_water.end.diagnostics.accept_depth, 0u);
  // 填了录包里没有的探头，回放要报不通过。
  cfg_.water_id = 43;
  EXPECT_FALSE(readRecording(cfg_, path_).passed);
}

TEST_F(RecordTest, AttitudeDoesNotNeedVehicleStatus)
{
  Faults faults;
  faults.status = false;
  const auto r = run(faults);
  EXPECT_TRUE(r.passed);
  EXPECT_FALSE(r.session.statusFresh(r.received_us));
}

TEST_F(RecordTest, PressureStepIsFollowedWithoutLosingDepth)
{
  // 8 s 起水压多出 3 m。先拒收 10 次共 0.5 s，再以探头为准，期间深度一直有效。
  Faults faults;
  faults.depth_step_m = 3;
  const auto r = run(faults);
  EXPECT_TRUE(r.passed);
  EXPECT_NEAR(r.end.depth_m, 3.1, .003);
  EXPECT_EQ(r.end.diagnostics.depth_reset_count, 1u);
  EXPECT_EQ(r.end.resets, 0u);
}

TEST_F(RecordTest, OneLostFrameWithPressureInside)
{
  // k=1399 没有 IMU。k=1400 时到达的水压采样回推 8860 µs，落在这段 10 ms 的空档里。
  Faults faults;
  faults.imu_missing_from = 1399;
  faults.imu_missing_count = 1;
  const auto r = run(faults);
  EXPECT_TRUE(r.passed);
  EXPECT_EQ(r.session.counts().imu_packets, 2000u);
  EXPECT_EQ(r.session.counts().imu_short_gaps, 1u);
  EXPECT_EQ(r.session.counts().imu_interruptions, 0u);
  EXPECT_NEAR(r.end.depth_m, 0.1, 0.002);
}

TEST_F(RecordTest, InterruptionIsReportedEvenAfterRecovery)
{
  // 断流 0.6 s 后恢复。末尾三项都有效，但整段不能算连续。
  Faults faults;
  faults.imu_missing_from = 1000;
  faults.imu_missing_count = 120;
  const auto r = run(faults);
  EXPECT_TRUE(r.end.attitude_valid && r.end.depth_valid && r.end.velocity_valid);
  EXPECT_EQ(r.session.counts().imu_interruptions, 1u);
  EXPECT_TRUE(r.continuity_lost);
  EXPECT_FALSE(r.passed);
}

TEST_F(RecordTest, LostBottomLockOnlyAffectsVelocity)
{
  Faults faults;
  faults.bottom_lost_from = 1850; // 最后 0.75 s 失锁
  const auto r = run(faults);
  EXPECT_TRUE(r.end.attitude_valid);
  EXPECT_TRUE(r.end.depth_valid);
  EXPECT_FALSE(r.end.velocity_valid);
  EXPECT_FALSE(r.end.velocity_frd_m_s.allFinite());
  EXPECT_FALSE(r.passed);
}

TEST_F(RecordTest, RefuseWrongPressureSchema)
{
  // 消息字段与本机不同时，照旧解码只会得到乱数。
  Faults faults;
  faults.damage_hash = true;
  EXPECT_THROW(run(faults), std::runtime_error);
}
} // namespace
} // namespace rov_auv2
