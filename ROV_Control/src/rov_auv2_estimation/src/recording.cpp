#include "rov_auv2_estimation/recording.h"
#include "rov_auv2_estimation/px4_io.h"

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <set>

// 直接读 MCAP，不创建 ROS 节点，不使用 ros2 bag play。按接收时间驱动与台架相同的会话。
// 真实消息的时间戳和各自积分时间均保持不变。其它话题只计数，不读取飞控姿态作为反馈。
namespace rov_auv2
{
namespace
{
const std::string kBottomTopic = std::string("/auv2/") + io::kDvl;

template <class Msg> void checkType(const rosbag2_storage::TopicMetadata &topic)
{
  if (topic.type != rosidl_generator_traits::name<Msg>() || topic.serialization_format != "cdr" ||
      topic.type_description_hash != io::expectedHash<Msg>())
  {
    throw std::runtime_error(topic.name + " 类型、CDR 格式或 RIHS 摘要不匹配，拒绝解码。实收 " +
                             topic.type_description_hash + "，本地 " + io::expectedHash<Msg>());
  }
}

void checkTopics(rosbag2_cpp::Reader &reader, const SessionConfig &cfg)
{
  std::set<std::string> present;
  for (const auto &topic : reader.get_all_topics_and_types())
  {
    const auto &name = topic.name;
    if (!present.insert(name).second)
    {
      throw std::runtime_error("重复话题 " + name);
    }
    if (name == io::kStatus)
    {
      checkType<io::Status>(topic);
    }
    else if (name.rfind("/fmu/out/vehicle_status", 0) == 0 &&
             topic.type == "px4_msgs/msg/VehicleStatus")
    {
      throw std::runtime_error("录包为 " + name + "，本程序要求 " + io::kStatus +
                               "，拒绝跨版本解码");
    }
    else if (name == io::kImu)
    {
      checkType<io::Imu>(topic);
    }
    else if (name == io::kAir)
    {
      checkType<io::Air>(topic);
    }
    else if (name == io::kPressure[0] || name == io::kPressure[1])
    {
      checkType<io::Baro>(topic);
    }
    else if (name == kBottomTopic && cfg.dvl_enabled)
    {
      checkType<io::Bottom>(topic);
    }
  }
  if (!present.count(io::kStatus) || !present.count(io::kImu))
  {
    throw std::runtime_error("缺少必需的 " + io::kStatus + " 或 " + io::kImu);
  }
  if (cfg.adapter.water_id && (!present.count(io::kAir) || (!present.count(io::kPressure[0]) &&
                                                            !present.count(io::kPressure[1]))))
  {
    throw std::runtime_error("指定了外压设备，但录包缺少压力实例或气压选源");
  }
  if (cfg.dvl_enabled && !present.count(kBottomTopic))
  {
    throw std::runtime_error("已启用对底速度，但录包缺少 " + kBottomTopic);
  }
}

template <class Msg> Msg decode(const rosbag2_storage::SerializedBagMessage &record)
{
  rclcpp::SerializedMessage bytes(*record.serialized_data);
  rclcpp::Serialization<Msg> codec;
  Msg value;
  codec.deserialize_message(&bytes, &value);
  return value;
}
} // namespace

Recording readRecording(const SessionConfig &cfg, const std::string &path)
{
  rosbag2_cpp::Reader reader;
  reader.open(path);
  checkTopics(reader, cfg);
  Recording result(cfg);
  auto &session = result.session;
  Time now = 0;
  Time first_aligned = 0;
  std::uint64_t records = 0;
  while (reader.has_next())
  {
    const auto m = reader.read_next();
    now = m->recv_timestamp / 1000;
    ++records;
    if (now <= 0)
    {
      throw std::runtime_error("无效的录包接收时间");
    }
    const auto &name = m->topic_name;
    if (name == io::kStatus)
    {
      io::receive(session, decode<io::Status>(*m), now);
    }
    else if (name == io::kImu)
    {
      io::receive(session, decode<io::Imu>(*m), now);
    }
    else if (name == io::kAir)
    {
      io::receive(session, decode<io::Air>(*m), now);
    }
    else if (name == io::kPressure[0] || name == io::kPressure[1])
    {
      io::receivePressure(session, decode<io::Baro>(*m), name == io::kPressure[0] ? 0 : 1, now);
    }
    else if (name == kBottomTopic && cfg.dvl_enabled)
    {
      io::receive(session, decode<io::Bottom>(*m), now);
    }
    if (!first_aligned)
    {
      const auto out = session.estimate(now);
      if (out.attitude_valid)
      {
        first_aligned = out.stamp_us;
      }
    }
  }
  const auto z = session.estimate(now);
  result.end = z;
  result.records = records;
  result.received_us = now;
  result.first_alignment_us = first_aligned;
  // 外压 ID 为 0 时仍可回放早期的纯 IMU 包。指定了外压源就必须验证末帧深度。
  result.passed = session.locked(now) && !session.counts().armed_reports && z.attitude_valid &&
                  (cfg.adapter.water_id == 0 || z.depth_valid) &&
                  (!cfg.dvl_enabled || z.velocity_valid);
  return result;
}
} // namespace rov_auv2
