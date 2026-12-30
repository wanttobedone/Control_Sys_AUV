#include "rov_auv2_estimation/recording.h"
#include "rov_auv2_estimation/px4_io.h"

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <set>
#include <stdexcept>

namespace rov_auv2
{
namespace
{
const std::string kBottomTopic = std::string("/auv2/") + io::kDvl;

template <class Msg> void checkType(const rosbag2_storage::TopicMetadata &topic)
{
  if (topic.type != rosidl_generator_traits::name<Msg>() || topic.serialization_format != "cdr" ||
      topic.type_description_hash != expectedHash<Msg>())
  {
    throw std::runtime_error(topic.name + " 的消息定义与本机编译的 px4_msgs 不同。录包 " +
                             topic.type_description_hash + "，本机 " + expectedHash<Msg>());
  }
}

void checkTopics(rosbag2_cpp::Reader &reader, const SessionConfig &cfg)
{
  std::set<std::string> present;
  for (const auto &topic : reader.get_all_topics_and_types())
  {
    const auto &name = topic.name;
    present.insert(name);
    if (name == io::kStatus)
    {
      checkType<io::Status>(topic);
    }
    else if (name == io::kImu)
    {
      checkType<io::Imu>(topic);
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
  if (!present.count(io::kImu))
  {
    throw std::runtime_error(std::string("录包没有 ") + io::kImu);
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
  bool depth_seen = false;
  bool velocity_seen = false;
  Time now = 0;
  while (reader.has_next())
  {
    const auto m = reader.read_next();
    const auto &name = m->topic_name;
    now = m->recv_timestamp / 1000;
    ++result.records;
    if (name == io::kStatus)
    {
      io::receive(session, decode<io::Status>(*m), now);
    }
    else if (name == io::kImu)
    {
      io::receive(session, decode<io::Imu>(*m), now);
    }
    else if (name == io::kPressure[0] || name == io::kPressure[1])
    {
      io::receivePressure(session, decode<io::Baro>(*m), name == io::kPressure[0] ? 0 : 1, now);
    }
    else if (name == kBottomTopic && cfg.dvl_enabled)
    {
      io::receive(session, decode<io::Bottom>(*m), now);
    }
    // 每条记录之后都看一次。深度和速度可以晚于姿态，各自从第一次有效开始算。
    const auto z = session.estimate(now);
    if (result.first_attitude_us == 0 && z.attitude_valid)
    {
      result.first_attitude_us = z.stamp_us;
    }
    result.continuity_lost |= (result.first_attitude_us > 0 && !z.attitude_valid) ||
                              (depth_seen && !z.depth_valid) ||
                              (velocity_seen && !z.velocity_valid);
    depth_seen |= z.depth_valid;
    velocity_seen |= z.velocity_valid;
  }
  result.received_us = now;
  result.end = session.estimate(now);
  // 断流期间若一条记录都没有，上面逐条检查看不出来，由断流次数补上。
  result.continuity_lost |= session.counts().imu_interruptions > 0;
  result.passed = !result.continuity_lost && result.end.attitude_valid &&
                  (cfg.water_id == 0 || result.end.depth_valid) &&
                  (!cfg.dvl_enabled || result.end.velocity_valid);
  return result;
}
} // namespace rov_auv2
