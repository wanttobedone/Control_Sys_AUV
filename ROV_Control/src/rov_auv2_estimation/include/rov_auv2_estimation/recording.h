#pragma once

#include "rov_auv2_estimation/session.h"
#include <iomanip>
#include <rosidl_typesupport_cpp/message_type_support.hpp>
#include <sstream>
#include <string>

// 离线读取 MCAP 录包，走与实时节点相同的会话和估计。
namespace rov_auv2
{
// 本机编译的消息定义摘要，格式同录包元数据，例如 RIHS01_xxxx。
// 字段的个数、类型或次序有一处不同，摘要就不同，用来挡住拿错 px4_msgs 版本的回放。
template <class Msg> std::string expectedHash()
{
  const auto *support = rosidl_typesupport_cpp::get_message_type_support_handle<Msg>();
  const auto &hash = *support->get_type_hash_func(support);
  std::ostringstream out;
  out << "RIHS" << std::hex << std::setfill('0') << std::setw(2) << int(hash.version) << '_';
  for (const auto byte : hash.value)
  {
    out << std::setw(2) << int(byte);
  }
  return out.str();
}

struct Recording
{
  explicit Recording(const SessionConfig &cfg) : session(cfg)
  {
  }
  EstimationSession session;
  Estimate end;               // 最后一条记录时的估计
  Time received_us = 0;       // 最后一条记录的接收时刻
  Time first_attitude_us = 0; // 姿态第一次有效的时刻，0 为始终无效
  std::uint64_t records = 0;
  bool continuity_lost = false; // 姿态、深度或速度有效之后又失效过，末尾恢复也算
  bool passed = false;          // 全程连续，且末尾姿态和配置的各路观测都有效
};

// 录包缺少必需的话题，或消息定义与本机不同时，抛出异常。不创建 ROS 节点。
Recording readRecording(const SessionConfig &cfg, const std::string &path);
} // namespace rov_auv2
