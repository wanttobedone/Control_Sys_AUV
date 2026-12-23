#pragma once

#include "rov_auv2_estimation/session.h"
#include <string>

namespace rov_auv2
{
// 保存回放终点和全段计数。前置证据不足或混用版本时抛出异常，不创建任何 ROS 节点。
struct Recording
{
  explicit Recording(const SessionConfig &cfg) : session(cfg)
  {
  }
  EstimationSession session;
  Estimate end;
  Time received_us = 0;
  Time first_alignment_us = 0;
  std::uint64_t records = 0;
  bool passed = false;
};

Recording readRecording(const SessionConfig &cfg, const std::string &path);
} // namespace rov_auv2
