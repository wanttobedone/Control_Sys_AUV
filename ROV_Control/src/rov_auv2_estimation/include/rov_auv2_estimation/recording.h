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
  // 逐条检查。曾有效的必需观测一旦失效，或对齐后重置，末帧恢复也不能通过。
  bool continuity_lost = false;
  bool lock_lost = false; // 对齐后的上锁证据缺失，与姿态中断分开统计
  bool passed = false;
};

Recording readRecording(const SessionConfig &cfg, const std::string &path);
} // namespace rov_auv2
