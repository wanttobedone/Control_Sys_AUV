#pragma once
#include "rov_auv2_manual/manual.h"
#include <array>
#include <cstdint>
#include <string>

namespace rov_auv2::output
{
using manual::TimeMs;
using Motors = std::array<float, 12>;

// 索引 i 为物理 T(i+1)。只在这里做一次桨号和方向补偿。限制是归一化量，不是 N 或 PWM。
struct Mapping
{
  std::array<int, 8> motor{};
  std::array<int, 8> sign{};
  std::array<double, 8> limit{};
};

struct Status
{
  bool armed = false;
  bool offboard = false;
  bool failsafe = false;
  std::int64_t stamp_us = 0;
  TimeMs age_ms = 0; // 收到 ROS 报告时已经过去的时间，不因队列积压延长时限
  // PX4 的两个状态切换时刻仍在飞控本地时基上。仅用于识别同一次接管。
  std::uint64_t armed_us = 0;
  std::uint64_t mode_us = 0;
};

struct Decision
{
  bool heartbeat = false;
  bool motors = false; // 是否有权发布电机帧。即使有权也必须先经过回中授权。
  bool enabled = false;
  bool terminal = false;
  std::string reason = "no_session";
  Motors control{};
  Motors preview{}; // 仅计算，便于在上锁台架检查映射
};

void validateConfig(const Mapping &map);
Motors toMotors(const Mapping &map, const std::array<int, 8> &intent);

// 按单一时间线串行调用。每个进程一次接管。终止后必须重新启动，迟到帧不可续控。
// 该类不引用估计结果，停止路径不等待地面站、ESKF 或传感器融合。
class OutputGate
{
public:
  explicit OutputGate(Mapping map, TimeMs status_timeout_ms);
  void onStatus(const Status &status, TimeMs now);
  manual::Preview update(const manual::Input &input, TimeMs now);
  void stop(const std::string &reason, TimeMs now);
  Decision tick(TimeMs now);
  bool noteNeutralPublished(); // 本次提交是否完成了停止时的五帧中立
  const std::string &reason() const
  {
    return reason_;
  }
  bool enabled() const
  {
    return enabled_ && in_control_;
  }

private:
  bool fresh(TimeMs now) const;
  void check(TimeMs now);
  Mapping map_;
  const TimeMs status_timeout_ms_;
  manual::ManualGate gate_;
  manual::Preview latest_;
  Status status_;
  TimeMs status_at_ = -1;
  TimeMs input_at_ = -1;
  TimeMs heartbeat_start_ = -1;
  TimeMs last_tick_ = -1;
  TimeMs stopped_at_ = -1;
  std::string reason_ = "no_session";
  bool streaming_ = false;
  bool in_control_ = false;
  bool released_ = false;
  bool enabled_ = false;
  unsigned neutral_remaining_ = 0; // 按实际提交给中间件的帧数递减，避免调度迟到吞掉停止帧
};
} // namespace rov_auv2::output
