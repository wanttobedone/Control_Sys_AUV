#pragma once
#include "rov_auv2_manual/manual.h"
#include <array>
#include <cstdint>
#include <string>

namespace rov_auv2::output
{
using manual::TimeMs;
using Motors = std::array<float, 12>;

// 索引 i 为物理 T(i+1)。只在这里做一次桨号和方向补偿。
struct Mapping
{
  std::array<int, 8> motor{};
  std::array<int, 8> sign{};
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

// 一次 tick 最多取出一个请求。ACK 只证明命令被接收，锁态和模式还须等后续飞控报告。
enum class Request
{
  None,
  Offboard,
  Arm,
  Disarm
};

struct Decision
{
  Request request = Request::None;
  bool retry = false; // 只重发普通上锁。首次发送时刻仍是本次回执的下界。
  bool heartbeat = false;
  bool motors = false; // 是否有权发布电机帧。即使有权也必须先经过回中授权。
  bool enabled = false;
  bool terminal = false;
  std::string reason = "no_session";
  int limit_percent = 0; // 算出下面两组量所用的限幅，单位 %
  Motors control{};
  Motors preview{}; // 仅计算，便于在上锁台架检查映射
};

void validateConfig(const Mapping &map);
// limit_percent 按比例缩放整个行程，八桨共用。它是电机指令满量程的百分比，不是推力或 PWM。
Motors toMotors(const Mapping &map, const std::array<int, 8> &intent, int limit_percent);

// 按单一时间线串行调用。X 请求上锁，保留连接，正常退出则销毁本轮操纵资格。
// 该类不引用估计结果，停止路径不等待地面站、ESKF 或传感器融合。
class OutputGate
{
public:
  explicit OutputGate(Mapping map, int limit_percent, TimeMs status_timeout_ms,
                      bool dry_run = false);
  void onStatus(const Status &status, TimeMs now);
  void invalidateStatus(); // 来源失效后需要新报告，不能复用前一个发布者的缓存。
  void onAck(Request command, bool accepted, TimeMs now);
  bool resetSession(TimeMs now);
  Request pending() const
  {
    return pending_;
  }
  bool streaming() const
  {
    return streaming_;
  }
  bool draining() const
  {
    return neutral_remaining_ != 0 || pending_ == Request::Disarm;
  }
  std::string lockState(TimeMs now) const;
  unsigned heldMs(TimeMs now) const;
  int limitPercent() const
  {
    return limit_percent_;
  }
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
    return enabled_ && in_control_ && stopped_at_ < 0;
  }

private:
  bool fresh(TimeMs now) const;
  void check(TimeMs now);
  void queue(Request command);
  void confirm(TimeMs now);
  void lock(TimeMs now, bool explicit_press);
  Mapping map_;
  int default_limit_percent_;
  int limit_percent_; // 当前生效值。同一次连接内上锁再解锁不变，重新连接回到默认值。
  TimeMs status_timeout_ms_;
  bool dry_run_;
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
  bool released_ = false; // 解锁后至少一次双肩松开、摇杆回中、两扳机归零
  bool can_hold_ = false;
  bool arm_sent_ = false;
  bool lock_sequence_ = false; // 连续的 X 或网页退出只发起一轮普通上锁确认。
  bool accepted_ = false;
  TimeMs both_at_ = -1;
  TimeMs sent_at_ = -1;
  TimeMs last_sent_at_ = -1;
  std::int64_t status_before_command_us_ = 0;
  Request pending_ = Request::None;
  bool enabled_ = false;
  unsigned neutral_remaining_ = 0; // 按实际提交给中间件的帧数递减，避免调度迟到吞掉停止帧
};
} // namespace rov_auv2::output
