#include "rov_auv2_output/output_gate.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace rov_auv2::output
{
namespace
{
// 只有执行程序连通、操作者先松手回中才预送心跳，稳定超过 1 s 后接受人工选模解锁。
// 终止时给仍由本程序接管的通道留多个中立更新周期，随后不再续心跳。
constexpr TimeMs kPrimeMs = 1100;
constexpr unsigned kNeutralFrames = 5;
} // namespace

void validateConfig(const Mapping &map)
{
  std::array<bool, 8> seen{};
  for (std::size_t i = 0; i < 8; ++i)
  {
    const int m = map.motor[i];
    if (m < 1 || m > 8 || seen[static_cast<std::size_t>(m - 1)] ||
        (map.sign[i] != 1 && map.sign[i] != -1) || !std::isfinite(map.limit[i]) ||
        map.limit[i] <= 0 || map.limit[i] > 1)
    {
      throw std::invalid_argument(
          "T" + std::to_string(i + 1) +
          " 配置错误，motor 必须为 1..8 的排列，sign 必须为 ±1，limit 必须在 (0,1]");
    }
    seen[static_cast<std::size_t>(m - 1)] = true;
  }
}

Motors toMotors(const Mapping &map, const std::array<int, 8> &intent)
{
  Motors values;
  // PX4 ActuatorMotors 共 12 槽。仅 1..8 是双向电机，未用通道按消息约定写 NaN。
  values.fill(std::numeric_limits<float>::quiet_NaN());
  for (std::size_t i = 0; i < 8; ++i)
  {
    const double rate = std::clamp(double(intent[i]) / manual::kFullScale, -1., 1.);
    values.at(static_cast<std::size_t>(map.motor[i] - 1)) =
        static_cast<float>(rate * map.sign[i] * map.limit[i]);
  }
  return values;
}

OutputGate::OutputGate(Mapping map, TimeMs timeout) : map_(map), status_timeout_ms_(timeout)
{
  validateConfig(map_);
  if (timeout <= 0 || timeout > 1500)
  {
    throw std::invalid_argument("status_timeout_ms 应在 1..1500 ms");
  }
}

bool OutputGate::fresh(TimeMs now) const
{
  return status_at_ >= 0 && now >= status_at_ && now - status_at_ < status_timeout_ms_;
}

void OutputGate::stop(const std::string &reason, TimeMs now)
{
  if (stopped_at_ < 0)
  {
    reason_ = reason;
    stopped_at_ = now;
    neutral_remaining_ =
        in_control_ && status_.armed && status_.offboard && !status_.failsafe ? kNeutralFrames : 0;
    streaming_ = in_control_ = released_ = enabled_ = false;
    latest_ = gate_.stop(manual::State::Stopped);
  }
}

void OutputGate::check(TimeMs now)
{
  if (stopped_at_ >= 0)
  {
    return;
  }
  if (input_at_ >= 0 && (now < input_at_ || now - input_at_ >= manual::kTimeoutMs))
  {
    stop("input_timeout", now);
  }
  else if (streaming_ && !fresh(now))
  {
    stop("status_timeout", now);
  }
  else if (streaming_ && last_tick_ >= 0 &&
           (now < last_tick_ || now - last_tick_ >= manual::kTimeoutMs))
  {
    // 即使网络线程还在更新输入，也不能在发布线程长时间阻塞后重发一条新推力。
    stop("output_timeout", now);
  }
}

void OutputGate::onStatus(const Status &s, TimeMs now)
{
  check(now); // 新报告不能掩盖先前已发生的断流。
  if (s.stamp_us <= 0 || s.age_ms < 0 || s.age_ms >= status_timeout_ms_ ||
      s.stamp_us < status_.stamp_us)
  {
    status_at_ = -1;
    if (streaming_)
    {
      stop("bad_status", now);
    }
    return;
  }
  // 两次上报间可能已经上锁再解锁，或退出后重新进入 Offboard。只看布尔位
  // 会使旧杆量跨越新的控制周期。这里也覆盖时间戳相同、切换标识不同的冲突帧。
  if (in_control_ && s.armed && s.offboard && !s.failsafe &&
      (s.armed_us != status_.armed_us || s.mode_us != status_.mode_us))
  {
    stop("flight_epoch_changed", now);
    return;
  }
  if (s.stamp_us == status_.stamp_us)
  {
    if (s.armed != status_.armed || s.offboard != status_.offboard ||
        s.failsafe != status_.failsafe)
    {
      status_at_ = -1;
      stop("conflicting_status", now);
      // 冲突中可能包含飞控退出 Offboard 的报告。stop() 会根据上一帧计算中立尾段，
      // 此时不应沿用上一帧的输出权。
      neutral_remaining_ = 0;
    }
    return;
  }
  status_at_ = now - s.age_ms;
  status_ = s;
  if (!s.armed || !s.offboard || s.failsafe)
  {
    neutral_remaining_ = 0; // 飞控已退出，本程序不与其它控制器抢占输出。
  }
  if (!streaming_)
  {
    return;
  }
  if (s.failsafe || (in_control_ && (!s.armed || !s.offboard)))
  {
    stop("flight_state_lost", now);
    return;
  }
  if (s.armed && !in_control_)
  {
    if (!s.offboard || heartbeat_start_ < 0 || status_at_ - heartbeat_start_ < kPrimeMs)
    {
      stop("armed_without_preparation", now);
      return;
    }
    if (s.armed_us == 0 || s.mode_us == 0)
    {
      stop("missing_flight_epoch", now);
      return;
    }
    // 即使上锁时一直按住，进入已解锁 Offboard 后也必须重新松手、回中、再按住。
    in_control_ = true;
    released_ = enabled_ = false;
    latest_ = gate_.stop(manual::State::WaitNeutral);
    reason_ = "release_and_center";
  }
}

manual::Preview OutputGate::update(const manual::Input &input, TimeMs now)
{
  check(now);
  if (stopped_at_ >= 0)
  {
    return latest_;
  }
  if (input.source != manual::Source::Pad || input.action == manual::Action::Stop ||
      input.action == manual::Action::Lost)
  {
    stop(input.source != manual::Source::Pad
             ? "rejected_source"
             : (input.action == manual::Action::Stop ? "operator_stop" : "pad_lost"),
         now);
    return latest_;
  }
  input_at_ = now;
  latest_ = gate_.update(input, now);
  if (latest_.state == manual::State::Invalid || latest_.state == manual::State::Timeout)
  {
    stop("invalid_input", now);
    return latest_;
  }
  if (!streaming_)
  {
    if (!fresh(now))
    {
      reason_ = "need_fresh_status";
      return latest_;
    }
    if (status_.armed || status_.failsafe)
    {
      reason_ = status_.failsafe ? "flight_failsafe" : "need_disarmed";
      return latest_;
    }
    if (latest_.state != manual::State::Ready)
    {
      reason_ = "release_and_center";
      return latest_;
    }
    streaming_ = true;
    reason_ = "prestream";
  }
  if (!in_control_)
  {
    return latest_;
  }
  if (latest_.state != manual::State::Active)
  {
    released_ = latest_.state == manual::State::Ready;
    enabled_ = false;
    reason_ = released_ ? "ready" : "release_and_center";
  }
  else if (released_)
  {
    enabled_ = true;
    reason_ = "active";
  }
  return latest_;
}

Decision OutputGate::tick(TimeMs now)
{
  check(now);
  last_tick_ = now;
  if (streaming_ && heartbeat_start_ < 0)
  {
    heartbeat_start_ = now;
  }
  Decision d;
  d.reason = reason_;
  d.terminal = stopped_at_ >= 0;
  d.heartbeat = streaming_;
  d.enabled = in_control_ && enabled_;
  // 预送阶段已经有操作员、上锁状态和回中确认。每次预送心跳都同步发八路中立，
  // 避免解锁报告尚在传输时由飞控缓存的上一条指令填补空窗。
  d.motors = streaming_ || neutral_remaining_ > 0;
  d.preview = toMotors(map_, latest_.values);
  d.control = d.enabled ? d.preview : toMotors(map_, {});
  return d;
}

bool OutputGate::noteNeutralPublished()
{
  if (neutral_remaining_ == 0)
  {
    return false;
  }
  --neutral_remaining_;
  return neutral_remaining_ == 0;
}
} // namespace rov_auv2::output
