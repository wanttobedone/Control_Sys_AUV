#include "rov_auv2_output/output_gate.h"
#include <algorithm>
#include <limits>
#include <stdexcept>

namespace rov_auv2::output
{
namespace
{
// 只有执行程序连通、操作者先松手回中才预送心跳。独立核对心跳和双肩键时长。
// 终止时给仍由本程序接管的通道留多个中立更新周期，随后不再续心跳。
constexpr TimeMs kPrimeMs = 1100;
constexpr TimeMs kHoldMs = 2000;
constexpr TimeMs kReplyTimeoutMs = 2000;
// 飞控命令按 best effort 投递。只对撤销动力的普通上锁重发，整个窗口仍限两秒。
constexpr TimeMs kLockRetryMs = 500;
constexpr unsigned kNeutralFrames = 5;
} // namespace

void validateConfig(const Mapping &map)
{
  std::array<bool, 8> seen{};
  for (std::size_t i = 0; i < 8; ++i)
  {
    const int m = map.motor[i];
    if (m < 1 || m > 8 || seen[static_cast<std::size_t>(m - 1)] ||
        (map.sign[i] != 1 && map.sign[i] != -1))
    {
      throw std::invalid_argument("T" + std::to_string(i + 1) +
                                  " 配置错误，motor 必须为 1..8 的排列，sign 必须为 ±1");
    }
    seen[static_cast<std::size_t>(m - 1)] = true;
  }
}

Motors toMotors(const Mapping &map, const std::array<int, 8> &intent, int limit_percent)
{
  Motors values;
  // PX4 ActuatorMotors 共 12 槽。仅 1..8 是双向电机，未用通道按消息约定写 NaN。
  values.fill(std::numeric_limits<float>::quiet_NaN());
  for (std::size_t i = 0; i < 8; ++i)
  {
    const double rate = std::clamp(double(intent[i]) / manual::kFullScale, -1., 1.);
    values.at(static_cast<std::size_t>(map.motor[i] - 1)) =
        static_cast<float>(rate * map.sign[i] * limit_percent / 100.);
  }
  return values;
}

OutputGate::OutputGate(Mapping map, int limit_percent, TimeMs timeout, bool dry_run)
    : map_(map), default_limit_percent_(limit_percent), limit_percent_(limit_percent),
      status_timeout_ms_(timeout), dry_run_(dry_run)
{
  validateConfig(map_);
  if (limit_percent < 1 || limit_percent > 100)
  {
    throw std::invalid_argument("limit_percent 应在 1..100");
  }
  if (timeout <= 0 || timeout > 1500)
  {
    throw std::invalid_argument("status_timeout_ms 应在 1..1500 ms");
  }
}

bool OutputGate::fresh(TimeMs now) const
{
  return status_at_ >= 0 && now >= status_at_ && now - status_at_ < status_timeout_ms_;
}

std::string OutputGate::lockState(TimeMs now) const
{
  if (!fresh(now))
  {
    return "unknown";
  }
  return status_.armed ? "armed" : "disarmed";
}

unsigned OutputGate::heldMs(TimeMs now) const
{
  if (both_at_ < 0)
  {
    return 0;
  }
  return static_cast<unsigned>(std::clamp<TimeMs>(now - both_at_, 0, kHoldMs));
}

bool OutputGate::resetSession(TimeMs now)
{
  // 首次接管不改变已有的飞控状态。旧会话的停止帧和普通上锁窗口必须独立收完。
  if (stopped_at_ < 0)
  {
    return input_at_ < 0;
  }
  if (draining() || pending_ != Request::None)
  {
    return false;
  }
  // 即使上次未能确认上锁，也允许操作者重新接管后按 X。新会话不得沿用旧会话
  // 结束之前的上锁报告。未获得新鲜上锁前，不能预送心跳、申请模式或输出。
  const auto current = status_;
  const auto received = fresh(now) && status_at_ > stopped_at_ ? status_at_ : -1;
  *this = OutputGate(map_, default_limit_percent_, status_timeout_ms_, dry_run_);
  status_ = current;
  status_at_ = received;
  return true;
}

void OutputGate::queue(Request command)
{
  pending_ = command;
  accepted_ = false;
  sent_at_ = last_sent_at_ = -1;
  status_before_command_us_ = status_.stamp_us;
}

void OutputGate::lock(TimeMs now, bool explicit_press)
{
  // X 的优先级高于长按、选模和解锁。尚未提交的 ARM 可以直接撤销。
  // 已提交 ARM 即使还没见到解锁回报也要发 DISARM，期间绝不放行旧杆量。
  both_at_ = -1;
  can_hold_ = released_ = enabled_ = false;
  latest_ = gate_.stop(manual::State::WaitNeutral);
  if (pending_ == Request::Disarm)
  {
    return;
  }
  // 网页已确认的动力会话中，即便是其它设备解锁，X 也可请求普通上锁。
  // 新一次 X 或网页退出不能用操作前缓存的上锁报告确认。持续按住则沿用本轮的
  // 已确认状态。取消尚未发出的模式切换时，没有接管过就不必另发上锁。
  const bool first_press = explicit_press && !lock_sequence_;
  lock_sequence_ = explicit_press;
  if (!dry_run_ && (first_press || arm_sent_ || in_control_ || !fresh(now) || status_.armed))
  {
    queue(Request::Disarm);
    reason_ = "disarming";
    return;
  }
  queue(Request::None);
  reason_ = fresh(now) && !status_.armed ? "disarmed" : "need_disarmed";
}

void OutputGate::stop(const std::string &reason, TimeMs now)
{
  if (stopped_at_ >= 0)
  {
    return;
  }
  const bool ours = (arm_sent_ || in_control_) && status_.offboard && !status_.failsafe &&
                    (status_.armed || pending_ == Request::Arm || pending_ == Request::Disarm);
  // 中立帧只能在本程序仍持有输出时提交。上锁请求另行处理，失去 Offboard、
  // 进入保护或命令未获确认时也必须尽力上锁。仅已接管的会话能到达此处的退出分支。
  // 收到合法的 TAKE 就已进入动力会话。第一条 POLL 的应答可能永远不到，
  // 不能用“收过杆量”作为上锁条件。外部已解锁或锁态不明时仍请求普通上锁。
  // 端口探测、握手失败和待命均由 OutputNode 挡在这里之前。
  const bool operator_exit = reason == "operator_stop";
  const bool need_lock =
      arm_sent_ || status_.armed || !fresh(now) || (operator_exit && !lock_sequence_);
  if (pending_ != Request::Disarm)
  {
    queue(!dry_run_ && need_lock ? Request::Disarm : Request::None);
  }
  reason_ = reason;
  stopped_at_ = now;
  neutral_remaining_ = ours ? kNeutralFrames : 0;
  both_at_ = -1;
  streaming_ = in_control_ = released_ = enabled_ = false;
  latest_ = gate_.stop(manual::State::Stopped);
}

void OutputGate::onAck(Request command, bool accepted, TimeMs now)
{
  check(now);
  if (command == Request::None || command != pending_ || sent_at_ < 0 || now < sent_at_)
  {
    return;
  }
  if (!accepted)
  {
    if (command == Request::Disarm)
    {
      // PX4 可能暂时拒绝普通上锁。继续保持零量、等真实锁态，绝不改成强制请求。
      if (stopped_at_ < 0)
      {
        reason_ = "disarm_rejected";
      }
    }
    else
    {
      stop(command == Request::Offboard ? "mode_rejected" : "arm_rejected", now);
    }
    return;
  }
  accepted_ = true;
  confirm(now);
}

void OutputGate::confirm(TimeMs now)
{
  // ACK 和 VehicleStatus 走两条话题，次序不限。命令前的旧状态不能确认这次请求。
  if (sent_at_ < 0 || !fresh(now) || status_at_ < sent_at_ ||
      status_.stamp_us <= status_before_command_us_)
  {
    return;
  }
  if (pending_ == Request::Disarm && !status_.armed)
  {
    // ACK 丢失时也能从飞控本身确认上锁。多等半秒的源数据，避免把正在途中的
    // ARM 之前的上锁报告用作退出确认。该例外只用于撤销，绝不用于解锁或切模式。
    if (!accepted_ && status_at_ - sent_at_ < kLockRetryMs)
    {
      return;
    }
    queue(Request::None);
    arm_sent_ = in_control_ = can_hold_ = released_ = enabled_ = false;
    if (stopped_at_ < 0)
    {
      reason_ = "disarmed";
    }
    return;
  }
  if (!accepted_ || stopped_at_ >= 0 || !status_.offboard || status_.failsafe)
  {
    return;
  }
  if (pending_ == Request::Offboard && !status_.armed)
  {
    queue(Request::Arm);
    reason_ = "arming";
  }
  else if (pending_ == Request::Arm && status_.armed)
  {
    queue(Request::None);
    in_control_ = true;
    released_ = enabled_ = false;
    latest_ = gate_.stop(manual::State::WaitNeutral);
    reason_ = "release_and_center";
  }
}

void OutputGate::check(TimeMs now)
{
  // TCP 可能已经关闭。剩余上锁重试不依赖下一帧手柄输入，也不能无限期干预后续操作。
  if (pending_ == Request::Disarm && sent_at_ >= 0 &&
      (now < sent_at_ || now - sent_at_ >= kReplyTimeoutMs))
  {
    stop("disarm_timeout", now);
    queue(Request::None);
    return;
  }
  if (stopped_at_ >= 0)
  {
    return;
  }
  if (pending_ != Request::None && sent_at_ >= 0 &&
      (now < sent_at_ || now - sent_at_ >= kReplyTimeoutMs))
  {
    stop("command_timeout", now);
  }
  else if (input_at_ >= 0 && (now < input_at_ || now - input_at_ >= manual::kTimeoutMs))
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

void OutputGate::invalidateStatus()
{
  status_at_ = -1;
  status_ = {};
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
  // ARM 的状态可能先于 ACK 到达。从请求解锁开始就固定本轮 Offboard，
  // 从第一次见到解锁状态开始固定本轮解锁。否则两次上报间若已重新解锁，
  // 迟到的 ACK 可能把旧许可授给下一轮。相同时间戳的冲突帧也要拦截。
  const bool awaiting_arm = pending_ == Request::Arm;
  const bool changed_arm = status_.armed && s.armed_us != status_.armed_us;
  if ((in_control_ || awaiting_arm) && s.armed && s.offboard && !s.failsafe &&
      (changed_arm || s.mode_us != status_.mode_us))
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
      if (input_at_ >= 0)
      {
        stop("conflicting_status", now);
      }
      // 冲突中可能包含飞控退出 Offboard 的报告。stop() 会根据上一帧计算中立尾段，
      // 此时不应沿用上一帧的输出权。
      neutral_remaining_ = 0;
    }
    return;
  }
  // 等本次 ARM 回执时已经观测到解锁，随后再见到上锁就撤销本轮。
  // 单纯等待首次解锁时飞控持续报告上锁属于正常情况。
  const bool lost_arm = awaiting_arm && status_.armed && !s.armed;
  const bool changed_mode = awaiting_arm && s.offboard && s.mode_us != status_.mode_us;
  status_at_ = now - s.age_ms;
  status_ = s;
  if (!s.armed || !s.offboard || s.failsafe)
  {
    neutral_remaining_ = 0; // 飞控已退出，本程序不与其它控制器抢占输出。
  }
  if (streaming_ && s.failsafe)
  {
    stop("flight_state_lost", now);
  }
  if (pending_ == Request::Disarm && !s.armed)
  {
    confirm(now);
    return;
  }
  if (!streaming_)
  {
    return;
  }
  if ((in_control_ && !s.armed) || lost_arm)
  {
    arm_sent_ = false; // 飞控自行上锁。终止这轮操纵，不能自动解锁回来。
    stop("flight_disarmed", now);
    return;
  }
  if (in_control_ && !s.offboard)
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
    if (!arm_sent_ || (pending_ != Request::Arm && pending_ != Request::Disarm))
    {
      stop("unexpected_arm", now);
      return;
    }
  }
  if (pending_ == Request::Arm && (!s.offboard || changed_mode))
  {
    stop("flight_state_lost", now);
    return;
  }
  confirm(now);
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
  if (!manual::validAxes(input.axes) ||
      (input.action != manual::Action::Steer && input.action != manual::Action::Shoulder &&
       input.action != manual::Action::ArmHold && input.action != manual::Action::Disarm))
  {
    stop("invalid_input", now);
    return latest_;
  }

  input_at_ = now;
  if (input.action == manual::Action::Disarm)
  {
    lock(now, true);
    return latest_;
  }
  if (pending_ == Request::Disarm)
  {
    // 飞控原本就由别处解锁时没有预送权。X 后等待上锁也不能顺带启动预送。
    latest_ = gate_.stop(manual::State::WaitNeutral);
    return latest_;
  }
  lock_sequence_ = false;
  const bool centered = manual::neutralAxes(input.axes);
  const bool free = input.action == manual::Action::Steer;
  const bool idle = centered && free;
  // 执行端的连续性由 check() 统一检查，持续按 X 仍会收到有效输入。
  latest_ = {free ? (idle ? manual::State::Ready : manual::State::Active)
                  : manual::State::WaitNeutral,
             free ? manual::mix(input.axes) : std::array<int, 8>{}};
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
    if (!idle)
    {
      reason_ = "release_and_center";
      return latest_;
    }
    streaming_ = true;
    reason_ = "prestream";
  }
  if (pending_ != Request::None)
  {
    if (!centered)
    {
      lock(now, false);
    }
    // 等待回执期间无论手柄移到哪里，八桨都保持零请求。
    latest_ = gate_.stop(manual::State::WaitNeutral);
    return latest_;
  }
  if (in_control_)
  {
    // 限幅只在本次连接已解锁时可改，下一拍起八路按新值缩放。上锁、等待回执或由别处解锁时
    // 都走不到这里，收到的请求直接作废，不会留到下次解锁才生效。
    if (input.limit_percent != 0)
    {
      limit_percent_ = input.limit_percent;
    }
    // 解锁后不沿用长按时的输入，也不要求一直按住 LB。肩键误触只撤销出力，
    // 再次松开和回中后才能继续，双肩键从不切换到反向的锁态。
    if (!free)
    {
      released_ = false;
    }
    else if (idle)
    {
      released_ = true;
    }
    enabled_ = released_ && latest_.state == manual::State::Active;
    reason_ = !released_ ? "release_and_center" : (enabled_ ? "active" : "armed_ready");
    return latest_;
  }

  // 只在连续收到新鲜、两杆居中且两扳机各自松开的双肩键样本时计时。
  // 由本机单调时钟决定，单条指令和定时器自行走满 2 s 都无法触发。
  if (idle)
  {
    can_hold_ = true;
  }
  if (!centered)
  {
    can_hold_ = false;
  }
  if (!can_hold_ || input.action != manual::Action::ArmHold)
  {
    both_at_ = -1;
    reason_ = !can_hold_ ? "release_and_center"
                         : (heartbeat_start_ < 0 || now - heartbeat_start_ < kPrimeMs ? "prestream"
                                                                                      : "disarmed");
    return latest_;
  }
  if (both_at_ < 0)
  {
    both_at_ = now;
  }
  reason_ = "holding";
  if (now - both_at_ >= kHoldMs && heartbeat_start_ >= 0 && now - heartbeat_start_ >= kPrimeMs)
  {
    if (dry_run_)
    {
      reason_ = "dry_run";
      both_at_ = -1;
      can_hold_ = false;
      return latest_;
    }
    both_at_ = -1;
    can_hold_ = false;
    // X 上锁之后可能还处于 Offboard。此时不重复切换已有的模式。
    queue(status_.offboard ? Request::Arm : Request::Offboard);
    reason_ = status_.offboard ? "arming" : "selecting_mode";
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
  if (pending_ != Request::None && sent_at_ < 0)
  {
    // 仅在决定提交时开始等待，避免一份 ACK 放行多条命令。
    sent_at_ = last_sent_at_ = now;
    status_before_command_us_ = status_.stamp_us;
    d.request = pending_;
    if (pending_ == Request::Arm)
    {
      arm_sent_ = true;
    }
  }
  else if (pending_ == Request::Disarm && now - last_sent_at_ >= kLockRetryMs)
  {
    last_sent_at_ = now;
    d.request = Request::Disarm;
    d.retry = true;
  }
  d.reason = reason_;
  d.terminal = stopped_at_ >= 0;
  d.heartbeat = streaming_;
  d.enabled = enabled();
  d.motors = streaming_ || neutral_remaining_ > 0;
  d.limit_percent = limit_percent_;
  d.preview = toMotors(map_, latest_.values, limit_percent_);
  d.control = d.enabled ? d.preview : toMotors(map_, {}, limit_percent_);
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
