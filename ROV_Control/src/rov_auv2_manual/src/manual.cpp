#include "rov_auv2_manual/manual.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <sstream>

namespace rov_auv2::manual
{
namespace
{
// 字段严格按十进制解码，拒绝小数、指数、残余字符和溢出。
template <typename Integer> bool decimal(const std::string &field, Integer &out)
{
  const char *end = field.data() + field.size();
  const auto result = std::from_chars(field.data(), end, out);
  return result.ec == std::errc{} && result.ptr == end;
}

bool inRange(int value)
{
  return value >= -kFullScale && value <= kFullScale;
}

bool centered(int value)
{
  return value >= -kDeadband && value <= kDeadband;
}

// 死区外的剩余行程重新展开到 [-1,1]，穿过边界时无突跳。
double axis(int value)
{
  if (centered(value))
  {
    return 0.0;
  }
  const double travel = std::abs(value) - kDeadband;
  return std::copysign(travel / (kFullScale - kDeadband), value);
}
} // namespace

std::optional<Input> decode(std::string_view line, std::uint64_t sequence, Protocol protocol)
{
  if (line.empty() || line.size() > 128 ||
      !std::all_of(line.begin(), line.end(), [](char c) { return c >= ' ' && c <= '~'; }))
  {
    return std::nullopt;
  }
  std::istringstream fields{std::string(line)};
  std::string tag, index, source, action, token;
  std::uint64_t received = 0;
  const bool execute = protocol == Protocol::Operator;
  if (!(fields >> tag >> index >> source >> action) || tag != (execute ? "AUV2/3" : "AUV2/1") ||
      (execute && source != "pad") || !decimal(index, received) || received != sequence ||
      (source != "pad" && source != "sim"))
  {
    return std::nullopt;
  }
  Input result;
  result.source = source == "pad" ? Source::Pad : Source::Sim;
  if (!execute && action == "idle")
  {
    result.action = Action::Idle;
  }
  else if (!execute && action == "hold")
  {
    result.action = Action::Hold;
  }
  else if (action == "steer" && source == "pad")
  {
    result.action = Action::Steer;
  }
  else if (execute && action == "shoulder")
  {
    result.action = Action::Shoulder;
  }
  else if (execute && action == "both")
  {
    result.action = Action::ArmHold;
  }
  else if (execute && action == "disarm")
  {
    result.action = Action::Disarm;
  }
  else if (action == "lost")
  {
    result.action = Action::Lost;
  }
  else if (action == "stop")
  {
    result.action = Action::Stop;
  }
  else
  {
    return std::nullopt;
  }
  // 旧版四轴仅用于回显和模拟。实桨入口拒绝 v2、漏传扳机、负扳机和多余字段。
  const std::size_t count = execute || result.action == Action::Steer ? 6 : 4;
  for (std::size_t i = 0; i < count; ++i)
  {
    if (!(fields >> token) || !decimal(token, result.axes[i]))
    {
      return std::nullopt;
    }
  }
  // 动力帧以限幅请求结尾。能不能改由 OutputGate 按锁态决定，这里只管数值范围。
  if (execute && (!(fields >> token) || !decimal(token, result.limit_percent) ||
                  result.limit_percent < 0 || result.limit_percent > 100))
  {
    return std::nullopt;
  }
  if (!validAxes(result.axes) || fields >> token)
  {
    return std::nullopt;
  }
  return result;
}

std::string_view name(State state)
{
  switch (state)
  {
  case State::WaitNeutral:
    return "neutral";
  case State::Ready:
    return "ready";
  case State::Active:
    return "active";
  case State::Lost:
    return "lost";
  case State::Stopped:
    return "stopped";
  case State::Timeout:
    return "timeout";
  case State::Invalid:
    return "invalid";
  case State::Closed:
    return "closed";
  }
  return "invalid";
}

std::string encode(std::uint64_t sequence, const Preview &preview, Protocol protocol)
{
  std::ostringstream output;
  output << (protocol == Protocol::Operator ? "ECHO/3 " : "ECHO/1 ") << sequence << ' '
         << name(preview.state);
  for (const int value : preview.values)
  {
    output << ' ' << value;
  }
  output << '\n';
  return output.str();
}

bool validAxes(const std::array<int, 6> &axes)
{
  return std::all_of(axes.begin(), axes.end(), inRange) && axes[4] >= 0 && axes[5] >= 0;
}

bool neutralAxes(const std::array<int, 6> &axes)
{
  // 两个扳机同时压到底也会相互抵消，不能用升沉差值判断回中。
  return std::all_of(axes.begin(), axes.begin() + 4, centered) && axes[4] == 0 && axes[5] == 0;
}

std::array<int, 8> mix(const std::array<int, 6> &axes)
{
  if (!validAxes(axes))
  {
    return {};
  }
  const double surge = axis(axes[1]);  // 左杆向前，沿 +X 前进
  const double yaw = axis(axes[0]);    // 左杆向右，绕 +Z 右转
  const double roll = axis(axes[2]);   // 右杆向右，绕 +X 右舷下沉
  const double pitch = -axis(axes[3]); // 右杆向前压艏，绕 -Y

  // 两扳机保留全行程线性关系，RT 上升、LT 下潜。值为归一化请求，未套用推力曲线。
  const double heave = static_cast<double>(axes[5] - axes[4]) / kFullScale;
  // T1–T4 水平，T5–T8 向上为正。两组的编号均为前右、前左、后右、后左。
  // 依据 B_FRD_O 的力矩行取符号。纵向推力自带的抬头力矩不在这里闭环补偿。
  const std::array<double, 8> raw = {
      surge - yaw,          surge + yaw,          surge - yaw,          surge + yaw,
      heave + pitch - roll, heave + pitch + roll, heave - pitch - roll, heave - pitch + roll};
  // 每根杆只影响本组。左杆斜推饱和时保留右杆俯仰与横滚幅度，反之同理。
  // 组内按同一比例缩小，避免单桨直接削顶破坏本组两轴之间的比例。
  std::array<int, 8> result{};
  for (std::size_t first = 0; first < result.size(); first += 4)
  {
    double peak = 1.0;
    for (std::size_t i = first; i < first + 4; ++i)
    {
      peak = std::max(peak, std::abs(raw[i]));
    }
    for (std::size_t i = first; i < first + 4; ++i)
    {
      result[i] = static_cast<int>(std::lround(kFullScale * raw[i] / peak));
    }
  }
  return result;
}

Preview ManualGate::stop(State reason)
{
  preview_ = Preview{reason, {}};
  return preview_;
}

Preview ManualGate::checkTime(TimeMs now_ms)
{
  if (last_ms_ && (now_ms < *last_ms_ || now_ms - *last_ms_ >= kTimeoutMs))
  {
    return stop(State::Timeout);
  }
  return preview_;
}

Preview ManualGate::update(const Input &input, TimeMs now_ms)
{
  // 超过新鲜度期限后，迟到的一帧即使是有效的 hold 也不能重新激活。
  const State previous = checkTime(now_ms).state;
  if (previous == State::Stopped || previous == State::Timeout || previous == State::Invalid ||
      previous == State::Closed)
  {
    return preview_;
  }
  if ((source_ && *source_ != input.source) || !validAxes(input.axes))
  {
    return stop(State::Invalid);
  }
  source_ = input.source;
  last_ms_ = now_ms;
  if (input.action == Action::Stop)
  {
    return stop(State::Stopped);
  }
  if (input.action == Action::Lost)
  {
    return stop(State::Lost);
  }
  const bool neutral = neutralAxes(input.axes);
  if (input.action == Action::Steer)
  {
    // 六轴回显不依赖 LB，既不产生解锁动作也不决定实桨权限。
    preview_ = Preview{neutral ? State::Ready : State::Active, mix(input.axes)};
    return preview_;
  }
  if (input.action == Action::Disarm || input.action == Action::ArmHold ||
      input.action == Action::Shoulder)
  {
    return stop(State::WaitNeutral);
  }
  if (input.action == Action::Idle)
  {
    return stop(neutral ? State::Ready : State::WaitNeutral);
  }
  // 先在无使能状态下回中，再保持回中按下使能，最后才允许推杆。
  // 刚连接时已按住、脱手后重新按住、掉线后仍推着杆都必须重新走这两步。
  if (previous != State::Active && !(previous == State::Ready && neutral))
  {
    return stop(State::WaitNeutral);
  }
  preview_ = Preview{State::Active, mix(input.axes)};
  return preview_;
}
} // namespace rov_auv2::manual
