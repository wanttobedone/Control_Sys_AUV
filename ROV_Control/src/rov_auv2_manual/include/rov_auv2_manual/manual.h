#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace rov_auv2::manual
{
// 时间全部取自接收机的单调时钟，单位为 ms。20 Hz 与 150 ms 都只供回显联调。
using TimeMs = std::int64_t;
constexpr TimeMs kPeriodMs = 50;
constexpr TimeMs kTimeoutMs = 150;
constexpr int kFullScale = 1000;
constexpr int kDeadband = 100;

enum class Source
{
  Pad,
  Sim
};
enum class Action
{
  Idle,
  Hold,
  Lost,
  Stop
};
enum class State
{
  WaitNeutral,
  Ready,
  Active,
  Lost,
  Stopped,
  Timeout,
  Invalid,
  Closed
};

struct Input
{
  Source source = Source::Pad;
  Action action = Action::Lost;
  // XInput 原始正方向为右和上。按千分数传输，顺序为 LX、LY、RX、RY。
  std::array<int, 4> axes{};
};

struct Preview
{
  State state = State::WaitNeutral;
  // 仅表示 T1 到 T8 的相对意图。单位不是 N、PWM 或 PX4 电机值。
  std::array<int, 8> values{};
};

// 每次仅允许回应最新一条请求。语法损坏、越界或使用旧序号时不返回输入。
// 版本由已选定的服务端入口传入，不由对端报文切换。v2 仅用于双向认证的专用连接。
enum class Protocol
{
  Preview,
  Operator
};
std::optional<Input> decode(std::string_view line, std::uint64_t sequence,
                            Protocol protocol = Protocol::Preview);
std::string_view name(State state);
std::string encode(std::uint64_t sequence, const Preview &preview,
                   Protocol protocol = Protocol::Preview);

// 固定 FRD 协议。只按方向和相对幅度预览，不对推力和力矩做标定推断。
std::array<int, 8> mix(const std::array<int, 4> &axes);

class ManualGate
{
public:
  // 一个 TCP 连接只拥有一个门控实例。停止后必须新建连接并重新完成回中。
  Preview update(const Input &input, TimeMs now_ms);
  Preview stop(State reason);
  Preview checkTime(TimeMs now_ms);

private:
  std::optional<Source> source_;
  std::optional<TimeMs> last_ms_;
  Preview preview_;
};
} // namespace rov_auv2::manual
