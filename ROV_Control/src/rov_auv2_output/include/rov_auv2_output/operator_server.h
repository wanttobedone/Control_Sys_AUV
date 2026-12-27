#pragma once

#include "rov_auv2_output/output_gate.h"
#include <atomic>
#include <functional>
#include <future>
#include <string>
#include <thread>

namespace rov_auv2::output
{
struct Network
{
  std::string bind, peer, vehicle;
  int port = 17883;
  bool live = false;
};

// 把本次请求、是否放行以及上一次真正交给 ROS 的帧分开。ROS 发布记录不表示桨已转动。
struct OperatorReply
{
  manual::Preview preview;
  bool enabled = false;
  std::string reason;
  std::uint64_t published_sequence = 0;
  std::string published_kind = "none";
  std::string lock_state = "unknown";
  unsigned held_ms = 0;
  int limit_percent = 0; // 艇端当前生效的限幅，单位 %
};

// I/O 线程只提交已接管会话的最新一条输入。任何阻塞或异常都不妨碍 ROS 定时器按时撤销意图。
class OperatorServer
{
public:
  using Receive = std::function<OperatorReply(const manual::Input &, std::uint64_t)>;
  using End = std::function<void(const std::string &)>;
  using Begin = std::function<bool()>;
  OperatorServer(Network config, Receive receive, End end, Begin begin);
  ~OperatorServer();
  OperatorServer(const OperatorServer &) = delete;
  OperatorServer &operator=(const OperatorServer &) = delete;

private:
  void run();
  void serve();
  Network cfg_;
  Receive receive_;
  End end_;
  Begin begin_;
  // 监听地址和端口都可用后才完成构造，配置错误同步报告给启动者。
  std::promise<void> ready_;
  bool listening_ = false; // 仅由接收线程读写，区分启动失败与会话断开
  std::atomic_bool stopping_{false};
  std::thread worker_;
};
} // namespace rov_auv2::output
