// Jetson 有线联调程序。每个周期由艇端发起一次取样请求，只回显结果，不打开任何设备。
// 断开连接时终止该会话。日志里最后一行 ECHO 是清零后的八路意图。
#include "rov_auv2_manual/manual.h"

#include <arpa/inet.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <csignal>
#include <iostream>
#include <stdexcept>

namespace
{
using namespace rov_auv2::manual;
volatile std::sig_atomic_t running = 1;

void shutdownRequested(int)
{
  running = 0;
}

TimeMs nowMs()
{
  using namespace std::chrono;
  return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}

struct Options
{
  std::string bind = "127.0.0.1";
  std::string peer = "127.0.0.1";
  std::uint16_t port = 17882;
};

in_addr address(const std::string &value)
{
  in_addr ip{};
  if (inet_pton(AF_INET, value.c_str(), &ip) != 1)
  {
    throw std::invalid_argument("请给出明确的 IPv4 单播地址");
  }
  const auto first = ntohl(ip.s_addr) >> 24;
  if (first == 0 || first >= 224)
  {
    throw std::invalid_argument("不能使用通配、组播或广播地址");
  }
  return ip;
}

Options parseOptions(int argc, char **argv)
{
  Options options;
  for (int i = 1; i < argc; i += 2)
  {
    if (i + 1 == argc)
    {
      throw std::invalid_argument("参数缺少值");
    }
    const std::string key = argv[i];
    const std::string value = argv[i + 1];
    if (key == "--bind")
    {
      options.bind = value;
    }
    else if (key == "--peer")
    {
      options.peer = value;
    }
    else if (key == "--port")
    {
      const auto end = value.data() + value.size();
      const auto result = std::from_chars(value.data(), end, options.port);
      if (result.ec != std::errc{} || result.ptr != end || options.port < 1024)
      {
        throw std::invalid_argument("端口范围为 1024–65535");
      }
    }
    else
    {
      throw std::invalid_argument("未知参数 " + key);
    }
  }
  // 跨机时要求同时指定两端地址。来源过滤只用于隔离误接，适用独立测试网线。
  const auto local = address(options.bind);
  const auto remote = address(options.peer);
  if (((ntohl(local.s_addr) >> 24) == 127) != ((ntohl(remote.s_addr) >> 24) == 127))
  {
    throw std::invalid_argument("跨机测试请同时提供 --bind 艇端地址 和 --peer 笔记本地址");
  }
  return options;
}

int openListener(const Options &options)
{
  const int server = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (server < 0)
  {
    throw std::runtime_error("无法创建监听套接字");
  }
  const int yes = 1;
  sockaddr_in local{};
  local.sin_family = AF_INET;
  local.sin_addr = address(options.bind);
  local.sin_port = htons(options.port);
  if (setsockopt(server, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes)) != 0 ||
      bind(server, reinterpret_cast<const sockaddr *>(&local), sizeof(local)) != 0 ||
      listen(server, 2) != 0)
  {
    close(server);
    throw std::runtime_error("无法监听，请核对艇端网口地址及端口占用");
  }
  return server;
}

int acceptClient(int server, const in_addr &allowed, bool busy)
{
  sockaddr_in remote{};
  socklen_t length = sizeof(remote);
  const int fd =
      accept4(server, reinterpret_cast<sockaddr *>(&remote), &length, SOCK_NONBLOCK | SOCK_CLOEXEC);
  if (fd < 0)
  {
    return -1;
  }
  const int yes = 1;
  if (busy || remote.sin_addr.s_addr != allowed.s_addr ||
      setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes)) != 0)
  {
    close(fd);
    return -1;
  }
  return fd;
}

// 各帧最多 128 字节。发生写拥塞或短写直接终止当前连接，不把旧意图排队重发。
bool writeLine(int fd, const std::string &line)
{
  return send(fd, line.data(), line.size(), MSG_NOSIGNAL) == static_cast<ssize_t>(line.size());
}

void report(std::uint64_t sequence, const Preview &preview)
{
  std::cout << nowMs() << ' ' << encode(sequence, preview) << std::flush;
}

void serve(int server, int fd, const in_addr &allowed, std::uint64_t &sequence)
{
  ManualGate gate;
  // 断联上限从最后一次有效输入计算，不能从下次请求或最后一个 TCP 字节开始算。
  auto next_ms = nowMs();
  auto deadline_ms = next_ms + kTimeoutMs;
  bool waiting = false;
  std::string buffer;
  State reason = State::Closed;
  while (running)
  {
    const auto now = nowMs();
    if (now >= deadline_ms)
    {
      reason = State::Timeout;
      break;
    }
    if (!waiting && now >= next_ms)
    {
      ++sequence;
      if (!writeLine(fd, "POLL/1 " + std::to_string(sequence) + "\n"))
      {
        break;
      }
      waiting = true;
      next_ms = now + kPeriodMs;
    }
    std::array<pollfd, 2> events{{{fd, POLLIN, 0}, {server, POLLIN, 0}}};
    const auto until = waiting ? deadline_ms : std::min(next_ms, deadline_ms);
    const int result = poll(events.data(), events.size(), static_cast<int>(until - now));
    if (result < 0 && errno == EINTR)
    {
      continue;
    }
    if (result < 0 || !running)
    {
      break;
    }
    if (events[1].revents & POLLIN)
    {
      // 第二个页面或进程不能排队，避免主操作者断开后自动接管。
      acceptClient(server, allowed, true);
    }
    if (events[0].revents & (POLLHUP | POLLERR | POLLNVAL))
    {
      break;
    }
    if (!(events[0].revents & POLLIN))
    {
      continue;
    }
    char bytes[129];
    const auto count = recv(fd, bytes, sizeof(bytes), 0);
    if (count < 0 && (errno == EINTR || errno == EAGAIN))
    {
      continue;
    }
    if (count <= 0)
    {
      break;
    }
    buffer.append(bytes, static_cast<std::size_t>(count));
    if (!waiting || buffer.size() > 128)
    {
      reason = State::Invalid;
      break;
    }
    const auto delimiter = buffer.find('\n');
    if (delimiter == std::string::npos)
    {
      continue; // 半帧不能延长原来的期限。
    }
    const auto input = decode(std::string_view(buffer).substr(0, delimiter), sequence);
    if (!input || delimiter + 1 != buffer.size())
    {
      reason = State::Invalid;
      break;
    }
    const auto received_ms = nowMs();
    if (received_ms >= deadline_ms)
    {
      reason = State::Timeout;
      break;
    }
    const auto preview = gate.update(*input, received_ms);
    deadline_ms = received_ms + kTimeoutMs;
    waiting = false;
    buffer.clear();
    if (!writeLine(fd, encode(sequence, preview)))
    {
      break;
    }
    report(sequence, preview);
    if (preview.state == State::Invalid || preview.state == State::Stopped ||
        preview.state == State::Timeout)
    {
      return;
    }
  }
  // 断线时 ECHO 可能无法送到地面站，艇端仍要独立把最后状态记为零。
  report(sequence, gate.stop(reason));
}

int run(const Options &options)
{
  const int server = openListener(options);
  const auto allowed = address(options.peer);
  std::cout << "LISTEN " << options.bind << ':' << options.port << " PEER " << options.peer
            << " ECHO_ONLY" << std::endl;
  std::uint64_t sequence = 0;
  while (running)
  {
    pollfd event{server, POLLIN, 0};
    if (poll(&event, 1, 250) <= 0)
    {
      continue;
    }
    const int client = acceptClient(server, allowed, false);
    if (client >= 0)
    {
      serve(server, client, allowed, sequence);
      close(client);
    }
  }
  close(server);
  return 0;
}
} // namespace

int main(int argc, char **argv)
{
  try
  {
    std::signal(SIGINT, shutdownRequested);
    std::signal(SIGTERM, shutdownRequested);
    return run(parseOptions(argc, argv));
  }
  catch (const std::exception &error)
  {
    std::cerr << error.what()
              << "\n用法: auv2_manual_echo [--bind 艇端IP --peer 笔记本IP] [--port 17882]\n";
    return 1;
  }
}
