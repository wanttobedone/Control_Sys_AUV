#include "rov_auv2_output/operator_server.h"

#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <fstream>
#include <iostream>
#include <netinet/tcp.h>
#include <poll.h>
#include <regex>
#include <stdexcept>
#include <sys/socket.h>
#include <unistd.h>

namespace rov_auv2::output
{
namespace
{
using Clock = std::chrono::steady_clock;
using Deadline = Clock::time_point;
using Ms = std::chrono::milliseconds;

struct Socket
{
  int fd;
  explicit Socket(int n) : fd(n)
  {
  }
  Socket(const Socket &) = delete;
  Socket &operator=(const Socket &) = delete;
  ~Socket()
  {
    closeNow();
  }
  void closeNow()
  {
    if (fd >= 0)
    {
      close(fd);
      fd = -1;
    }
  }
};

in_addr address(const std::string &text)
{
  in_addr ip{};
  if (inet_pton(AF_INET, text.c_str(), &ip) != 1 || (ntohl(ip.s_addr) >> 24) == 0 ||
      (ntohl(ip.s_addr) >> 24) >= 224)
  {
    throw std::invalid_argument("invalid_ip");
  }
  return ip;
}

// 所有网络等待共用本帧的绝对期限。即使不断送来半行字节也不能续期。
void waitSocket(int fd, short events, Deadline deadline)
{
  pollfd poller{fd, events, 0};
  for (;;)
  {
    const auto left = std::chrono::ceil<Ms>(deadline - Clock::now()).count();
    if (left <= 0)
    {
      throw std::runtime_error("network_timeout");
    }
    const int rc = poll(&poller, 1, static_cast<int>(left));
    if (rc > 0 && (poller.revents & poller.events))
    {
      return;
    }
    if (rc >= 0 || errno != EINTR)
    {
      throw std::runtime_error(rc == 0 ? "network_timeout" : "network_closed");
    }
  }
}

// 一行可能分几次才写完。写完只表示交给了本机发送缓冲，对端断开时结束本轮。
void sendLine(int fd, const std::string &line, Deadline deadline)
{
  std::size_t sent = 0;
  while (Clock::now() < deadline)
  {
    const auto n = send(fd, line.data() + sent, line.size() - sent, MSG_NOSIGNAL);
    if (n >= 0)
    {
      sent += static_cast<std::size_t>(n);
      if (sent == line.size())
      {
        return;
      }
    }
    else if (errno == EAGAIN || errno == EWOULDBLOCK)
    {
      waitSocket(fd, POLLOUT, deadline);
    }
    else if (errno != EINTR)
    {
      throw std::runtime_error("network_closed");
    }
  }
  throw std::runtime_error("send_timeout");
}

std::string readLine(int fd, Deadline deadline)
{
  std::string data;
  char block[129];
  while (Clock::now() < deadline)
  {
    const auto n = recv(fd, block, sizeof(block), 0);
    if (n < 0 && errno == EINTR)
    {
      continue;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
    {
      waitSocket(fd, POLLIN, deadline);
      continue;
    }
    if (n <= 0)
    {
      throw std::runtime_error("network_closed");
    }
    data.append(block, static_cast<std::size_t>(n));
    if (data.size() > 128)
    {
      throw std::runtime_error("overlong_input");
    }
    const auto eol = data.find('\n');
    if (eol != std::string::npos)
    {
      if (eol + 1 != data.size() || Clock::now() >= deadline)
      {
        throw std::runtime_error("unexpected_input");
      }
      return data.substr(0, eol);
    }
  }
  throw std::runtime_error("input_timeout");
}

void handshake(int fd, const Network &cfg)
{
  // 握手与运行分开限时。艇端先报艇号、开机编号和空跑/实桨标志，URGC 核对一致后
  // 回 TAKE/3 和本轮操纵号，才算接管。端口探测和格式不对的连接都走不到这一步。
  const auto deadline = Clock::now() + Ms(1000);
  std::string boot;
  std::ifstream("/proc/sys/kernel/random/boot_id") >> boot;
  if (boot.empty())
  {
    throw std::runtime_error("missing_boot_id");
  }
  sendLine(fd, "BOAT/3 " + cfg.vehicle + " " + boot + (cfg.live ? " live\n" : " dry\n"), deadline);
  const auto take = readLine(fd, deadline);
  if (!std::regex_match(take, std::regex("TAKE/3 [0-9a-f]{32}")))
  {
    throw std::runtime_error("invalid_session");
  }
  std::clog << "AUV2 " << (cfg.live ? "LIVE" : "DRY") << " session " << take.substr(7) << '\n';
}
} // namespace

OperatorServer::OperatorServer(Network cfg, Receive receive, End end, Begin begin)
    : cfg_(std::move(cfg)), receive_(std::move(receive)), end_(std::move(end)),
      begin_(std::move(begin))
{
  worker_ = std::thread(
      [this]()
      {
        try
        {
          run();
        }
        catch (const std::exception &e)
        {
          if (!listening_)
          {
            ready_.set_exception(std::current_exception());
            return;
          }
          end_(e.what());
          std::cerr << "操纵连接终止 " << e.what() << '\n';
        }
      });
  try
  {
    ready_.get_future().get();
  }
  catch (...)
  {
    worker_.join();
    throw;
  }
}

OperatorServer::~OperatorServer()
{
  stopping_ = true;
  if (worker_.joinable())
  {
    worker_.join();
  }
}

void OperatorServer::run()
{
  // 每轮接管结束后，下一次必须重新握手。不得沿用旧序号或把排队连接当作新授权。
  while (!stopping_)
  {
    try
    {
      serve();
      end_("session_closed");
    }
    catch (const std::exception &e)
    {
      if (!listening_)
      {
        throw;
      }
      end_(e.what());
      std::cerr << "操纵连接终止 " << e.what() << '\n';
      std::this_thread::sleep_for(Ms(250));
    }
  }
}

void OperatorServer::serve()
{
  const auto local = address(cfg_.bind);
  const auto remote = address(cfg_.peer);
  const std::regex name("[a-zA-Z0-9][a-zA-Z0-9-]{0,62}");
  if (cfg_.port < 1024 || cfg_.port > 65535 || cfg_.port == 17882 || cfg_.port == 8810 ||
      ((ntohl(local.s_addr) >> 24) == 127) != ((ntohl(remote.s_addr) >> 24) == 127) ||
      !std::regex_match(cfg_.vehicle, name))
  {
    throw std::invalid_argument("invalid_operator_parameters");
  }
  Socket listener(socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0));
  const int yes = 1;
  sockaddr_in local_addr{};
  local_addr.sin_family = AF_INET;
  local_addr.sin_addr = local;
  local_addr.sin_port = htons(static_cast<std::uint16_t>(cfg_.port));
  if (listener.fd < 0 || setsockopt(listener.fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes)) ||
      bind(listener.fd, reinterpret_cast<sockaddr *>(&local_addr), sizeof(local_addr)) ||
      listen(listener.fd, 1))
  {
    throw std::runtime_error("operator_listen_failed");
  }
  std::clog << "AUV2 " << (cfg_.live ? "LIVE" : "DRY") << " listen " << cfg_.bind << ':'
            << cfg_.port << '\n';
  if (!listening_)
  {
    listening_ = true;
    ready_.set_value();
  }
  Socket client(-1);
  while (!stopping_)
  {
    pollfd p{listener.fd, POLLIN, 0};
    const int ret = poll(&p, 1, 100);
    if (ret == 0 || (ret < 0 && errno == EINTR))
    {
      continue;
    }
    if (ret < 0 || !(p.revents & POLLIN))
    {
      throw std::runtime_error("accept_failed");
    }
    sockaddr_in peer{};
    socklen_t size = sizeof(peer);
    client.fd = accept4(listener.fd, reinterpret_cast<sockaddr *>(&peer), &size,
                        SOCK_CLOEXEC | SOCK_NONBLOCK);
    if (client.fd < 0)
    {
      if (errno == EINTR || errno == EAGAIN || errno == ECONNABORTED)
      {
        continue;
      }
      throw std::runtime_error("accept_failed");
    }
    if (peer.sin_addr.s_addr != remote.s_addr)
    {
      client.closeNow();
      continue;
    }
    // 端口探测、格式不对以及握手中途关闭都不代表操作者已接管，继续等下一个连接。
    if (setsockopt(client.fd, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes)))
    {
      throw std::runtime_error("operator_socket_failed");
    }
    try
    {
      handshake(client.fd, cfg_);
      if (!begin_())
      {
        throw std::runtime_error("previous_session_stopping");
      }
      break;
    }
    catch (const std::runtime_error &e)
    {
      std::cerr << "握手未完成，继续等待操作者 " << e.what() << '\n';
      client.closeNow();
    }
  }
  // 合法 TAKE/3 只接受一次。此后哪怕首条命令就失效，也不能替换操作者。
  listener.closeNow();
  if (stopping_)
  {
    return;
  }
  auto deadline = Clock::now() + Ms(manual::kTimeoutMs);
  for (std::uint64_t seq = 1; !stopping_; ++seq)
  {
    const auto next = Clock::now() + Ms(manual::kPeriodMs);
    sendLine(client.fd, "POLL/3 " + std::to_string(seq) + "\n", deadline);
    const auto input =
        manual::decode(readLine(client.fd, deadline), seq, manual::Protocol::Operator);
    if (!input || Clock::now() >= deadline || stopping_)
    {
      throw std::runtime_error("invalid_operator_input");
    }
    deadline = Clock::now() + Ms(manual::kTimeoutMs);
    auto reply = receive_(*input, seq);
    if (input->action == manual::Action::Lost)
    {
      reply.preview = manual::Preview{manual::State::Lost, {}};
    }
    // 干跑版只报告计算结果。最后提交的序号在真实版也可能落后当前输入一帧。
    auto line = manual::encode(seq, reply.preview, manual::Protocol::Operator);
    line.pop_back();
    line += reply.enabled ? " enabled " : " blocked ";
    line += reply.reason + " " + std::to_string(reply.published_sequence) + " " +
            reply.published_kind + " " + reply.lock_state + " " + std::to_string(reply.held_ms) +
            " " + std::to_string(reply.limit_percent) + "\n";
    sendLine(client.fd, line, deadline);
    if (reply.preview.state == manual::State::Stopped || reply.preview.state == manual::State::Lost)
    {
      return;
    }
    std::this_thread::sleep_until(next);
  }
}
} // namespace rov_auv2::output
