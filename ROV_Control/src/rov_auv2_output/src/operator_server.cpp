#include "rov_auv2_output/operator_server.h"

#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <fstream>
#include <iostream>
#include <memory>
#include <netinet/tcp.h>
#include <openssl/err.h>
#include <openssl/ssl.h>
#include <openssl/x509v3.h>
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
void waitTls(SSL *tls, int result, Deadline deadline)
{
  const int error = SSL_get_error(tls, result);
  if (error != SSL_ERROR_WANT_READ && error != SSL_ERROR_WANT_WRITE)
  {
    throw std::runtime_error("tls_closed_or_invalid");
  }
  pollfd poller{SSL_get_fd(tls),
                static_cast<short>(error == SSL_ERROR_WANT_READ ? POLLIN : POLLOUT), 0};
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

void sendLine(SSL *tls, const std::string &line, Deadline deadline)
{
  while (Clock::now() < deadline)
  {
    ERR_clear_error();
    const int n = SSL_write(tls, line.data(), static_cast<int>(line.size()));
    if (n == static_cast<int>(line.size()))
    {
      return;
    }
    waitTls(tls, n, deadline);
  }
  throw std::runtime_error("send_timeout");
}

std::string readLine(SSL *tls, Deadline deadline)
{
  std::string data;
  char block[129];
  while (Clock::now() < deadline)
  {
    ERR_clear_error();
    const int n = SSL_read(tls, block, sizeof(block));
    if (n <= 0)
    {
      waitTls(tls, n, deadline);
      continue;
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

void handshake(SSL *tls, const Network &cfg)
{
  // 握手与运行分开限时。校验证书链、用途和唯一允许的操作者证书名称。
  const auto deadline = Clock::now() + Ms(1000);
  auto *param = SSL_get0_param(tls);
  X509_VERIFY_PARAM_set_hostflags(param, X509_CHECK_FLAG_NO_WILDCARDS);
  if (X509_VERIFY_PARAM_set1_host(param, cfg.client.c_str(), cfg.client.size()) != 1)
  {
    throw std::runtime_error("invalid_client_name");
  }
  while (true)
  {
    ERR_clear_error();
    const int rc = SSL_accept(tls);
    if (rc == 1)
    {
      break;
    }
    waitTls(tls, rc, deadline);
  }
  if (SSL_get_verify_result(tls) != X509_V_OK)
  {
    throw std::runtime_error("client_certificate_invalid");
  }
  std::string boot;
  std::ifstream("/proc/sys/kernel/random/boot_id") >> boot;
  if (boot.empty())
  {
    throw std::runtime_error("missing_boot_id");
  }
  sendLine(tls, "BOAT/3 " + cfg.vehicle + " " + boot + (cfg.live ? " live\n" : " dry\n"), deadline);
  const auto take = readLine(tls, deadline);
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
  // 每轮接管结束后，下一次必须重新认证。不得沿用旧序号或把排队连接当作新授权。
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
      !std::regex_match(cfg_.vehicle, name) || !std::regex_match(cfg_.client, name) ||
      cfg_.vehicle == cfg_.client)
  {
    throw std::invalid_argument("invalid_operator_parameters");
  }
  std::unique_ptr<SSL_CTX, decltype(&SSL_CTX_free)> ctx(SSL_CTX_new(TLS_server_method()),
                                                        SSL_CTX_free);
  if (!ctx || SSL_CTX_set_min_proto_version(ctx.get(), TLS1_3_VERSION) != 1 ||
      SSL_CTX_load_verify_locations(ctx.get(), cfg_.ca.c_str(), nullptr) != 1 ||
      SSL_CTX_use_certificate_chain_file(ctx.get(), cfg_.certificate.c_str()) != 1 ||
      SSL_CTX_use_PrivateKey_file(ctx.get(), cfg_.key.c_str(), SSL_FILETYPE_PEM) != 1 ||
      SSL_CTX_check_private_key(ctx.get()) != 1)
  {
    throw std::invalid_argument("invalid_certificate_configuration");
  }
  SSL_CTX_set_verify(ctx.get(), SSL_VERIFY_PEER | SSL_VERIFY_FAIL_IF_NO_PEER_CERT, nullptr);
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
  std::unique_ptr<SSL, decltype(&SSL_free)> tls(nullptr, SSL_free);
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
    // 端口探测、证书不匹配以及握手中途关闭都不代表操作者已接管。
    // 每次尝试独立创建 TLS 状态，仍然限制对端、证书、艇号和握手时限。
    ERR_clear_error();
    tls.reset(SSL_new(ctx.get()));
    if (!tls || SSL_set_fd(tls.get(), client.fd) != 1 ||
        setsockopt(client.fd, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes)))
    {
      throw std::runtime_error("operator_socket_failed");
    }
    try
    {
      handshake(tls.get(), cfg_);
      if (!begin_())
      {
        throw std::runtime_error("previous_session_stopping");
      }
      break;
    }
    catch (const std::runtime_error &e)
    {
      std::cerr << "握手未完成，继续等待操作者 " << e.what() << '\n';
      tls.reset();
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
    sendLine(tls.get(), "POLL/3 " + std::to_string(seq) + "\n", deadline);
    const auto input =
        manual::decode(readLine(tls.get(), deadline), seq, manual::Protocol::Operator);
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
            "\n";
    sendLine(tls.get(), line, deadline);
    if (reply.preview.state == manual::State::Stopped || reply.preview.state == manual::State::Lost)
    {
      SSL_shutdown(tls.get());
      return;
    }
    std::this_thread::sleep_until(next);
  }
}
} // namespace rov_auv2::output
