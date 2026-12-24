// 只读网关。单线程 ROS 执行器定时执行非阻塞 socket 操作，不持有飞控输入端点。
#include "rov_auv2_gateway/telemetry.h"
#include <rclcpp/rclcpp.hpp>

#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <fstream>
#include <iostream>
#include <netinet/tcp.h>
#include <optional>
#include <sys/socket.h>
#include <unistd.h>

namespace rov_auv2::gateway
{
namespace
{
TimeUs steadyUs()
{
  using namespace std::chrono;
  return duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
}

std::string bootId()
{
  std::string value;
  std::ifstream("/proc/sys/kernel/random/boot_id") >> value;
  return value;
}

in_addr endpoint(const std::string &ip)
{
  in_addr out{};
  if (inet_pton(AF_INET, ip.c_str(), &out) != 1 || (ntohl(out.s_addr) >> 24) == 0 ||
      (ntohl(out.s_addr) >> 24) >= 224)
  {
    throw std::invalid_argument("bind 和 peer 必须是明确的 IPv4 单播地址");
  }
  return out;
}
} // namespace

class BridgeNode final : public rclcpp::Node
{
public:
  BridgeNode()
      : Node("telemetry"), cache_(declare_parameter<std::string>("vehicle_id", "auv2-lab"),
                                  bootId(), declare_parameter<std::string>("origin", "live"))
  {
    if (get_parameter("use_sim_time").as_bool() && get_parameter("origin").as_string() != "sim")
    {
      throw std::invalid_argument("仿真时钟不能标为实艇遥测");
    }
    const auto bind_ip = declare_parameter<std::string>("bind", "127.0.0.1");
    const auto peer_ip = declare_parameter<std::string>("peer", "127.0.0.1");
    const auto port = declare_parameter<int>("port", 8810);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr = endpoint(bind_ip);
    peer_ = endpoint(peer_ip);
    if (port < 1024 || port > 65535 ||
        (((ntohl(address.sin_addr.s_addr) >> 24) == 127) != ((ntohl(peer_.s_addr) >> 24) == 127)))
    {
      throw std::invalid_argument("核对 port 与两端实际网卡地址");
    }
    address.sin_port = htons(static_cast<std::uint16_t>(port));
    sub_ = create_subscription<Report>(
        "state/eskf/estimate", rclcpp::QoS(1),
        [this](const Report &r, const rclcpp::MessageInfo &info)
        {
          // 同主题出现两个估计节点时作废，换发布者后从新的时间基准开始。
          const auto &gid = info.get_rmw_message_info().publisher_gid;
          if (last_gid_ && std::memcmp(gid.data, last_gid_->data, sizeof(gid.data)) != 0)
          {
            cache_.invalidate("publisher_changed");
          }
          last_gid_ = gid;
          if (sub_->get_publisher_count() == 1)
          {
            cache_.onEstimate(r, now().nanoseconds() / 1000, steadyUs());
          }
          else
          {
            cache_.invalidate("publisher_conflict");
          }
        });
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { publishFrame(); });
    server_ = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    const int yes = 1;
    if (server_ < 0 || setsockopt(server_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes)) != 0 ||
        bind(server_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0 ||
        listen(server_, 2) != 0)
    {
      if (server_ >= 0)
      {
        close(server_);
      }
      throw std::runtime_error("艇况 TCP 监听失败，检查地址及端口占用");
    }
    RCLCPP_INFO(get_logger(), "只读艇况 %s:%d，允许 %s", bind_ip.c_str(), static_cast<int>(port),
                peer_ip.c_str());
  }

  ~BridgeNode() override
  {
    disconnect();
    close(server_);
  }

private:
  void disconnect()
  {
    if (client_ >= 0)
    {
      close(client_);
      client_ = -1;
    }
    pending_.clear();
    offset_ = 0;
  }

  void publishFrame()
  {
    sockaddr_in remote{};
    socklen_t length = sizeof(remote);
    const int fd = accept4(server_, reinterpret_cast<sockaddr *>(&remote), &length,
                           SOCK_CLOEXEC | SOCK_NONBLOCK);
    if (fd >= 0)
    {
      const int yes = 1;
      if (client_ >= 0 || remote.sin_addr.s_addr != peer_.s_addr ||
          setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes)) != 0)
      {
        close(fd);
      }
      else
      {
        client_ = fd;
      }
    }
    if (client_ < 0)
    {
      return;
    }
    // 协议单向，客户端主动发字节或关闭时断开。不能把该口当命令解释器。
    char c;
    const auto peek = recv(client_, &c, 1, MSG_PEEK | MSG_DONTWAIT);
    if (peek >= 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR))
    {
      disconnect();
      return;
    }
    if (sub_->get_publisher_count() != 1)
    {
      cache_.invalidate("publisher_unavailable");
    }
    const TimeUs t = steadyUs();
    if (!pending_.empty() && t - started_ >= 150000)
    {
      disconnect();
      return;
    }
    // 半帧必须发完或断开。整帧尚未发出时可直接替换，拥塞的截止时间不随之延长。
    if (offset_ == 0)
    {
      if (pending_.empty())
      {
        started_ = t;
      }
      pending_ = cache_.buildTelemetry(t);
    }
    const auto bytes =
        send(client_, pending_.data() + offset_, pending_.size() - offset_, MSG_NOSIGNAL);
    if (bytes > 0)
    {
      offset_ += static_cast<std::size_t>(bytes);
      if (offset_ == pending_.size())
      {
        pending_.clear();
        offset_ = 0;
      }
    }
    else if (bytes == 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR))
    {
      disconnect();
    }
  }

  Summary cache_;
  int server_ = -1;
  int client_ = -1;
  in_addr peer_{};
  std::string pending_;
  std::size_t offset_ = 0;
  TimeUs started_ = 0;
  std::optional<rmw_gid_t> last_gid_;
  rclcpp::Subscription<Report>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace rov_auv2::gateway

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<rov_auv2::gateway::BridgeNode>());
    rclcpp::shutdown();
    return 0;
  }
  catch (const std::exception &e)
  {
    std::cerr << "艇况网关退出 " << e.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
}
