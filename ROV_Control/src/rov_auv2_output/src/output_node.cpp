// AUV2 开环节点。默认构建只有空跑程序，真实发布者仅存在于独立编译的目标。
// 外部操作者负责模式和解锁。本节点不创建 VehicleCommand，不执行参数写入。
#include "rov_auv2_output/operator_server.h"

#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#if defined(AUV2_PHYSICAL_OUTPUT) || defined(AUV2_TEST_OUTPUT)
#include <px4_msgs/msg/actuator_motors.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#endif

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <mutex>
#include <optional>
#include <sstream>

namespace
{
static_assert(std::atomic_bool::is_always_lock_free);
std::atomic_bool exit_requested{false};
void requestExit(int)
{
  // 信号处理期间不能取锁或调用 ROS。下一次执行器循环仍有可用的 DDS 上下文。
  exit_requested.store(true, std::memory_order_relaxed);
}
} // namespace

namespace rov_auv2::output
{
namespace
{
using Vehicle = px4_msgs::msg::VehicleStatus;
static_assert(Vehicle::MESSAGE_VERSION == 5, "AUV2 output expects firmware 672f8660e0");
using Clock = std::chrono::steady_clock;
TimeMs nowMs()
{
  return std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now().time_since_epoch())
      .count();
}

#if defined(AUV2_PHYSICAL_OUTPUT) || defined(AUV2_TEST_OUTPUT)
using MotorsMsg = px4_msgs::msg::ActuatorMotors;
using OffboardMsg = px4_msgs::msg::OffboardControlMode;
static_assert(MotorsMsg::MESSAGE_VERSION == 0 && MotorsMsg::NUM_CONTROLS == 12);
#endif

std::string diagnostics(const Decision &d, const std::string &mode, bool readers_matched)
{
  // 两组都是计算量，单位是 [-1,1]。绝不能把它们标成桨的 RPM、PWM 或物理反馈。
  std::ostringstream line;
  line << "{\"mode\":\"" << mode << "\",\"reason\":\"" << d.reason
       << "\",\"enabled\":" << std::boolalpha << d.enabled << ",\"heartbeat\":" << d.heartbeat
       << ",\"eligible_to_publish\":" << d.motors << ",\"terminal\":" << d.terminal
       << ",\"readers_matched\":" << readers_matched;
  for (const bool actual : {false, true})
  {
    line << (actual ? ",\"gated\":[" : ",\"mapped\":[");
    const auto &values = actual ? d.control : d.preview;
    for (std::size_t i = 0; i < 8; ++i)
    {
      line << (i > 0 ? "," : "") << values[i];
    }
    line << ']';
  }
  return line.str() + "}";
}
} // namespace

class OutputNode final : public rclcpp::Node
{
public:
  OutputNode() : Node("auv2_output")
  {
    const char *transport = std::getenv("FASTDDS_BUILTIN_TRANSPORTS");
    if (!transport || std::string(transport) != "SHM" ||
        std::string(rmw_get_implementation_identifier()) != "rmw_fastrtps_cpp" ||
        get_parameter("use_sim_time").as_bool())
    {
      throw std::runtime_error("执行端要求本机 Fast DDS SHM 和真实时钟");
    }
    Network net;
    net.bind = declare_parameter<std::string>("bind", "127.0.0.1");
    net.peer = declare_parameter<std::string>("peer", "127.0.0.1");
    net.vehicle = declare_parameter<std::string>("vehicle_id", "auv2-lab");
    net.client = declare_parameter<std::string>("operator_id", "operator-lab");
    net.ca = declare_parameter<std::string>("ca", "");
    net.certificate = declare_parameter<std::string>("certificate", "");
    net.key = declare_parameter<std::string>("key", "");
    const auto port = declare_parameter<int>("port", 17883);
    if (port < 1024 || port > 65535 || net.ca.empty() || net.certificate.empty() || net.key.empty())
    {
      throw std::invalid_argument("必须指定有效的 port、ca、certificate 和 key 文件");
    }
    net.port = static_cast<int>(port);
    const auto id = declare_parameter<int>("system_id", 1);
    if (id < 1 || id > 255)
    {
      throw std::invalid_argument("system_id 必须在 1..255");
    }
    system_id_ = static_cast<std::uint32_t>(id);
    const auto motor =
        declare_parameter<std::vector<std::int64_t>>("motor", std::vector<std::int64_t>{});
    const auto sign =
        declare_parameter<std::vector<std::int64_t>>("sign", std::vector<std::int64_t>{});
    const auto limit = declare_parameter<std::vector<double>>("limit", std::vector<double>{});
    if (motor.size() != 8 || sign.size() != 8 || limit.size() != 8)
    {
      throw std::invalid_argument("motor、sign、limit 必须分别给出 8 项，不猜测实艇配置");
    }
    Mapping map;
    for (std::size_t i = 0; i < 8; ++i)
    {
      if (motor[i] < 1 || motor[i] > 8 || (sign[i] != -1 && sign[i] != 1))
      {
        throw std::invalid_argument("桨号或符号超出有效范围");
      }
      map.motor[i] = static_cast<int>(motor[i]);
      map.sign[i] = static_cast<int>(sign[i]);
      map.limit[i] = limit[i];
    }
    gate_ = std::make_unique<OutputGate>(map, declare_parameter<int>("status_timeout_ms", 750));
    std::string status_topic = "/fmu/out/vehicle_status_v5";
#ifdef AUV2_PHYSICAL_OUTPUT
    // 这些参数是运营者填写的实测记录确认，不是对固件参数的在线检查。
    if (!declare_parameter<bool>("mapping_verified", false) ||
        !declare_parameter<bool>("neutral_verified", false) ||
        !declare_parameter<bool>("loss_verified", false) ||
        !declare_parameter<bool>("allow_output", false))
    {
      throw std::invalid_argument("缺少本艇实测映射、中立、失联记录或本次输出许可");
    }
    mode_ = "live";
    net.live = true;
    createOutputs("/fmu/in/");
#elif defined(AUV2_TEST_OUTPUT)
    // 单独构建，不安装。它与实机版共用消息组装逻辑，话题固定为测试域中的模拟接收器。
    if (get_node_base_interface()->get_context()->get_domain_id() == 0 || net.bind != "127.0.0.1" ||
        net.peer != net.bind)
    {
      throw std::runtime_error("测试程序必须使用非零域和回环地址");
    }
    mode_ = "fixture";
    status_topic = "/auv2_test/vehicle_status_v5";
    createOutputs("/auv2_test/in/");
#endif
    // 只保留最新的飞控状态，消息自带源时刻，重复帧不能续期。
    status_ =
        create_subscription<Vehicle>(status_topic, rclcpp::SensorDataQoS().keep_last(1),
                                     [this](const Vehicle &msg, const rclcpp::MessageInfo &info)
                                     { onStatus(msg, info.get_rmw_message_info().publisher_gid); });
    if (status_->get_topic_name() != status_topic)
    {
      throw std::runtime_error("飞控上锁状态不允许重映射");
    }
    diagnostic_ = create_publisher<std_msgs::msg::String>("output/preview", rclcpp::QoS(1));
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() { tick(); });
    server_ = std::make_unique<OperatorServer>(
        net,
        [this](const manual::Input &input, std::uint64_t sequence)
        {
          const auto received = nowMs();
          std::lock_guard<std::mutex> guard(lock_);
          const auto t = nowMs();
          if (t - received >= manual::kTimeoutMs)
          {
            gate_->stop("dispatch_timeout", t);
          }
          const auto preview = gate_->update(input, t);
          current_sequence_ = sequence;
          return OperatorReply{preview, gate_->enabled(), gate_->reason(), published_sequence_,
                               published_kind_};
        },
        [this](const std::string &reason)
        {
          std::lock_guard<std::mutex> guard(lock_);
          gate_->stop(reason, nowMs());
        });
  }

private:
  void onStatus(const Vehicle &msg, const rmw_gid_t &publisher)
  {
    std::lock_guard<std::mutex> guard(lock_);
    // 同一把锁内再取时，避免较早排队的状态回调带着旧时间进入最新输入之后。
    const auto wall = now().nanoseconds() / 1000;
    const auto t = nowMs();
    // 即使前后两次发现的发布者数量均为 1，串口 Agent 重启也不能延续原操纵会话。
    if (status_->get_publisher_count() != 1 || msg.system_id != system_id_ ||
        (source_ && std::memcmp(source_->data, publisher.data, sizeof(publisher.data)) != 0) ||
        (msg.arming_state != Vehicle::ARMING_STATE_ARMED &&
         msg.arming_state != Vehicle::ARMING_STATE_DISARMED) ||
        wall <= 0 || msg.timestamp > static_cast<std::uint64_t>(wall + 2000))
    {
      gate_->stop("status_source_invalid", t);
      return;
    }
    source_ = publisher;
    const auto stamp = static_cast<std::int64_t>(msg.timestamp);
    const auto age = std::max<TimeMs>(0, (wall - stamp + 999) / 1000);
    gate_->onStatus({msg.arming_state == Vehicle::ARMING_STATE_ARMED,
                     msg.nav_state == Vehicle::NAVIGATION_STATE_OFFBOARD, msg.failsafe, stamp, age,
                     msg.armed_time, msg.nav_state_timestamp},
                    t);
  }

#if defined(AUV2_PHYSICAL_OUTPUT) || defined(AUV2_TEST_OUTPUT)
  void createOutputs(const std::string &prefix)
  {
    // 两路均为 volatile，只保留最新值，不在新订阅者到来时补发旧推力。
    const auto qos = rclcpp::QoS(1).best_effort().durability_volatile();
    offboard_ = create_publisher<OffboardMsg>(prefix + "offboard_control_mode", qos);
    motors_ = create_publisher<MotorsMsg>(prefix + "actuator_motors", qos);
    if (offboard_->get_topic_name() != prefix + "offboard_control_mode" ||
        motors_->get_topic_name() != prefix + "actuator_motors")
    {
      throw std::runtime_error("执行器输出不允许话题重映射");
    }
  }

  void publish(const Decision &d)
  {
    const auto stamp = static_cast<std::uint64_t>(now().nanoseconds() / 1000);
    if (d.motors)
    {
      MotorsMsg command;
      command.timestamp = stamp;
      command.timestamp_sample = stamp;
      command.reversible_flags = 0x00ff;
      command.control = d.control;
      motors_->publish(command);
      const bool zero =
          std::all_of(d.control.begin(), d.control.begin() + 8, [](float x) { return x == 0.f; });
      published_sequence_ = current_sequence_;
      published_kind_ = zero ? "zero" : "drive";
      if (zero && gate_->noteNeutralPublished())
      {
        // 操纵 TCP 可能早已断开，记录 ROS 实际提交的尾帧，不冒充飞控或电调反馈。
        RCLCPP_INFO(get_logger(), "AUV2 %s 已向 ROS 提交 5 帧中立，序号 %llu，原因 %s",
                    mode_.c_str(), static_cast<unsigned long long>(current_sequence_),
                    d.reason.c_str());
      }
    }
    if (d.heartbeat)
    {
      OffboardMsg mode;
      mode.timestamp = stamp;
      mode.direct_actuator = true; // 所有位置、速度和姿态控制标志保持 false。
      offboard_->publish(mode);
    }
  }
  rclcpp::Publisher<OffboardMsg>::SharedPtr offboard_;
  rclcpp::Publisher<MotorsMsg>::SharedPtr motors_;
#endif

  void tick()
  {
    Decision decision;
    bool readers_matched = false;
    {
      std::lock_guard<std::mutex> guard(lock_);
      const auto t = nowMs();
      if (exit_requested.load(std::memory_order_relaxed))
      {
        gate_->stop("process_shutdown", t);
      }
      if (status_->get_publisher_count() > 1)
      {
        gate_->stop("status_conflict", t);
      }
#if defined(AUV2_PHYSICAL_OUTPUT) || defined(AUV2_TEST_OUTPUT)
      // 唯一输出端。发现同名发布者时停止争用，任何新输入都不能自动恢复。
      const bool conflict = count_publishers(offboard_->get_topic_name()) > 1 ||
                            count_publishers(motors_->get_topic_name()) > 1;
      if (conflict)
      {
        gate_->stop("duplicate_output", t);
      }
#endif
      decision = gate_->tick(t);
#if defined(AUV2_PHYSICAL_OUTPUT) || defined(AUV2_TEST_OUTPUT)
      // 防止只连上心跳而电机通道未匹配时进入 Offboard。丢失任一路均撤销会话。
      // 订阅端先发现发布者时，反向的匹配仍可能没完成。用执行侧本拍的实读值
      // 回报建链情况，以便开测前核对。它不等于飞控收到指令或推进器已动作。
      readers_matched = offboard_->get_subscription_count() && motors_->get_subscription_count();
      if (decision.heartbeat && !readers_matched)
      {
        gate_->stop("missing_output_reader", t);
        decision = gate_->tick(t);
      }
      // 重名发布者会撤销心跳和非零权限。若本程序刚在输出，也要发送停止尾帧。
      publish(decision);
#else
      if (decision.terminal && decision.motors)
      {
        gate_->noteNeutralPublished(); // 干跑只模拟门控计数，published_kind 始终为 none。
      }
#endif
    }
    if (last_reason_ != decision.reason)
    {
      last_reason_ = decision.reason;
      RCLCPP_INFO(get_logger(), "AUV2 %s: %s", mode_.c_str(), last_reason_.c_str());
    }
    std_msgs::msg::String report;
    report.data = diagnostics(decision, mode_, readers_matched);
    diagnostic_->publish(report);
  }

  std::uint32_t system_id_ = 0;
  std::string mode_ = "dry", last_reason_;
  std::unique_ptr<OutputGate> gate_;
  std::mutex lock_;
  std::optional<rmw_gid_t> source_;
  std::uint64_t current_sequence_ = 0;
  std::uint64_t published_sequence_ = 0;
  std::string published_kind_ = "none";
  rclcpp::Subscription<Vehicle>::SharedPtr status_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diagnostic_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<OperatorServer> server_; // 先关连接和线程，再销毁锁与门控。
};
} // namespace rov_auv2::output

int main(int argc, char **argv)
{
  std::signal(SIGPIPE, SIG_IGN);
  std::signal(SIGINT, requestExit);
  std::signal(SIGTERM, requestExit);
  std::signal(SIGHUP, requestExit);
  rclcpp::init(argc, argv, rclcpp::InitOptions{}, rclcpp::SignalHandlerOptions::None);
  try
  {
    auto node = std::make_shared<rov_auv2::output::OutputNode>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::exception_ptr failure;
    try
    {
      while (rclcpp::ok() && !exit_requested.load(std::memory_order_relaxed))
      {
        executor.spin_once(std::chrono::milliseconds(20));
      }
    }
    catch (...)
    {
      failure = std::current_exception();
      requestExit(0);
    }
    // 普通退出时留出五个 20 ms 周期发送中立量，再关闭 DDS。进程被强杀、主机失电
    // 或串口断开时这段代码没有机会工作，那些情况必须由飞控自身的失联保护处理。
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(140);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
    {
      executor.spin_once(std::chrono::milliseconds(20));
    }
    executor.remove_node(node);
    node.reset();
    if (failure)
    {
      std::rethrow_exception(failure);
    }
    rclcpp::shutdown();
    return 0;
  }
  catch (const std::exception &e)
  {
    std::cerr << "开环节点启动或运行失败 " << e.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
}
