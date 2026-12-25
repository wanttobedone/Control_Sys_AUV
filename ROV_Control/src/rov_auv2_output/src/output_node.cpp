// AUV2 开环节点。默认构建只有空跑程序，真实发布者仅存在于独立编译的目标。
// 本机先核对长按、ACK 和新鲜的飞控状态。只请求模式与普通解锁/上锁，不写参数。
#include "rov_auv2_output/operator_server.h"

#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#if defined(AUV2_PHYSICAL_OUTPUT) || defined(AUV2_TEST_OUTPUT)
#include <px4_msgs/msg/actuator_motors.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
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
using Command = px4_msgs::msg::VehicleCommand;
using Ack = px4_msgs::msg::VehicleCommandAck;
static_assert(Command::MESSAGE_VERSION == 1 && Ack::MESSAGE_VERSION == 2);
static_assert(MotorsMsg::MESSAGE_VERSION == 0 && MotorsMsg::NUM_CONTROLS == 12);

// ARM 与 DISARM 使用相同的 MAVLink 命令号。Commander 将源组件回填到 ACK 的目标组件，
// 因此给上锁使用不同的回执地址，避免迟到的 ARM 回执被当成 DISARM 的确认。
constexpr std::uint16_t kOperator = 191;
constexpr std::uint16_t kLockOperator = 192;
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
    const auto timeout = declare_parameter<int>("status_timeout_ms", 750);
    std::string status_topic = "/fmu/out/vehicle_status_v5";
#ifdef AUV2_PHYSICAL_OUTPUT
    // 这些参数是运营者填写的实测记录确认，不是对固件参数的在线检查。
    if (!declare_parameter<bool>("mapping_verified", false) ||
        !declare_parameter<bool>("neutral_verified", false) ||
        !declare_parameter<bool>("loss_verified", false) ||
        !declare_parameter<bool>("allow_output", false))
    {
      throw std::invalid_argument("缺少本艇实测映射、中立、失联记录或本艇输出许可");
    }
    mode_ = "live";
    net.live = true;
    createOutputs("/fmu/in/", "/fmu/out/vehicle_command_ack_v2");
#elif defined(AUV2_TEST_OUTPUT)
    // 单独构建，不安装。它与实机版共用消息组装逻辑，话题固定为测试域中的模拟接收器。
    if (get_node_base_interface()->get_context()->get_domain_id() == 0 || net.bind != "127.0.0.1" ||
        net.peer != net.bind)
    {
      throw std::runtime_error("测试程序必须使用非零域和回环地址");
    }
    mode_ = "fixture";
    status_topic = "/auv2_test/vehicle_status_v5";
    createOutputs("/auv2_test/in/", "/auv2_test/vehicle_command_ack_v2");
#endif
    gate_ = std::make_unique<OutputGate>(map, timeout, mode_ == "dry");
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
          return OperatorReply{
              preview,         gate_->enabled(),    gate_->reason(), published_sequence_,
              published_kind_, gate_->lockState(t), gate_->heldMs(t)};
        },
        [this](const std::string &reason)
        {
          std::lock_guard<std::mutex> guard(lock_);
          if (operator_connected_)
          {
            gate_->stop(reason, nowMs());
            operator_connected_ = false;
          }
        },
        [this]()
        {
          std::lock_guard<std::mutex> guard(lock_);
          if (exit_requested.load(std::memory_order_relaxed) || !gate_->resetSession(nowMs()))
          {
            return false;
          }
          operator_connected_ = true;
          current_sequence_ = published_sequence_ = 0;
          published_kind_ = "none";
          return true;
        });
  }

  bool shutdownComplete() const
  {
    return shutdown_complete_;
  }

private:
  void onStatus(const Vehicle &msg, const rmw_gid_t &publisher)
  {
    std::lock_guard<std::mutex> guard(lock_);
    // 同一把锁内再取时，避免较早排队的状态回调带着旧时间进入最新输入之后。
    const auto wall = now().nanoseconds() / 1000;
    const auto t = nowMs();
    // 即使前后两次发现的发布者数量均为 1，串口 Agent 重启也不能延续原操纵会话。
    const bool changed =
        source_ && std::memcmp(source_->data, publisher.data, sizeof(publisher.data)) != 0;
    const bool invalid = status_->get_publisher_count() != 1 || msg.system_id != system_id_ ||
                         (msg.arming_state != Vehicle::ARMING_STATE_ARMED &&
                          msg.arming_state != Vehicle::ARMING_STATE_DISARMED) ||
                         wall <= 0 || msg.timestamp > static_cast<std::uint64_t>(wall + 2000);
    if (invalid || changed)
    {
      // 新源不能续用旧权限。随后允许唯一、系统号匹配的新发布者报告上锁，
      // 以便串口服务重启后能重新认证。待命期间只清空缓存，不发命令。
      if (operator_connected_)
      {
        gate_->stop("status_source_invalid", t);
      }
      gate_->invalidateStatus();
      if (invalid)
      {
        return;
      }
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
  void createOutputs(const std::string &prefix, const std::string &ack_topic)
  {
    // 两路均为 volatile，只保留最新值，不在新订阅者到来时补发旧推力。
    const auto qos = rclcpp::QoS(1).best_effort().durability_volatile();
    offboard_ = create_publisher<OffboardMsg>(prefix + "offboard_control_mode", qos);
    motors_ = create_publisher<MotorsMsg>(prefix + "actuator_motors", qos);
    command_ = create_publisher<Command>(prefix + "vehicle_command_v1", qos);
    ack_ = create_subscription<Ack>(ack_topic, rclcpp::SensorDataQoS(),
                                    [this](const Ack &msg) { onAck(msg); });
    if (offboard_->get_topic_name() != prefix + "offboard_control_mode" ||
        command_->get_topic_name() != prefix + "vehicle_command_v1" ||
        ack_->get_topic_name() != ack_topic ||
        motors_->get_topic_name() != prefix + "actuator_motors")
    {
      throw std::runtime_error("执行器输出不允许话题重映射");
    }
  }

  void onAck(const Ack &msg)
  {
    std::lock_guard<std::mutex> guard(lock_);
    const auto request = gate_->pending();
    const auto wall = now().nanoseconds() / 1000;
    if (request == Request::None || request != sent_request_ || msg.command != sent_command_ ||
        msg.target_system != system_id_ || msg.target_component != sent_component_ ||
        msg.timestamp < sent_us_ || wall < 0 ||
        msg.timestamp > static_cast<std::uint64_t>(wall + 2000) || msg.from_external ||
        ack_->get_publisher_count() != 1 || msg.result == Ack::VEHICLE_CMD_RESULT_IN_PROGRESS)
    {
      return;
    }
    RCLCPP_INFO(get_logger(), "飞控命令 %u，ACK %u，结果参数 %d", msg.command, unsigned(msg.result),
                msg.result_param2);
    gate_->onAck(request, msg.result == Ack::VEHICLE_CMD_RESULT_ACCEPTED, nowMs());
  }

  void sendRequest(Request request, std::uint64_t stamp, bool retry)
  {
    Command cmd;
    cmd.timestamp = stamp;
    cmd.target_system = cmd.source_system = system_id_;
    cmd.target_component = 1;
    cmd.source_component = request == Request::Disarm ? kLockOperator : kOperator;
    cmd.from_external = true;
    if (request == Request::Offboard)
    {
      cmd.command = Command::VEHICLE_CMD_DO_SET_MODE;
      cmd.param1 = 1.f; // MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
      cmd.param2 = 6.f; // PX4_CUSTOM_MAIN_MODE_OFFBOARD
    }
    else
    {
      cmd.command = Command::VEHICLE_CMD_COMPONENT_ARM_DISARM;
      cmd.param1 = request == Request::Arm ? 1.f : 0.f;
      cmd.param2 = 0.f; // 只发普通请求，保留 PX4 对解锁、上锁的全部检查。
    }
    sent_request_ = request;
    if (!retry)
    {
      // 同一次上锁的重发共用首次请求的时间下界，避免遗漏稍晚抵达的回执。
      sent_us_ = stamp;
    }
    sent_command_ = cmd.command;
    sent_component_ = cmd.source_component;
    command_->publish(cmd);
    RCLCPP_INFO(get_logger(), "已请求飞控 %s，等待 ACK 和状态",
                request == Request::Offboard ? "Offboard"
                : request == Request::Arm    ? "解锁"
                                             : "上锁");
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
    if (d.request != Request::None)
    {
      sendRequest(d.request, stamp, d.retry);
    }
  }
  Request sent_request_ = Request::None;
  std::uint64_t sent_us_ = 0;
  std::uint32_t sent_command_ = 0;
  std::uint16_t sent_component_ = 0;
  rclcpp::Publisher<Command>::SharedPtr command_;
  rclcpp::Subscription<Ack>::SharedPtr ack_;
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
      const bool exiting = exit_requested.load(std::memory_order_relaxed);
      if (exiting && operator_connected_)
      {
        gate_->stop("process_shutdown", t);
      }
      if (operator_connected_ && status_->get_publisher_count() > 1)
      {
        gate_->stop("status_conflict", t);
      }
#if defined(AUV2_PHYSICAL_OUTPUT) || defined(AUV2_TEST_OUTPUT)
      // 唯一输出端。发现同名发布者时停止争用，任何新输入都不能自动恢复。
      const bool conflict = count_publishers(offboard_->get_topic_name()) > 1 ||
                            count_publishers(motors_->get_topic_name()) > 1 ||
                            count_publishers(command_->get_topic_name()) > 1 ||
                            ack_->get_publisher_count() > 1;
      if (operator_connected_ && conflict)
      {
        gate_->stop("duplicate_output", t);
      }
#endif
#if defined(AUV2_PHYSICAL_OUTPUT) || defined(AUV2_TEST_OUTPUT)
      // 防止只连上心跳而电机通道未匹配时进入 Offboard。丢失任一路均撤销会话。
      // 订阅端先发现发布者时，反向的匹配仍可能没完成。用执行侧本拍的实读值
      // 回报建链情况，以便开测前核对。它不等于飞控收到指令或推进器已动作。
      readers_matched = offboard_->get_subscription_count() && motors_->get_subscription_count() &&
                        command_->get_subscription_count() && ack_->get_publisher_count() == 1;
      if (gate_->streaming() && !readers_matched)
      {
        gate_->stop("missing_output_reader", t);
      }
      decision = gate_->tick(t);
      // 重名发布者会撤销心跳和非零权限。若本程序刚在输出，也要发送停止尾帧。
      publish(decision);
#else
      decision = gate_->tick(t);
      if (decision.terminal && decision.motors)
      {
        gate_->noteNeutralPublished(); // 干跑只模拟门控计数，published_kind 始终为 none。
      }
#endif
      shutdown_complete_ = exiting && !gate_->draining();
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
  bool operator_connected_ = false;
  bool shutdown_complete_ = false; // 只由单线程 ROS 执行器读写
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
  try
  {
    rclcpp::init(argc, argv, rclcpp::InitOptions{}, rclcpp::SignalHandlerOptions::None);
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
    // 普通退出还要处理上锁回执和飞控状态，最多约两秒。强杀、失电或硬件断链
    // 无法依靠此处送出停止命令，必须另外验证飞控失联保护。
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(2100);
    while (rclcpp::ok() && !node->shutdownComplete() && std::chrono::steady_clock::now() < deadline)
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
  catch (const std::invalid_argument &e)
  {
    std::cerr << "AUV2 配置错误，停止等待人工核验 " << e.what() << '\n';
    rclcpp::shutdown();
    return 78;
  }
  catch (const rclcpp::exceptions::RCLInvalidROSArgsError &e)
  {
    std::cerr << "AUV2 无法解析 ROS 参数 " << e.what() << '\n';
    return 78;
  }
  catch (const std::exception &e)
  {
    std::cerr << "开环节点启动或运行失败 " << e.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
}
