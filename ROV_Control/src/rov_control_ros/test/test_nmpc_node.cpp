/**
 * 执行链正式测试。C++伪求解器只用于确定性延迟/失败注入，ROS假桥只收消息。
 * 非零命令接收不等于动力学闭环成功；真实IPOPT和Gazebo的结果另行记录。
 */
#include "rov_control_ros/nmpc_node.h"
#include <atomic>
#include <gtest/gtest.h>
#include <map>
#include <rosgraph_msgs/msg/clock.hpp>

using namespace rov_control_core;
using namespace rov_control_ros;
namespace
{
struct FakeSolver
{
  std::atomic<int> calls{0}, commits{0};
  std::atomic<std::size_t> reference_count{0};
  std::atomic<bool> entered{false}, invalid{false}, failed{false};
  int delay_ms = 1;
  ControlInput previous;
  SolverOperations operations()
  {
    return {[this](const CycleInput &cycle)
            {
              entered = true;
              reference_count = cycle.reference.size();
              ++calls;
              std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
              CycleResult r;
              if (failed)
              {
                r.status = {ErrorCode::INVALID_ARGUMENT, "TEST_ONLY_SOLVER_FAILURE"};
                return r;
              }
              r.request = ControlInput{invalid ? std::numeric_limits<double>::quiet_NaN() : 0.05,
                                       Eigen::Vector3d::Zero()};
              r.previous_applied = previous;
              r.previous_source = "TEST_ONLY_FAKE";
              r.first_prediction = cycle.state;
              r.solver.status = "TEST_ONLY_FAKE";
              return r;
            },
            [this](std::uint64_t, const ControlInput &input, const std::string &)
            {
              previous = input;
              return Status{};
            },
            [this](std::uint64_t, std::uint64_t, const ControlInput &input, const std::string &)
            {
              previous = input;
              ++commits;
              return Status{};
            }};
  }
};
} // namespace

TEST(NmpcWorkerTest, CanceledResultNeverReappears)
{
  FakeSolver fake;
  fake.delay_ms = 60;
  NmpcWorker worker(fake.operations());
  worker.reset(1, {}, "测试零输入");
  NmpcJob job;
  job.cycle.task = 1;
  ASSERT_TRUE(worker.submit(job));
  const auto end = CycleClock::now() + std::chrono::seconds(1);
  while (!fake.entered && CycleClock::now() < end)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  ASSERT_TRUE(fake.entered);
  worker.reset(2, {}, "停止，使任务1失效");
  std::this_thread::sleep_for(std::chrono::milliseconds(90));
  EXPECT_FALSE(worker.takeResult());
  EXPECT_EQ(fake.commits, 0);
  EXPECT_FALSE(worker.acknowledge({1, 0, 0, {}, "旧回执"}));
}

class NmpcInterface : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok())
    {
      int argc = 0;
      rclcpp::init(argc, nullptr);
    }
  }
  void start(bool shadow, int delay_ms = 1, const std::string &referenceMode = "line")
  {
    static int number = 0;
    name_ = "nmpc_test_" + std::to_string(++number);
    fake_.delay_ms = delay_ms;
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=/" + name_});
    options.parameter_overrides({{"use_sim_time", true},
                                 {"model_file", NMPC_MODEL_FILE},
                                 {"shadow_mode", shadow},
                                 {"reference_mode", referenceMode},
                                 {"horizon", referenceMode == "fixed_s" ? 15 : 2},
                                 {"body_frame", name_ + "/base_link"},
                                 {"home_frame", name_ + "/home"}});
    node_ = std::make_shared<NmpcNode>(options, fake_.operations());
    bridge_ = std::make_shared<rclcpp::Node>("test_bridge", "/" + name_);
    clock_ = bridge_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
    odom_ = bridge_->create_publisher<nav_msgs::msg::Odometry>("odometry", rclcpp::SensorDataQoS());
    goal_ = bridge_->create_publisher<geometry_msgs::msg::PointStamped>("goal", 1);
    motors_ = bridge_->create_subscription<ustrov_control_msgs::msg::ActuatorControls>(
        "thruster_command", 100,
        [this](ustrov_control_msgs::msg::ActuatorControls::ConstSharedPtr message)
        {
          ++messages_;
          bool nonzero = false;
          for (double value : message->control)
            nonzero = nonzero || std::abs(value) > 1e-12;
          if (nonzero)
            ++nonzero_;
          else
            last_zero_ = CycleClock::now();
        });
    diagnostics_ = bridge_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "nmpc/diagnostics", 10,
        [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message)
        {
          for (const auto &status : message->status)
          {
            reason_ = status.message;
            for (const auto &item : status.values)
              values_[item.key] = item.value;
          }
        });
    stop_ = bridge_->create_client<std_srvs::srv::Trigger>("nmpc/stop");
    reset_ = bridge_->create_client<std_srvs::srv::Trigger>("nmpc/reset_fault");
    executor_.add_node(node_);
    executor_.add_node(bridge_);
    for (int i = 0; i < 200 && values_["state"] != "READY"; ++i)
      advance(0.01);
    ASSERT_EQ(values_["state"], "READY") << reason_;
  }
  void advance(double seconds)
  {
    const auto until = CycleClock::now() + std::chrono::duration<double>(seconds);
    while (CycleClock::now() < until)
    {
      const auto wall = CycleClock::now();
      if (feed_ && wall >= next_)
      {
        next_ = wall + std::chrono::milliseconds(2);
        stamp_ += 2000000;
        rosgraph_msgs::msg::Clock clock;
        clock.clock = rclcpp::Time(stamp_);
        clock_->publish(clock);
        // /clock和Odometry走不同DDS通道；先等被测节点看到本次时钟，
        // 再送同源时间的反馈，避免夹具偶发制造“来自未来2ms的状态”。
        // 运行节点仍严格拒绝未来状态，测试不通过放宽时效门槛来掩盖问题。
        const auto clock_deadline = CycleClock::now() + std::chrono::milliseconds(20);
        while (node_->now().nanoseconds() != stamp_ && CycleClock::now() < clock_deadline)
        {
          executor_.spin_some();
          std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
        nav_msgs::msg::Odometry odom;
        odom.header.stamp = clock.clock;
        odom.header.frame_id = "map";
        odom.child_frame_id = name_ + "/base_link";
        odom.pose.pose.position.x = 2;
        odom.pose.pose.position.y = 2;
        odom.pose.pose.position.z = -0.5;
        odom.pose.pose.orientation.w = 1;
        odom_->publish(odom);
      }
      executor_.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  void goal(double lateral = 0.15)
  {
    geometry_msgs::msg::PointStamped g;
    g.header.frame_id = name_ + "/home";
    g.point.x = 0.4;
    g.point.y = lateral;
    goal_->publish(g);
  }
  void TearDown() override
  {
    if (node_)
    {
      node_->prepareShutdown();
      advance(0.03);
      executor_.remove_node(node_);
      executor_.remove_node(bridge_);
      node_.reset();
      bridge_.reset();
    }
  }
  FakeSolver fake_;
  std::string name_, reason_;
  std::map<std::string, std::string> values_;
  std::shared_ptr<NmpcNode> node_;
  rclcpp::Node::SharedPtr bridge_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr goal_;
  rclcpp::Subscription<ustrov_control_msgs::msg::ActuatorControls>::SharedPtr motors_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stop_, reset_;
  CycleClock::time_point next_{}, last_zero_{};
  std::int64_t stamp_ = 1000000000;
  bool feed_ = true;
  int messages_ = 0, nonzero_ = 0;
};

TEST_F(NmpcInterface, PublishesAndCommitsOnlyAcceptedSteps)
{
  start(false);
  goal();
  advance(0.3);
  ASSERT_GT(nonzero_, 0) << reason_;
  EXPECT_GT(fake_.commits, 0);
  EXPECT_LE(fake_.commits, nonzero_);
  EXPECT_EQ(values_["state"], "RUNNING") << reason_;
}

TEST_F(NmpcInterface, FixedSplineReachesWorkerAndDisplay)
{
  start(true, 1, "fixed_s");
  double left = 0.0, right = 0.0;
  auto planned = bridge_->create_subscription<nav_msgs::msg::Path>(
      "nmpc/planned_path", 1, [&](nav_msgs::msg::Path::ConstSharedPtr path)
      {
        for (const auto &point : path->poses)
        {
          const double y = point.pose.position.y - 2.0;
          left = std::max(left, y);
          right = std::min(right, y);
        }
      });
  goal();  // 航向夹角超出 0.20 rad，活动任务尚未建立。
  advance(0.15);
  EXPECT_EQ(fake_.calls, 0);
  goal(0.0);  // 沿实际艇首，允许生成一段静止起步的 S 弯。
  advance(0.4);
  EXPECT_GT(fake_.calls, 0) << reason_;
  EXPECT_EQ(fake_.reference_count, 16u);
  EXPECT_EQ(values_["reference_mode"], "fixed_s");
  EXPECT_GT(left, 0.01);
  EXPECT_LT(right, -0.01);
  EXPECT_EQ(messages_, 0);
}
TEST_F(NmpcInterface, LateResultExecutesZeroTimes)
{
  start(false, 104);
  goal();
  advance(0.3);
  EXPECT_EQ(values_["state"], "FAULT") << reason_;
  EXPECT_EQ(nonzero_, 0);
  EXPECT_EQ(fake_.commits, 0);
  EXPECT_GT(messages_, 0);
}
TEST_F(NmpcInterface, StopRespondsWhileSolverIsStillRunning)
{
  start(false, 180);
  goal();
  for (int i = 0; i < 25 && !fake_.entered; ++i)
    advance(0.002);
  ASSERT_TRUE(fake_.entered);
  const auto requested = CycleClock::now();
  auto future = stop_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  advance(0.04);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(0)), std::future_status::ready);
  EXPECT_TRUE(future.get()->success);
  EXPECT_GT(last_zero_, requested);
  advance(0.22);
  EXPECT_EQ(nonzero_, 0);
  EXPECT_EQ(fake_.commits, 0);
}
TEST_F(NmpcInterface, ShadowModeHasNoMotorPublisherOrExecutionHistory)
{
  start(true);
  goal();
  advance(0.2);
  EXPECT_EQ(node_->get_publishers_info_by_topic("thruster_command").size(), 0U);
  EXPECT_GT(fake_.calls, 0);
  EXPECT_EQ(fake_.commits, 0);
  EXPECT_EQ(messages_, 0);
  EXPECT_EQ(values_["state"], "SHADOW") << reason_;
  // 非零候选只用于显示；发布历史继续保持明确的零输入假设。
  EXPECT_GT(std::stod(values_["request_Fx_Mxyz"]), 0.0);
  EXPECT_EQ(std::stod(values_["estimated_applied_Fx_Mxyz"]), 0.0);
}
TEST_F(NmpcInterface, SolverFailureCannotReachActuators)
{
  start(false);
  fake_.failed = true;
  goal();
  advance(0.2);
  EXPECT_EQ(values_["state"], "FAULT") << reason_;
  EXPECT_EQ(nonzero_, 0);
  EXPECT_EQ(fake_.commits, 0);
  EXPECT_EQ(reason_, "TEST_ONLY_SOLVER_FAILURE");
}
TEST_F(NmpcInterface, BackwardClockInvalidatesTask)
{
  start(false);
  goal();
  advance(0.15);
  ASSERT_GT(nonzero_, 0) << reason_;
  stamp_ -= 500000000;
  advance(0.05);
  const int before = nonzero_;
  advance(0.15);
  EXPECT_EQ(values_["state"], "FAULT") << reason_;
  EXPECT_EQ(nonzero_, before);
  EXPECT_NE(reason_.find("时间倒退"), std::string::npos);
}
TEST_F(NmpcInterface, RejectsNonfiniteRequestBeforePublishing)
{
  start(false);
  fake_.invalid = true;
  goal();
  advance(0.2);
  EXPECT_EQ(values_["state"], "FAULT") << reason_;
  EXPECT_EQ(nonzero_, 0);
  EXPECT_EQ(fake_.commits, 0);
}
TEST_F(NmpcInterface, FeedbackLossStopsAndResetDoesNotRestart)
{
  start(false);
  goal();
  advance(0.2);
  ASSERT_GT(nonzero_, 0) << reason_;
  feed_ = false;
  advance(0.8);
  EXPECT_EQ(values_["state"], "FAULT") << reason_;
  const int before = nonzero_;
  auto future = reset_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  advance(0.04);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(0)), std::future_status::ready);
  EXPECT_TRUE(future.get()->success);
  feed_ = true;
  advance(0.15);
  EXPECT_EQ(values_["state"], "READY") << reason_;
  EXPECT_EQ(nonzero_, before);
}
TEST_F(NmpcInterface, AnotherCommandPublisherPreventsStarting)
{
  start(false);
  auto other =
      bridge_->create_publisher<ustrov_control_msgs::msg::ActuatorControls>("thruster_command", 1);
  advance(0.1);
  goal();
  advance(0.1);
  EXPECT_EQ(nonzero_, 0);
  EXPECT_EQ(fake_.calls, 0);
}
