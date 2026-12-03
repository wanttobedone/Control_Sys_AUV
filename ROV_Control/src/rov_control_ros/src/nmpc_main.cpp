/** 正常退出先由ROS线程归零，再等后台结束；信号函数只置标志。 */
#include "rov_control_ros/nmpc_node.h"
#include <csignal>
#include <iostream>
namespace
{
volatile std::sig_atomic_t exit_requested = 0;
void onSignal(int)
{
  exit_requested = 1;
}
} // namespace
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
  int status = 0;
  try
  {
    auto node = std::make_shared<rov_control_ros::NmpcNode>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok() && !exit_requested)
    {
      try
      {
        executor.spin_some();
      }
      catch (const std::exception &e)
      {
        std::cerr << e.what() << '\n';
        status = 1;
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (rclcpp::ok())
    {
      node->prepareShutdown();
      const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(650);
      while (rclcpp::ok() && std::chrono::steady_clock::now() < until)
      {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }
  }
  catch (const std::exception &e)
  {
    std::cerr << "NMPC节点退出: " << e.what() << '\n';
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
