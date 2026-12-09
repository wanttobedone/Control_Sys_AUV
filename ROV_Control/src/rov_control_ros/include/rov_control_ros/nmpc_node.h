/**
 * 第3批ROS接线：Odometry → 执行初态预测 → 后台NMPC → 提交检查 → 四桨命令。
 * 只有ROS线程拥有发布权；所有常规回调串行，求解器只由NmpcWorker线程使用。
 * 首版只接Hippo仿真。shadow_mode=true不创建电机publisher，零输入仅为影子预测假设。
 */
#pragma once
#include "rov_control_core/nmpc/execution_timing.h"
#include "rov_control_core/planning/quintic_trajectory.h"
#include "rov_control_core/planning/spline_reference.h"
#include "rov_control_core/tracking/planar_tracker.h"
#include "rov_control_ros/nmpc_worker.h"
#include "rov_control_ros/state_adapter.h"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <ustrov_control_msgs/msg/actuator_controls.hpp>

namespace rov_control_ros
{
struct NmpcRuntimeConfig
{
  rov_control_core::HippoModelParams model;
  rov_control_core::QuaternionSettings quaternion;
  rov_control_core::NmpcConfig control;
  rov_control_core::ExecutionLimits execution;
  rov_control_core::MotionLimits motion;
  rov_control_core::WorkspaceBounds bounds;
  std::string world_frame, body_frame, home_frame;
  bool shadow = true;
  std::string reference_mode = "line";
  double s_curve_offset_ratio = 0.14;
  double s_curve_start_speed_mps = 0.03, s_curve_start_heading_rad = 0.20;
  double stop_origin_z_W_m = -0.15;
  double max_speed_mps = 1, max_tilt_rad = 0.4, max_angular_speed_radps = 2;
};
// 启动时读取并统一校验参数；运行期间不读文件、不重建模型。
NmpcRuntimeConfig loadNmpcConfig(rclcpp::Node &node);
rov_control_core::Status validateRuntimeConfig(const NmpcRuntimeConfig &config);

class NmpcNode : public rclcpp::Node
{
public:
  explicit NmpcNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions(),
                    std::optional<SolverOperations> test_operations = std::nullopt);
  void prepareShutdown();

private:
  using Status = rov_control_core::Status;
  using Steady = rov_control_core::CycleClock;
  using Trigger = std_srvs::srv::Trigger;
  void onOdometry(nav_msgs::msg::Odometry::ConstSharedPtr message);
  void onGoal(geometry_msgs::msg::PointStamped::ConstSharedPtr message);
  void onTimer();
  // 快照一经入信箱不再改变。失败不填补历史，不把旧状态改成新时间戳。
  bool makeJob(std::int64_t apply_stamp_ns);
  void acceptResult(NmpcReply reply);
  // 真正发送前再检查任务和时间；发送完成后才记录输入估计、给后台回执。
  void publishCommand();
  void sendMotors(const std::array<double, 8> &throttle);
  void recordInput(std::int64_t stamp_ns, const rov_control_core::ControlInput &input,
                   const std::string &source);
  void stopOutput(const std::string &reason, bool fault);
  void onStop(Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response);
  void onReset(Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response);
  Status checkState(const rclcpp::Time &ros, Steady::time_point wall) const;
  Status checkGraph() const;
  void publishHome();
  void publishDisplay();
  void publishDiagnostics();

  NmpcRuntimeConfig config_;
  std::optional<rov_control_core::HippoDynamics> model_;
  std::unique_ptr<NmpcWorker> worker_;
  std::unique_ptr<StateAdapter> adapter_;
  rov_control_core::HippoAllocator allocator_;
  std::optional<rov_control_core::RobotState> state_;
  std::optional<rov_control_core::HomeFrame> home_;
  std::unique_ptr<rov_control_core::TimedReference> trajectory_;
  std::deque<rov_control_core::AppliedInputSample> history_;
  std::optional<NmpcJob> pending_;
  std::optional<NmpcReply> candidate_, last_reply_;
  rov_control_core::AllocationOutput allocation_;
  rov_control_core::ControlInput requested_;
  rov_control_core::SubmissionCheck submission_;
  Eigen::Vector3d goal_W_ = Eigen::Vector3d::Zero();
  std::uint64_t task_ = 0, cycle_ = 0, published_ = 0, rejected_ = 0, shadow_results_ = 0;
  std::int64_t task_start_ns_ = 0, zero_start_ns_ = 0, last_ros_ns_ = 0;
  bool clock_seen_ = false, active_ = false, arming_ = false, fault_ = false;
  bool owned_ = false, shutdown_ = false;
  double compute_ms_ = 0, last_publish_interval_s_ = 0;
  std::optional<std::int64_t> last_publish_ns_;
  std::optional<Steady::time_point> received_, zero_until_;
  Steady::time_point clock_advanced_ = Steady::now(), next_display_ = Steady::now();
  std::string reason_ = "等待有效反馈";
  nav_msgs::msg::Path actual_path_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr goal_sub_;
  rclcpp::Publisher<ustrov_control_msgs::msg::ActuatorControls>::SharedPtr motors_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr reference_pub_, actual_pub_, prediction_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr reference_pose_pub_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> home_tf_;
  rclcpp::Service<Trigger>::SharedPtr stop_service_, reset_service_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameters_;
};
} // namespace rov_control_ros
