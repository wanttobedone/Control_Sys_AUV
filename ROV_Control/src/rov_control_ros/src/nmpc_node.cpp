#include "rov_control_ros/nmpc_node.h"
#include "rov_control_core/planning/workspace_bounds.h"
#include <algorithm>
#include <sstream>

namespace rov_control_ros
{
using namespace rov_control_core;
namespace
{
geometry_msgs::msg::Pose pose(const AuvCtrlStateVector &x)
{
  geometry_msgs::msg::Pose p;
  p.position.x = x[0];
  p.position.y = x[1];
  p.position.z = x[2];
  p.orientation.w = x[3];
  p.orientation.x = x[4];
  p.orientation.y = x[5];
  p.orientation.z = x[6];
  return p;
}
template <class Derived> std::string vectorText(const Eigen::MatrixBase<Derived> &value)
{
  std::ostringstream out;
  out << value.transpose();
  return out.str();
}
} // namespace

NmpcNode::NmpcNode(const rclcpp::NodeOptions &options, std::optional<SolverOperations> injected)
    : Node("nmpc", options)
{
  config_ = loadNmpcConfig(*this);
  if (!get_parameter("use_sim_time").as_bool())
    throw std::invalid_argument("当前NMPC入口仅用于Hippo仿真，需要use_sim_time=true");
  const auto model = HippoDynamics::create(config_.model, config_.quaternion);
  if (!model.ok())
    throw std::invalid_argument(model.status().message);
  model_ = model.value();
  if (injected)
    worker_ = std::make_unique<NmpcWorker>(std::move(*injected));
  else
  {
    const auto controller = NonlinearMpc::create(*model_, config_.control);
    if (!controller.ok())
      throw std::invalid_argument(controller.status().message);
    worker_ = std::make_unique<NmpcWorker>(NmpcWorker::operationsFor(controller.value()));
  }
  allocator_.setMaxCommand(config_.control.max_command);
  adapter_ = std::make_unique<StateAdapter>(config_.world_frame, config_.body_frame);
  using std::placeholders::_1;
  using std::placeholders::_2;
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "odometry", rclcpp::SensorDataQoS().keep_last(1), std::bind(&NmpcNode::onOdometry, this, _1));
  goal_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      "goal", rclcpp::QoS(1), std::bind(&NmpcNode::onGoal, this, _1));
  if (!config_.shadow)
    motors_pub_ =
        create_publisher<ustrov_control_msgs::msg::ActuatorControls>("thruster_command", 1);
  diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/diagnostics", 10);
  reference_pub_ =
      create_publisher<nav_msgs::msg::Path>("~/planned_path", rclcpp::QoS(1).transient_local());
  actual_pub_ = create_publisher<nav_msgs::msg::Path>("~/actual_path", 1);
  prediction_pub_ = create_publisher<nav_msgs::msg::Path>("~/predicted_path", 1);
  reference_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("~/reference_pose", 1);
  home_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
  stop_service_ = create_service<Trigger>("~/stop", std::bind(&NmpcNode::onStop, this, _1, _2));
  reset_service_ =
      create_service<Trigger>("~/reset_fault", std::bind(&NmpcNode::onReset, this, _1, _2));
  parameters_ = add_on_set_parameters_callback(
      [](const std::vector<rclcpp::Parameter> &)
      {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = false;
        result.reason = "NMPC配置启动固定，停止并重启后生效";
        return result;
      });
  timer_ = create_wall_timer(std::chrono::milliseconds(5), std::bind(&NmpcNode::onTimer, this));
  RCLCPP_INFO(get_logger(),
              "NMPC已初始化 shadow=%d JIT=%d N=%d dt=%.3fs 计算预算=%.1fms，等待home和goal",
              config_.shadow, config_.control.jit_functions, config_.control.horizon,
              config_.control.integration.sample_period_s, config_.execution.compute_budget_ms);
}

void NmpcNode::onOdometry(nav_msgs::msg::Odometry::ConstSharedPtr message)
{
  // 只有适配成功才刷新接收时间。坏帧不能靠“持续收到消息”维持控制许可。
  if (shutdown_ || fault_)
    return;
  const auto state = adapter_->convert(*message);
  if (!state.ok())
  {
    reason_ = "拒收状态: " + state.status().message;
    return;
  }
  state_ = state.value();
  received_ = Steady::now();
  if (!home_)
  {
    const auto home = HomeFrame::fromState(*state_);
    if (!home.ok())
    {
      reason_ = home.status().message;
      return;
    }
    home_ = home.value();
    publishHome();
  }
}
void NmpcNode::publishHome()
{
  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp = now();
  tf.header.frame_id = config_.world_frame;
  tf.child_frame_id = config_.home_frame;
  tf.transform.translation.x = home_->origin_W.x();
  tf.transform.translation.y = home_->origin_W.y();
  tf.transform.translation.z = home_->origin_W.z();
  const Eigen::Quaterniond q = home_->q_WH;
  tf.transform.rotation.w = q.w();
  tf.transform.rotation.x = q.x();
  tf.transform.rotation.y = q.y();
  tf.transform.rotation.z = q.z();
  home_tf_->sendTransform(tf);
}
NmpcNode::Status NmpcNode::checkGraph() const
{
  const auto count = get_publishers_info_by_topic("thruster_command").size();
  if (count > (motors_pub_ ? 1U : 0U))
    return {ErrorCode::INVALID_ARGUMENT,
            "thruster_command存在其他命令源；影子零输入假设/独占发布条件不成立"};
  return {};
}
NmpcNode::Status NmpcNode::checkState(const rclcpp::Time &ros, Steady::time_point wall) const
{
  if (!state_ || !home_ || !received_ || !clock_seen_)
    return {ErrorCode::INVALID_ARGUMENT, "等待有效反馈、home及前进的仿真时钟"};
  const double age = static_cast<double>(ros.nanoseconds() - state_->stamp_ns) * 1e-9;
  const double gap = std::chrono::duration<double>(wall - *received_).count();
  const double clock_gap = std::chrono::duration<double>(wall - clock_advanced_).count();
  if (age < 0 || age > config_.execution.max_state_age_s ||
      gap > config_.execution.max_receive_gap_s || clock_gap > config_.execution.max_receive_gap_s)
    return {ErrorCode::INVALID_ARGUMENT, "反馈/时钟时效 age[s]=" + std::to_string(age) +
                                             " receive_gap[s]=" + std::to_string(gap) +
                                             " clock_gap[s]=" + std::to_string(clock_gap)};
  if (!contains(config_.bounds, state_->p_W) || state_->p_W.z() >= config_.stop_origin_z_W_m)
    return {ErrorCode::OUTSIDE_WORKSPACE, "实际反馈离开活动盒或到达停试高度"};
  const double tilt =
      std::acos(std::clamp((state_->q_WB * Eigen::Vector3d::UnitZ()).z(), -1.0, 1.0));
  if (state_->v_W.norm() > config_.max_speed_mps || tilt > config_.max_tilt_rad ||
      state_->omega_B.norm() > config_.max_angular_speed_radps)
    return {ErrorCode::INVALID_LIMITS, "实际速度/倾角/角速度超过运行门槛"};
  return {};
}
void NmpcNode::onGoal(geometry_msgs::msg::PointStamped::ConstSharedPtr message)
{
  // 先在局部变量完成坐标/路径/轨迹检查，成功后才改变任务和输出权。
  // home固定，只转换目标；轨迹起点采用此刻反馈，不把任务重新拉回启动原点。
  if (shutdown_ || fault_ || zero_until_)
  {
    reason_ = "目标拒绝：先完成停止/故障复位";
    return;
  }
  const auto valid = checkState(now(), Steady::now());
  const auto graph = checkGraph();
  if (!valid.ok() || !graph.ok())
  {
    reason_ = !valid.ok() ? valid.message : graph.message;
    return;
  }
  const Eigen::Vector3d local(message->point.x, message->point.y, message->point.z);
  if (message->header.frame_id != config_.home_frame || !local.allFinite() ||
      std::abs(local.z()) > 1e-9)
  {
    reason_ = "目标拒绝：需要home坐标的有限水平目标，z=0";
    return;
  }
  Eigen::Vector3d goal = home_->toWorld(local);
  goal.z() = state_->p_W.z();
  if (active_)
  {
    if ((goal.head<2>() - goal_W_.head<2>()).norm() > 1e-9)
      reason_ = "运行中换目标需先stop，原任务继续";
    return;
  }
  if (!worker_->idle())
  {
    reason_ = "目标拒绝：等待后台旧任务结束";
    return;
  }
  PlanRequest request;
  request.p_start_W = state_->p_W;
  request.p_goal_W = goal;
  request.bounds = config_.bounds;
  if (config_.reference_mode == "fixed_s")
  {
    // A 批样条从静止并沿弦起步；复用前进任务的实际艇速/姿态检查。
    request.forward_start = ForwardStartConstraint{state_->q_WB, state_->v_W,
        config_.s_curve_start_speed_mps, config_.max_tilt_rad, config_.s_curve_start_heading_rad};
  }
  const auto line = LinePathPlanner::plan(request);
  if (!line.ok())
  {
    reason_ = line.status().message;
    return;
  }
  if (config_.reference_mode == "fixed_s")
  {
    const auto curve = SplineReference::create(line.value(), config_.bounds, config_.motion,
                                              config_.s_curve_offset_ratio, config_.max_angular_speed_radps);
    if (!curve.ok())
    {
      reason_ = curve.status().message;
      return;
    }
    trajectory_ = std::make_unique<SplineReference>(curve.value());
  }
  else
  {
    const auto &d = line.value().direction();
    const Eigen::Quaterniond heading(Eigen::AngleAxisd(std::atan2(d.y(), d.x()), Eigen::Vector3d::UnitZ()));
    const auto straight = QuinticTrajectory::create(line.value(), config_.motion, heading);
    if (!straight.ok())
    {
      reason_ = straight.status().message;
      return;
    }
    trajectory_ = std::make_unique<QuinticTrajectory>(straight.value());
  }
  goal_W_ = goal;
  ++task_;
  cycle_ = 0;
  active_ = arming_ = true;
  owned_ = !config_.shadow;
  pending_.reset();
  candidate_.reset();
  last_reply_.reset();
  history_.clear();
  actual_path_.poses.clear();
  last_publish_ns_.reset();
  zero_start_ns_ = now().nanoseconds();
  if (owned_)
  {
    sendMotors({});
    recordInput(zero_start_ns_, {}, "任务开始已发布零输入估计");
  }
  else
    recordInput(state_->stamp_ns, {}, "影子模式零输入假设，未发布");
  worker_->reset(task_, {}, config_.shadow ? "影子零输入假设" : "已发布零输入估计");
  reason_ = "等待零命令之后的新反馈，准备第一份计划";
  publishDiagnostics();
}
bool NmpcNode::makeJob(std::int64_t apply)
{
  // 计时从准备快照之前开始。state_保存原反馈，job.cycle.state保存未来执行初态，
  // 两者分开保留；后台不会再读ROS缓存。参考和优化起点必须指向同一apply时刻。
  NmpcJob job;
  job.submitted = Steady::now();
  const auto packed = packState(*state_, config_.quaternion);
  if (!packed.ok())
  {
    stopOutput(packed.status().message, true);
    return false;
  }
  const auto estimate = predictAtApplyTime(*model_, packed.value(), state_->stamp_ns, history_,
                                           apply, config_.execution.max_prediction_s,
                                           config_.control.integration.sample_period_s /
                                               config_.control.integration.substeps);
  if (!estimate.ok())
  {
    stopOutput(estimate.status().message, true);
    return false;
  }
  job.cycle.task = task_;
  job.cycle.cycle = cycle_;
  job.cycle.time_s = static_cast<double>(apply - task_start_ns_) * 1e-9;
  job.cycle.state = estimate.value().state;
  job.cycle.reference.resize(config_.control.horizon + 1);
  const auto reference =
      trajectory_->sampleHorizon(job.cycle.time_s, config_.control.integration.sample_period_s,
                                 job.cycle.reference.size(), job.cycle.reference);
  if (!reference.ok())
  {
    stopOutput(reference.message, true);
    return false;
  }
  job.feedback = packed.value();
  job.state_stamp_ns = state_->stamp_ns;
  job.apply_stamp_ns = apply;
  job.shadow = config_.shadow;
  pending_ = job;
  if (!worker_->submit(std::move(job)))
  {
    stopOutput("后台忙或任务代号不匹配，未排队旧反馈", true);
    return false;
  }
  return true;
}
void NmpcNode::acceptResult(NmpcReply reply)
{
  // 数学成功后仍需分配和实际计时。这里只接收候选，尚不发送、不更新已执行历史。
  if (!active_ || !pending_ || reply.job.cycle.task != task_ || reply.job.cycle.cycle != cycle_)
    return;
  compute_ms_ =
      std::chrono::duration<double, std::milli>(reply.finished - reply.job.submitted).count();
  last_reply_ = reply;
  if (config_.shadow)
  {
    ++shadow_results_;
    reason_ = reply.result.status.ok() ? "影子求解成功；未发布、未提交执行历史"
                                       : reply.result.status.message;
    // 影子候选也显示请求和分配结果，但estimated_applied只从发布历史读取，
    // 不能因为这里算出了非零推力，就把它记成被控体已收到的输入。
    requested_ = {};
    allocation_ = {};
    bool valid = reply.result.status.ok() && reply.result.request.has_value();
    if (valid)
    {
      requested_ = *reply.result.request;
      const auto allocation = allocator_.allocate(requested_.force_x_N, requested_.torque_B_Nm);
      valid = allocation.ok();
      if (valid)
        allocation_ = allocation.value();
      else
        reason_ = allocation.status().message;
    }
    compute_ms_ =
        std::chrono::duration<double, std::milli>(Steady::now() - reply.job.submitted).count();
    if (!valid || compute_ms_ >= config_.execution.compute_budget_ms)
      ++rejected_;
    pending_.reset();
    ++cycle_;
    return;
  }
  if (!reply.result.status.ok() || !reply.result.request)
  {
    stopOutput(reply.result.status.message, true);
    return;
  }
  const auto &request = *reply.result.request;
  const auto allocation = allocator_.allocate(request.force_x_N, request.torque_B_Nm);
  if (!allocation.ok())
  {
    stopOutput(allocation.status().message, true);
    return;
  }
  allocation_ = allocation.value();
  requested_ = request;
  compute_ms_ =
      std::chrono::duration<double, std::milli>(Steady::now() - reply.job.submitted).count();
  if (compute_ms_ >= config_.execution.compute_budget_ms)
  {
    stopOutput("计算/复核/分配超期[ms]=" + std::to_string(compute_ms_), true);
    return;
  }
  candidate_ = std::move(reply);
}
void NmpcNode::publishCommand()
{
  // 最后一层验收在ROS线程完成。先对齐两套状态，再检查代号、延时、偏差和分配，
  // 最后才publish → recordInput → acknowledge。任何前置失败都不能留下执行回执。
  const auto stamp = now().nanoseconds();
  const auto packed = packState(*state_, config_.quaternion);
  if (!packed.ok())
  {
    stopOutput(packed.status().message, true);
    return;
  }
  const double max_step =
      config_.control.integration.sample_period_s / config_.control.integration.substeps;
  const auto observed = predictAtApplyTime(*model_, packed.value(), state_->stamp_ns, history_,
                                           stamp, config_.execution.max_prediction_s, max_step);
  // 允许的微小调度迟到期间仍为旧输入，候选初态也推进到同一实际检查时刻。
  const auto planned =
      predictAtApplyTime(*model_, candidate_->job.cycle.state, candidate_->job.apply_stamp_ns,
                         history_, stamp, config_.execution.max_prediction_s, max_step);
  if (!observed.ok() || !planned.ok())
  {
    stopOutput(!observed.ok() ? observed.status().message : planned.status().message, true);
    return;
  }
  SubmissionContext context;
  context.task = task_;
  context.cycle = cycle_;
  context.result_task = candidate_->job.cycle.task;
  context.result_cycle = candidate_->job.cycle.cycle;
  context.apply_stamp_ns = candidate_->job.apply_stamp_ns;
  context.check_stamp_ns = stamp;
  context.compute_ms = compute_ms_;
  context.planned = planned.value().state;
  context.observed = observed.value().state;
  context.allocation = allocation_;
  context.force_limit_N = HippoAllocator::forceFromThrottle(config_.control.max_command);
  context.force_tolerance_N = config_.control.force_tolerance_N;
  submission_ = checkSubmission(context, config_.execution);
  if (!submission_.status.ok())
  {
    stopOutput(submission_.status.message, true);
    return;
  }
  // 检查函数运行也耗时，因此发送前再读一次ROS时刻，禁止检查过程中跨过有效窗口。
  const auto publication = now().nanoseconds();
  if (publication < stamp || static_cast<double>(publication - context.apply_stamp_ns) * 1e-9 >
                                 config_.execution.max_publish_lateness_s)
  {
    stopOutput("发布前时钟跳变或越过允许提交窗口", true);
    return;
  }
  sendMotors(allocation_.throttle);
  const auto input = controlFromVector(allocation_.achieved);
  recordInput(publication, input, "ROS已发布，分配后施加估计；无推进器接收回执");
  if (!worker_->acknowledge({task_, cycle_, publication, input, history_.back().source}))
  {
    stopOutput("后台拒绝发布回执", true);
    return;
  }
  if (last_publish_ns_)
    last_publish_interval_s_ = static_cast<double>(publication - *last_publish_ns_) * 1e-9;
  last_publish_ns_ = publication;
  ++published_;
  const auto next =
      context.apply_stamp_ns +
      static_cast<std::int64_t>(std::llround(config_.control.integration.sample_period_s * 1e9));
  ++cycle_;
  candidate_.reset();
  pending_.reset();
  reason_ = "已发布第一步，准备下一执行边界";
  makeJob(next);
}
void NmpcNode::recordInput(std::int64_t stamp, const ControlInput &input, const std::string &source)
{
  if (!history_.empty() && stamp < history_.back().stamp_ns)
    return; // 倒退由onTimer锁存，不造反向历史。
  if (!history_.empty() && stamp == history_.back().stamp_ns)
    history_.back() = {stamp, input, source};
  else
    history_.push_back({stamp, input, source});
  while (history_.size() > 2 && history_[1].stamp_ns < stamp - 500000000)
    history_.pop_front();
}
void NmpcNode::sendMotors(const std::array<double, 8> &throttle)
{
  if (!motors_pub_ || !owned_)
    return;
  ustrov_control_msgs::msg::ActuatorControls message;
  message.header.stamp = now();
  message.header.frame_id = config_.body_frame;
  for (std::size_t i = 0; i < throttle.size(); ++i)
  {
    if (!std::isfinite(throttle[i]) || std::abs(throttle[i]) > 1)
      throw std::runtime_error("NMPC输出含非有限或越界油门");
    message.control[i] = throttle[i];
  }
  motors_pub_->publish(message);
}
void NmpcNode::stopOutput(const std::string &reason, bool fault)
{
  if (!fault_)
    reason_ = reason; // 保留首个故障，避免停止补发覆盖真正原因。
  if (fault && !fault_)
    ++rejected_;
  fault_ = fault_ || fault;
  active_ = arming_ = false;
  candidate_.reset();
  pending_.reset();
  trajectory_.reset();
  ++task_;
  worker_->reset(task_, {}, "停止，后续需要新任务");
  allocation_ = {};
  requested_ = {};
  if (owned_)
  {
    sendMotors({});
    recordInput(now().nanoseconds(), {}, "停止已发布零输入估计");
    if (!zero_until_)
      zero_until_ = Steady::now() + std::chrono::milliseconds(500);
  }
  publishDiagnostics();
}
void NmpcNode::onStop(Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
{
  stopOutput("用户停止，旧计划作废", false);
  response->success = true;
  response->message = reason_;
}
void NmpcNode::onReset(Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
{
  if (owned_ || active_ || zero_until_ || shutdown_ || !worker_->idle())
  {
    response->message = "先stop并等待归零及后台旧任务结束";
    return;
  }
  fault_ = false;
  state_.reset();
  received_.reset();
  adapter_->reset();
  history_.clear();
  clock_seen_ = false;
  last_ros_ns_ = 0;
  clock_advanced_ = Steady::now();
  reason_ = "故障已复位，home保留；等待新反馈和新目标";
  response->success = true;
  response->message = reason_;
}
void NmpcNode::prepareShutdown()
{
  shutdown_ = true;
  stopOutput("正常退出，有限补发零命令", false);
}
void NmpcNode::onTimer()
{
  // 墙钟5ms检查回调保证暂停时仍可归零；50ms边界用ROS仿真时间判定。
  // arming等待初始零命令之后的新反馈，正常阶段每次发布后只生成下一份任务。
  const auto wall = Steady::now();
  const auto ros = now();
  const auto stamp = ros.nanoseconds();
  if (last_ros_ns_ && stamp < last_ros_ns_ && !fault_)
    stopOutput("ROS时间倒退，旧任务作废", true);
  if (stamp > last_ros_ns_)
  {
    clock_seen_ = true;
    clock_advanced_ = wall;
  }
  last_ros_ns_ = stamp;
  if (active_ && !fault_ && !shutdown_)
  {
    const auto state = checkState(ros, wall);
    const auto graph = checkGraph();
    if (!state.ok() || !graph.ok())
      stopOutput(!state.ok() ? state.message : graph.message, true);
    else
    {
      if (auto reply = worker_->takeResult())
        acceptResult(std::move(*reply));
      const auto period_ns = static_cast<std::int64_t>(
          std::llround(config_.control.integration.sample_period_s * 1e9));
      if (active_ && arming_ && (config_.shadow || state_->stamp_ns >= zero_start_ns_))
      {
        arming_ = false;
        task_start_ns_ = stamp + period_ns;
        makeJob(task_start_ns_);
      }
      else if (active_ && config_.shadow && !pending_)
      {
        makeJob(stamp + period_ns);
      }
      else if (active_ && !config_.shadow && pending_)
      {
        if (!candidate_ &&
            std::chrono::duration<double, std::milli>(wall - pending_->submitted).count() >=
                config_.execution.compute_budget_ms)
          stopOutput("截止前没有有效求解结果，归零；迟到结果作废", true);
        else if (stamp >= pending_->apply_stamp_ns)
        {
          if (candidate_)
            publishCommand();
          else
            stopOutput("到执行边界仍无有效候选", true);
        }
      }
    }
  }
  if (zero_until_)
  {
    if (wall < *zero_until_)
      sendMotors({});
    else
    {
      zero_until_.reset();
      owned_ = false;
    }
  }
  if (wall >= next_display_)
  {
    publishDisplay();
    publishDiagnostics();
    next_display_ = wall + std::chrono::milliseconds(100);
  }
}
void NmpcNode::publishDisplay()
{
  const auto stamp = now();
  nav_msgs::msg::Path planned;
  planned.header.stamp = stamp;
  planned.header.frame_id = config_.world_frame;
  if (trajectory_)
  {
    for (int i = 0; i <= 100; ++i)
    {
      const auto ref = trajectory_->sample(trajectory_->duration() * i / 100.0);
      if (!ref.ok())
        continue;
      RobotState point;
      point.p_W = ref.value().p_W;
      point.q_WB = ref.value().q_WB_des;
      const auto x = packState(point, config_.quaternion);
      geometry_msgs::msg::PoseStamped p;
      p.header = planned.header;
      p.pose = pose(x.value());
      planned.poses.push_back(p);
    }
    const auto ref =
        trajectory_->sample(std::max(0.0, (stamp.nanoseconds() - task_start_ns_) * 1e-9));
    if (ref.ok())
    {
      RobotState point;
      point.p_W = ref.value().p_W;
      point.q_WB = ref.value().q_WB_des;
      geometry_msgs::msg::PoseStamped p;
      p.header = planned.header;
      p.pose = pose(packState(point).value());
      reference_pose_pub_->publish(p);
    }
  }
  reference_pub_->publish(planned);
  if (state_)
  {
    const auto x = packState(*state_, config_.quaternion);
    if (x.ok())
    {
      geometry_msgs::msg::PoseStamped p;
      p.header = planned.header;
      p.header.stamp = rclcpp::Time(state_->stamp_ns);
      p.pose = pose(x.value());
      actual_path_.poses.push_back(p);
      if (actual_path_.poses.size() > 2000)
        actual_path_.poses.erase(actual_path_.poses.begin());
    }
  }
  actual_path_.header = planned.header;
  actual_pub_->publish(actual_path_);
  nav_msgs::msg::Path prediction;
  prediction.header = planned.header;
  if (active_ && last_reply_ && last_reply_->result.status.ok())
  {
    const auto &values = last_reply_->result.solver.decision;
    if (values.size() == static_cast<std::size_t>(17 * config_.control.horizon + 13))
      for (int i = 0; i <= config_.control.horizon; ++i)
      {
        geometry_msgs::msg::PoseStamped p;
        p.header = planned.header;
        p.header.stamp = rclcpp::Time(
            last_reply_->job.apply_stamp_ns +
            static_cast<std::int64_t>(i * config_.control.integration.sample_period_s * 1e9));
        p.pose = pose(Eigen::Map<const AuvCtrlStateVector>(values.data() + 17 * i));
        prediction.poses.push_back(p);
      }
  }
  prediction_pub_->publish(prediction);
}
void NmpcNode::publishDiagnostics()
{
  diagnostic_msgs::msg::DiagnosticArray message;
  message.header.stamp = now();
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "nmpc";
  status.hardware_id = "Hippo simulation";
  status.level = fault_ ? status.ERROR : status.OK;
  status.message = reason_;
  auto add = [&](const std::string &key, const std::string &value)
  {
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = key;
    kv.value = value;
    status.values.push_back(kv);
  };
  const std::string phase =
      fault_ ? "FAULT"
             : (zero_until_
                    ? "STOPPING"
                    : (active_ ? (config_.shadow ? "SHADOW" : (arming_ ? "ARMING" : "RUNNING"))
                               : (checkState(now(), Steady::now()).ok() ? "READY" : "WAITING")));
  add("state", phase);
  add("reference_mode", config_.reference_mode);
  if (trajectory_)
    add("reference_duration_s", std::to_string(trajectory_->duration()));
  add("task", std::to_string(task_));
  add("cycle", std::to_string(cycle_));
  add("compute_ms", std::to_string(compute_ms_));
  add("compute_budget_ms", std::to_string(config_.execution.compute_budget_ms));
  add("published_steps", std::to_string(published_));
  add("rejected_or_late", std::to_string(rejected_));
  add("shadow_results", std::to_string(shadow_results_));
  add("publish_interval_s", std::to_string(last_publish_interval_s_));
  add("request_Fx_Mxyz", vectorText(wrenchVector(requested_)));
  add("candidate_allocated_Fx_Mxyz", vectorText(allocation_.achieved));
  const ControlInput applied = history_.empty() ? ControlInput{} : history_.back().input;
  add("estimated_applied_Fx_Mxyz", vectorText(wrenchVector(applied)));
  add("thruster_force_N", vectorText(allocation_.forces_N));
  add("allocation_scale", std::to_string(allocation_.scale));
  add("execution_position_error_m", std::to_string(submission_.position_error_m));
  add("publication_lateness_s", std::to_string(submission_.lateness_s));
  if (state_)
  {
    add("feedback_stamp_ns", std::to_string(state_->stamp_ns));
    add("feedback_p_W_m", vectorText(state_->p_W));
    add("feedback_age_s", std::to_string((now().nanoseconds() - state_->stamp_ns) * 1e-9));
  }
  if (last_reply_)
  {
    add("solve_status", last_reply_->result.solver.status);
    add("iterations", std::to_string(last_reply_->result.solver.iterations));
    add("plan_apply_stamp_ns", std::to_string(last_reply_->job.apply_stamp_ns));
    add("estimated_start_p_W_m", vectorText(last_reply_->job.cycle.state.head<3>()));
    add("next_predicted_p_W_m", vectorText(last_reply_->result.first_prediction.head<3>()));
    add("input_history_source", last_reply_->result.previous_source);
  }
  message.status.push_back(status);
  diagnostics_pub_->publish(message);
}
} // namespace rov_control_ros
