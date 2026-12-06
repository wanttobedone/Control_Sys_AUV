/**
 * 离线数值闭环：同一时刻的反馈和参考 → IPOPT → 物理复核 → 分配
 * → 独立被控体推进 → 提交已施加输入。终端直接显示一周期和整次验收表。
 */
#include "rov_control_core/io/model_yaml.h"
#include "rov_control_core/nmpc/execution_timing.h"
#include "rov_control_core/nmpc/nonlinear_mpc.h"
#include "rov_control_core/planning/quintic_trajectory.h"
#include "rov_control_core/planning/workspace_bounds.h"
#include <algorithm>
#include <filesystem>
#include <iomanip>
#include <iostream>
#ifdef __linux__
#include <sys/resource.h>
#endif

namespace
{
using namespace rov_control_core;
constexpr double radians = 0.017453292519943295;

struct Scenario
{
  NmpcConfig control;
  HippoModelParams model;
  QuaternionSettings quaternion;
  PlanRequest path;
  MotionLimits limits;
  Eigen::Vector3d rpy;
  double damping_factor, hold_s, window_s, max_error_m, max_speed_mps, max_angle_deg;
  bool deadline;
  bool scheduled = false;
  double compute_budget_ms = 45;
  double stop_origin_z_W_m;
  int trace_cycle;
};

template <class T> T checked(const Result<T> &result)
{
  if (!result.ok())
  {
    throw std::runtime_error(result.status().message);
  }
  return result.value();
}

void requireOk(const Status &status)
{
  if (!status.ok())
  {
    throw std::runtime_error(status.message);
  }
}

Scenario loadScenario(const std::filesystem::path &path)
{
  const auto y = YAML::LoadFile(path.string());
  const auto base =
      YAML::LoadFile((path.parent_path() / y["model_file"].as<std::string>()).string());
  Scenario s;
  s.model = readModelParams(base["model"]);
  s.quaternion.min_norm = readScalar(base["quaternion"]["min_norm"], "min_norm");
  s.quaternion.norm_tolerance = readScalar(base["quaternion"]["norm_tolerance"], "norm_tolerance");
  auto number = [&](const char *key) { return readScalar(y[key], key); };
  auto vector4 = [&](const char *key)
  {
    const auto values = y[key];
    if (!values.IsSequence() || values.size() != 4)
    {
      throw std::invalid_argument(std::string(key) + " 需要4项");
    }
    Eigen::Vector4d out;
    for (int i = 0; i < 4; ++i)
    {
      out[i] = readScalar(values[i], key);
    }
    return out;
  };
  s.control.horizon = y["horizon"].as<int>();
  s.control.integration = {number("sample_period_s"), readCount(y["substeps"], "substeps")};
  s.control.tracking_scale = vector4("tracking_scale");
  s.control.tracking_weight = vector4("tracking_weight");
  s.control.input_scale = vector4("input_scale");
  s.control.change_scale = vector4("change_scale");
  s.control.input_weight = vector4("input_weight");
  s.control.change_weight = vector4("change_weight");
  s.control.defect_tolerance = vector4("defect_tolerance");
  s.control.terminal_weight = number("terminal_weight");
  s.control.solver_tolerance = number("solver_tolerance");
  s.control.force_tolerance_N = number("force_tolerance_N");
  s.control.max_iterations = y["max_iterations"].as<int>();
  s.control.cpu_budget_s = number("cpu_budget_s");
  s.control.expand_functions = y["expand_functions"] ? y["expand_functions"].as<bool>() : false;
  s.control.jit_functions = y["jit_functions"] ? y["jit_functions"].as<bool>() : false;
  s.control.jit_working_directory =
      y["jit_working_directory"] ? y["jit_working_directory"].as<std::string>() : "";
  s.control.max_command = number("max_thruster_command");
  s.model.gravity_mps2 = number("gravity_mps2");
  s.damping_factor = number("plant_surge_damping_factor");
  s.deadline = y["enforce_deadline"].as<bool>();
  s.scheduled = y["scheduled_execution"] ? y["scheduled_execution"].as<bool>() : false;
  s.compute_budget_ms = y["compute_budget_ms"] ? number("compute_budget_ms") : 45;
  if (s.compute_budget_ms <= 0 ||
      s.compute_budget_ms >= 1000 * s.control.integration.sample_period_s)
    throw std::invalid_argument("compute_budget_ms需为小于一个周期的正数");
  s.stop_origin_z_W_m = number("stop_origin_z_W_m");
  s.path.p_start_W = readVector3(y["initial_p_W_m"], "initial_p_W_m");
  s.path.p_goal_W =
      s.path.p_start_W + readVector3(y["goal_displacement_W_m"], "goal_displacement_W_m");
  s.path.bounds.min_W = readVector3(y["min_W_m"], "min_W_m");
  s.path.bounds.max_W = readVector3(y["max_W_m"], "max_W_m");
  s.rpy = readVector3(y["initial_rpy_deg"], "initial_rpy_deg") * radians;
  s.limits.min_duration_s = number("move_s");
  s.limits.v_max_mps = number("v_max_mps");
  s.limits.a_max_mps2 = number("a_max_mps2");
  s.hold_s = number("hold_s");
  s.window_s = number("accept_window_s");
  s.max_error_m = number("accept_xy_m");
  s.max_speed_mps = number("accept_speed_mps");
  s.max_angle_deg = number("accept_angle_deg");
  s.trace_cycle = y["trace_cycle"].as<int>();
  if (s.hold_s <= 0 || s.window_s <= 0 || s.window_s > s.hold_s || s.damping_factor <= 0 ||
      std::min({s.max_error_m, s.max_speed_mps, s.max_angle_deg}) <= 0)
  {
    throw std::invalid_argument("保持/验收时窗、阻尼倍率及验收阈值必须有效");
  }
  requireOk(validateConfig(s.control));
  return s;
}

struct RunStats
{
  std::vector<double> total_ms, solve_ms, preparation_ms, check_allocation_ms;
  double max_xy_m = 0, max_speed_mps = 0, max_roll_deg = 0, max_pitch_deg = 0, max_yaw_deg = 0;
  double peak_force_N = 0, min_margin_m = std::numeric_limits<double>::infinity(),
         max_defect_ratio = 0;
  int late = 0;
};

bool printSummary(const Scenario &s, RunStats &stats)
{
  // 按 nearest-rank 取百分位，独立于仿真时间，样本包含首次冷启动周期。
  auto times = [](std::vector<double> values)
  {
    std::sort(values.begin(), values.end());
    for (double probability : {0.5, 0.95, 1.0})
    {
      std::cout << " "
                << values[static_cast<std::size_t>(std::ceil(probability * values.size())) - 1];
    }
  };
  const auto over_budget =
      std::count_if(stats.total_ms.begin(), stats.total_ms.end(),
                    [&](double value) { return value >= s.compute_budget_ms; });
  std::cout << "计算预算[ms] " << s.compute_budget_ms << " 达到或超过预算 " << over_budget << "/"
            << stats.total_ms.size() << "\n";
#ifdef __linux__
  rusage self{}, children{};
  if (getrusage(RUSAGE_SELF, &self) == 0)
    std::cout << "进程峰值RSS[KiB] " << self.ru_maxrss << "\n";
  // gcc属于初始化子进程，单列其峰值，不能把它当成控制器的持续内存。
  if (getrusage(RUSAGE_CHILDREN, &children) == 0)
    std::cout << "初始化子进程峰值RSS[KiB] " << children.ru_maxrss << "\n";
#endif
  std::cout << "完成周期 " << stats.total_ms.size() << "，超期 " << stats.late
            << "\n耗时[ms]    p50       p95       max\nIPOPT ";
  times(stats.solve_ms);
  std::cout << "\n准备 ";
  times(stats.preparation_ms);
  std::cout << "\n复核与分配 ";
  times(stats.check_allocation_ms);
  std::cout << "\n整个周期 ";
  times(stats.total_ms);
  std::cout << "\n末窗最大值 xy[m] speed[m/s] |roll,pitch,yaw误差|[deg]\n"
            << stats.max_xy_m << " " << stats.max_speed_mps << " " << stats.max_roll_deg << " "
            << stats.max_pitch_deg << " " << stats.max_yaw_deg << "\n整窗最大单桨需求[N] "
            << stats.peak_force_N << " 最小浸没余量[m] " << stats.min_margin_m
            << " 最坏状态缺陷/容差 " << stats.max_defect_ratio << "\n";
  return stats.max_xy_m <= s.max_error_m && stats.max_speed_mps <= s.max_speed_mps &&
         std::max({stats.max_roll_deg, stats.max_pitch_deg, stats.max_yaw_deg}) <= s.max_angle_deg;
}

bool runScenario(const Scenario &s, bool trace_all)
{
  const auto initialization_start = CycleClock::now();
  const auto model = checked(HippoDynamics::create(s.model, s.quaternion));
  auto plant_params = s.model;
  plant_params.linear_damping_Ns_per_m.x() *= s.damping_factor;
  const auto plant = checked(Rk4Predictor::create(
      checked(HippoDynamics::create(plant_params, s.quaternion)), s.control.integration));
  auto controller = checked(NonlinearMpc::create(model, s.control));
  const HippoAllocator allocator(s.control.max_command);
  const auto line = checked(LinePathPlanner::plan(s.path));
  const auto displacement = s.path.p_goal_W - s.path.p_start_W;
  const double yaw = std::atan2(displacement.y(), displacement.x());
  const Eigen::Quaterniond target(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
  const auto trajectory = checked(QuinticTrajectory::create(line, s.limits, target));
  const double dt = s.control.integration.sample_period_s;
  const double finish = trajectory.duration() + s.hold_s;
  const double intervals = finish / dt;
  if (!std::isfinite(intervals) || intervals < 1 || intervals > std::numeric_limits<int>::max() ||
      std::abs(intervals - std::round(intervals)) > 1e-7)
  {
    throw std::invalid_argument("试验时长须为采样周期的整数倍");
  }
  RobotState initial;
  initial.p_W = s.path.p_start_W;
  initial.q_WB = Eigen::AngleAxisd(s.rpy.z(), Eigen::Vector3d::UnitZ()) *
                 Eigen::AngleAxisd(s.rpy.y(), Eigen::Vector3d::UnitY()) *
                 Eigen::AngleAxisd(s.rpy.x(), Eigen::Vector3d::UnitX());
  CycleInput cycle;
  cycle.state = checked(packState(initial, s.quaternion));
  cycle.reference.resize(s.control.horizon + 1);
  requireOk(controller.reset(cycle.task, {}, "仿真启动零输入"));
  std::cout
      << "初始化[ms] "
      << std::chrono::duration<double, std::milli>(CycleClock::now() - initialization_start).count()
      << " 表达式展开 " << s.control.expand_functions << " 编译求值 " << s.control.jit_functions
      << std::endl;
  RunStats stats;
  auto inside = [&](const AuvCtrlStateVector &x)
  { return contains(s.path.bounds, x.head<3>()) && x[2] < s.stop_origin_z_W_m; };
  std::cout << std::setprecision(10) << "仿真时长[s] " << finish << " 采样[s] " << dt << " 预测段 "
            << s.control.horizon << " 子步 " << s.control.integration.substeps << " IPOPT tol "
            << s.control.solver_tolerance << " max_iter " << s.control.max_iterations
            << " CPU预算[s] " << s.control.cpu_budget_s << " 缺陷容差 "
            << s.control.defect_tolerance.transpose() << " 桨力容差[N] "
            << s.control.force_tolerance_N << " 提交截止检查 " << s.deadline << std::endl;
  const int count = static_cast<int>(std::llround(intervals));
  for (int k = 0; k < count; ++k)
  {
    cycle.cycle = k;
    cycle.time_s = k * dt;
    const auto start = CycleClock::now();
    auto elapsed = [&]()
    { return std::chrono::duration<double, std::milli>(CycleClock::now() - start).count(); };
    try
    {
      if (!inside(cycle.state))
      {
        throw std::runtime_error("反馈原点越出试验范围");
      }
      requireOk(
          trajectory.sampleHorizon(cycle.time_s, dt, cycle.reference.size(), cycle.reference));
      const double reference_ms = elapsed();
      const auto result = controller.compute(cycle);
      requireOk(result.status);
      const auto request = *result.request;
      const auto allocation = checked(allocator.allocate(request.force_x_N, request.torque_B_Nm));
      const double force_limit = HippoAllocator::forceFromThrottle(s.control.max_command);
      if ((1 - allocation.scale) * force_limit > allocation.scale * s.control.force_tolerance_N ||
          allocation.forces_N.cwiseAbs().maxCoeff() > force_limit + s.control.force_tolerance_N)
      {
        throw std::runtime_error("分配对已验收请求产生了超容差缩放");
      }
      const double total = elapsed();
      requireOk(checkDeadline(total, s.deadline, 1000 * dt));
      const auto used = controlFromVector(allocation.achieved);
      const auto feedback = checked(plant.step(cycle.state, used)).state;
      requireOk(controller.commitApplied(cycle.task, k, used, "数值被控体使用分配后输入"));
      if (!inside(feedback))
      {
        throw std::runtime_error("执行后反馈原点越出试验范围");
      }
      stats.total_ms.push_back(total);
      stats.solve_ms.push_back(result.solver.solve_ms);
      const double preparation = reference_ms + result.preparation_ms;
      stats.preparation_ms.push_back(preparation);
      stats.check_allocation_ms.push_back(total - preparation - result.solver.solve_ms);
      if (total >= 1000 * dt)
      {
        ++stats.late;
      }
      stats.peak_force_N = std::max(stats.peak_force_N, result.check.max_force_N);
      stats.min_margin_m = std::min(stats.min_margin_m, result.check.min_margin_m);
      stats.max_defect_ratio = std::max(stats.max_defect_ratio, result.check.worst_defect_ratio);
      const double next_time = (k + 1) * dt;
      if (next_time >= finish - s.window_s - 1e-10)
      {
        const Eigen::Quaterniond q(feedback[3], feedback[4], feedback[5], feedback[6]);
        const Eigen::Matrix3d rotation = q.toRotationMatrix();
        const Eigen::Vector3d velocity = rotation * feedback.segment<3>(7);
        const double roll = std::atan2(rotation(2, 1), rotation(2, 2));
        const double pitch = std::asin(std::clamp(-rotation(2, 0), -1.0, 1.0));
        const double yaw_error =
            std::remainder(std::atan2(rotation(1, 0), rotation(0, 0)) - yaw, 2 * std::acos(-1.0));
        stats.max_xy_m =
            std::max(stats.max_xy_m, (feedback.head<2>() - s.path.p_goal_W.head<2>()).norm());
        stats.max_speed_mps = std::max(stats.max_speed_mps, velocity.head<2>().norm());
        stats.max_roll_deg = std::max(stats.max_roll_deg, std::abs(roll) / radians);
        stats.max_pitch_deg = std::max(stats.max_pitch_deg, std::abs(pitch) / radians);
        stats.max_yaw_deg = std::max(stats.max_yaw_deg, std::abs(yaw_error) / radians);
      }
      if (k == 0 || k == s.trace_cycle || trace_all)
      {
        std::cout << "周期 " << k << " t[s] " << cycle.time_s << " 移位 " << result.shifted
                  << " 反馈p_W " << cycle.state.head<3>().transpose() << " 当前参考XY "
                  << cycle.reference.front().p_W.head<2>().transpose() << " 窗末参考XY "
                  << cycle.reference.back().p_W.head<2>().transpose() << "\n上一施加 "
                  << wrenchVector(result.previous_applied).transpose() << " 来源 "
                  << result.previous_source << " 请求 " << wrenchVector(request).transpose()
                  << " 四桨[N] " << allocation.forces_N.transpose() << " 施加 "
                  << allocation.achieved.transpose() << "\n下一预测p_W "
                  << result.first_prediction.head<3>().transpose() << " 下一反馈p_W "
                  << feedback.head<3>().transpose() << " IPOPT " << result.solver.status << " 迭代 "
                  << result.solver.iterations << " 耗时[ms] " << result.solver.solve_ms
                  << " 周期[ms] " << total << std::endl;
        for (const auto &timing : result.solver.evaluations)
        {
          std::cout << "  求值 " << timing.name << " 次数 ";
          if (timing.calls)
            std::cout << *timing.calls;
          else
            std::cout << "缺失";
          std::cout << " wall[ms] ";
          if (timing.wall_ms)
            std::cout << *timing.wall_ms;
          else
            std::cout << "缺失";
          std::cout << '\n';
        }
      }
      if (trace_all)
      {
        // 三行按同一顺序显示 p_W[m] / q_WB[wxyz] / v_B[m/s] / omega_B[rad/s]。
        std::cout << "本步反馈 x[k] " << cycle.state.transpose() << "\n模型预测 x[1|k] "
                  << result.first_prediction.transpose() << "\n下步反馈 x[k+1] "
                  << feedback.transpose() << "\n油门(四桨) ";
        for (int j = 0; j < 4; ++j)
        {
          std::cout << allocation.throttle[j] << " ";
        }
        std::cout << "分配比例 " << allocation.scale << " 目标值 " << result.solver.objective;
        if (result.solver.primal_residual)
        {
          std::cout << " 原始残差 " << *result.solver.primal_residual;
        }
        if (result.solver.dual_residual)
        {
          std::cout << " 对偶残差 " << *result.solver.dual_residual;
        }
        std::cout << " 最坏缺陷/容差 " << result.check.worst_defect_ratio << "\n";
      }
      cycle.state = feedback;
    }
    catch (const std::exception &e)
    {
      std::cerr << "停试周期 " << k << " 任务时刻[s] " << cycle.time_s << " 原因 " << e.what()
                << std::endl;
      return false;
    }
  }
  std::cout << "最终反馈p_W[m] " << cycle.state.head<3>().transpose() << "\n";
  return printSummary(s, stats);
}
// 与原离线模式分开：第k份计划在下个边界才发布，等待的一个周期确实使用旧输入。
// 这里显式推进事件时间；deadline=false只用于验证该时序的数学闭环，不宣称实时率。
bool runScheduledScenario(const Scenario &s, bool trace_all)
{
  const auto initialization_start = CycleClock::now();
  const auto model = checked(HippoDynamics::create(s.model, s.quaternion));
  auto plant_params = s.model;
  plant_params.linear_damping_Ns_per_m.x() *= s.damping_factor;
  const auto plant_model = checked(HippoDynamics::create(plant_params, s.quaternion));
  const auto plant = checked(Rk4Predictor::create(plant_model, s.control.integration));
  auto controller = checked(NonlinearMpc::create(model, s.control));
  const HippoAllocator allocator(s.control.max_command);
  const auto delta = s.path.p_goal_W - s.path.p_start_W;
  const double yaw = std::atan2(delta.y(), delta.x());
  const auto trajectory = checked(QuinticTrajectory::create(
      checked(LinePathPlanner::plan(s.path)), s.limits,
      Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()))));
  RobotState initial;
  initial.p_W = s.path.p_start_W;
  initial.q_WB = Eigen::AngleAxisd(s.rpy.z(), Eigen::Vector3d::UnitZ()) *
                 Eigen::AngleAxisd(s.rpy.y(), Eigen::Vector3d::UnitY()) *
                 Eigen::AngleAxisd(s.rpy.x(), Eigen::Vector3d::UnitX());
  auto feedback = checked(packState(initial, s.quaternion));
  ControlInput held;
  requireOk(controller.reset(1, held, "时序模式开始时零输入"));
  std::cout
      << "初始化[ms] "
      << std::chrono::duration<double, std::milli>(CycleClock::now() - initialization_start).count()
      << " 编译求值 " << s.control.jit_functions << "\n";
  const double dt = s.control.integration.sample_period_s;
  const auto period_ns = static_cast<std::int64_t>(std::llround(dt * 1e9));
  const double finish = trajectory.duration() + s.hold_s;
  const double intervals = finish / dt;
  if (!std::isfinite(intervals) || intervals < 1 || intervals > std::numeric_limits<int>::max() ||
      std::abs(intervals - std::round(intervals)) > 1e-7)
    throw std::invalid_argument("时序模式试验长度须为周期的整数倍");
  const int count = static_cast<int>(std::llround(intervals));
  std::deque<AppliedInputSample> history{{0, held, "初始零输入"}};
  std::optional<AuvCtrlStateVector> previous_prediction;
  RunStats stats;
  auto record_feedback = [&](double task_time)
  {
    if (!contains(s.path.bounds, feedback.head<3>()) || feedback[2] >= s.stop_origin_z_W_m)
      throw std::runtime_error("时序模式反馈越出活动盒/高度");
    if (task_time < finish - s.window_s - 1e-10)
      return;
    const Eigen::Quaterniond q(feedback[3], feedback[4], feedback[5], feedback[6]);
    const Eigen::Matrix3d R = q.toRotationMatrix();
    const Eigen::Vector3d velocity = R * feedback.segment<3>(7);
    stats.max_xy_m =
        std::max(stats.max_xy_m, (feedback.head<2>() - s.path.p_goal_W.head<2>()).norm());
    stats.max_speed_mps = std::max(stats.max_speed_mps, velocity.head<2>().norm());
    stats.max_roll_deg =
        std::max(stats.max_roll_deg, std::abs(std::atan2(R(2, 1), R(2, 2))) / radians);
    stats.max_pitch_deg = std::max(stats.max_pitch_deg,
                                   std::abs(std::asin(std::clamp(-R(2, 0), -1.0, 1.0))) / radians);
    stats.max_yaw_deg =
        std::max(stats.max_yaw_deg,
                 std::abs(std::remainder(std::atan2(R(1, 0), R(0, 0)) - yaw, 2 * std::acos(-1.0))) /
                     radians);
  };
  std::cout << std::setprecision(10) << "一周期提前规划；首个发布时刻[s] " << dt
            << "，参考任务时间从该时刻起算，计算预算[ms] " << s.compute_budget_ms << " 截止检查 "
            << s.deadline << std::endl;
  for (int k = 0; k < count; ++k)
  {
    const auto start = CycleClock::now();
    const auto source_stamp = static_cast<std::int64_t>(k) * period_ns;
    const auto apply_stamp = source_stamp + period_ns;
    CycleInput cycle;
    cycle.task = 1;
    cycle.cycle = k;
    cycle.time_s = k * dt;
    const auto estimate =
        checked(predictAtApplyTime(model, feedback, source_stamp, history, apply_stamp, dt + 1e-9,
                                   dt / s.control.integration.substeps));
    cycle.state = estimate.state;
    cycle.reference.resize(s.control.horizon + 1);
    requireOk(trajectory.sampleHorizon(cycle.time_s, dt, cycle.reference.size(), cycle.reference));
    const double before =
        std::chrono::duration<double, std::milli>(CycleClock::now() - start).count();
    const auto result = controller.compute(cycle);
    requireOk(result.status);
    const auto request = *result.request;
    const auto allocation = checked(allocator.allocate(request.force_x_N, request.torque_B_Nm));
    const double total =
        std::chrono::duration<double, std::milli>(CycleClock::now() - start).count();
    if (s.deadline && total >= s.compute_budget_ms)
    {
      // 在逻辑截止时刻停止；后台返回并不意味着这段时间物体没有运动。
      const auto until_deadline = checked(Rk4Predictor::create(
          plant_model, {s.compute_budget_ms * 0.001, s.control.integration.substeps}));
      feedback = checked(until_deadline.step(feedback, held)).state;
      std::cout << "截止拒绝周期 " << k << " 实测计算[ms] " << total << " 截止时刻[s] "
                << k * dt + s.compute_budget_ms * 0.001 << " 旧输入推进后的p_W "
                << feedback.head<3>().transpose() << "；本候选执行次数0，后续输入归零\n";
      return false;
    }
    const auto source_feedback = feedback;
    feedback = checked(plant.step(feedback, held)).state;
    // 在同一边界对比计划起点/新反馈，并校核分配。这不把混合单位状态范数当误差门槛。
    SubmissionContext context;
    context.task = context.result_task = 1;
    context.cycle = context.result_cycle = k;
    context.apply_stamp_ns = context.check_stamp_ns = apply_stamp;
    context.planned = estimate.state;
    context.observed = feedback;
    context.allocation = allocation;
    context.force_limit_N = HippoAllocator::forceFromThrottle(s.control.max_command);
    context.force_tolerance_N = s.control.force_tolerance_N;
    ExecutionLimits limits;
    limits.compute_budget_ms = s.compute_budget_ms;
    // 离线关闭截止时仍保留实测total统计；仅跳过本项时序验收，其他检查仍走同一函数。
    context.compute_ms = s.deadline ? total : 0;
    requireOk(checkSubmission(context, limits).status);
    held = controlFromVector(allocation.achieved);
    history.push_back({apply_stamp, held, "边界已提交的分配估计，下一保持段使用"});
    while (history.size() > 3)
      history.pop_front();
    requireOk(controller.commitApplied(cycle.task, cycle.cycle, held, history.back().source));
    stats.total_ms.push_back(total);
    stats.solve_ms.push_back(result.solver.solve_ms);
    stats.preparation_ms.push_back(before + result.preparation_ms);
    stats.check_allocation_ms.push_back(total - before - result.preparation_ms -
                                        result.solver.solve_ms);
    if (total >= s.compute_budget_ms)
      ++stats.late;
    stats.peak_force_N = std::max(stats.peak_force_N, result.check.max_force_N);
    stats.min_margin_m = std::min(stats.min_margin_m, result.check.min_margin_m);
    stats.max_defect_ratio = std::max(stats.max_defect_ratio, result.check.worst_defect_ratio);
    record_feedback(k * dt);
    if (k == 0 || k == s.trace_cycle || trace_all)
    {
      std::cout << "时序周期 " << k << " 源时刻[s] " << source_stamp * 1e-9 << " 执行时刻[s] "
                << apply_stamp * 1e-9 << " 参考相对时间[s] " << cycle.time_s << "\n源反馈p_W "
                << source_feedback.head<3>().transpose() << " 执行起点估计 "
                << estimate.state.head<3>().transpose() << " 执行时刻反馈 "
                << feedback.head<3>().transpose() << "\n上一保持输入 "
                << wrenchVector(result.previous_applied).transpose() << " 新发布估计 "
                << allocation.achieved.transpose() << " 计算[ms] " << total << '\n';
      if (previous_prediction)
        std::cout << "上一计划对本时刻的预测p_W " << previous_prediction->head<3>().transpose()
                  << '\n';
    }
    previous_prediction = result.first_prediction;
  }
  // 最后一次发布的输入还要保持一个周期；这才是任务15s终点的实际数值反馈。
  feedback = checked(plant.step(feedback, held)).state;
  record_feedback(finish);
  std::cout << "最终绝对时间[s] " << finish + dt << " 任务时间[s] " << finish << " 最终反馈p_W "
            << feedback.head<3>().transpose() << '\n';
  return printSummary(s, stats);
}
} // namespace

int main(int argc, char **argv)
{
  if ((argc != 3 && argc != 4) || std::string(argv[1]) != "--config" ||
      (argc == 4 && std::string(argv[3]) != "--trace"))
  {
    std::cerr << "用法: hippo_nmpc_demo --config 闭环.yaml [--trace]\n";
    return 2;
  }
  try
  {
    const auto scenario = loadScenario(argv[2]);
    const bool passed = scenario.scheduled ? runScheduledScenario(scenario, argc == 4)
                                           : runScenario(scenario, argc == 4);
    std::cout << (passed ? "数值验收通过" : "数值验收未通过") << std::endl;
    return passed ? 0 : 1;
  }
  catch (const std::exception &e)
  {
    std::cerr << "初始化失败: " << e.what() << '\n';
    return 2;
  }
}
