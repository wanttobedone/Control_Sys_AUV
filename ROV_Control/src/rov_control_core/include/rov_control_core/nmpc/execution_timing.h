/**
 * 执行时间对齐与提交检查。只有普通C++数值/时间戳，没有ROS、线程或求解器资源。
 * 调用链：ROS反馈+发布历史 → predictAtApplyTime → NMPC；发布边界 → checkSubmission。
 * 时间戳同属调用方规定的ROS源时钟域[ns]；compute_ms单独来自steady_clock。
 */
#pragma once
#include "rov_control_core/prediction/rk4_predictor.h"
#include "rov_control_core/tracking/hippo_allocator.h"
#include <deque>

namespace rov_control_core
{
struct AppliedInputSample
{
  std::int64_t stamp_ns = 0;
  ControlInput input; // 分配后Fx[N]、三轴机体系力矩[N·m]的施加估计。
  std::string source;
};

struct ExecutionLimits
{
  double compute_budget_ms = 45;
  double max_publish_lateness_s = 0.005;
  double max_prediction_s = 0.070;
  double max_state_age_s = 0.020;
  double max_receive_gap_s = 0.250;
  double max_position_error_m = 0.010;
  double max_attitude_error_rad = 0.05235987755982989;
  double max_velocity_error_mps = 0.020;
  double max_angular_error_radps = 0.10;
};

// history必须覆盖反馈源时刻，所有条目按实际发布时间严格递增；相同输入可持续保持。
// 每一段保持该条目的输入，积分最大子步max_step_s不超过原RK4设置。
Result<PredictionStep>
predictAtApplyTime(const HippoDynamics &model, const AuvCtrlStateVector &feedback,
                   std::int64_t state_stamp_ns, const std::deque<AppliedInputSample> &history,
                   std::int64_t apply_stamp_ns, double max_prediction_s, double max_step_s);

struct SubmissionContext
{
  std::uint64_t task = 0, cycle = 0, result_task = 0, result_cycle = 0;
  std::int64_t apply_stamp_ns = 0, check_stamp_ns = 0;
  double compute_ms = 0;
  // 两套状态必须由调用方对齐到check_stamp_ns，四元数顺序wxyz。
  AuvCtrlStateVector planned = AuvCtrlStateVector::Zero();
  AuvCtrlStateVector observed = AuvCtrlStateVector::Zero();
  AllocationOutput allocation;
  double force_limit_N = 0, force_tolerance_N = 0;
};

struct SubmissionCheck
{
  Status status;
  double position_error_m = 0, attitude_error_rad = 0;
  double velocity_error_mps = 0, angular_error_radps = 0;
  double lateness_s = 0;
};

Status validateExecutionLimits(const ExecutionLimits &limits, double sample_period_s);
// 候选的整窗物理验证由NonlinearMpc完成，此处负责“此刻能否发布”。不改变任何历史。
SubmissionCheck checkSubmission(const SubmissionContext &context, const ExecutionLimits &limits);
} // namespace rov_control_core
