#include "rov_control_core/nmpc/execution_timing.h"
#include <algorithm>
#include <cmath>

namespace rov_control_core
{
Status validateExecutionLimits(const ExecutionLimits &c, double period)
{
  for (double value :
       {period, c.compute_budget_ms, c.max_publish_lateness_s, c.max_prediction_s,
        c.max_state_age_s, c.max_receive_gap_s, c.max_position_error_m, c.max_attitude_error_rad,
        c.max_velocity_error_mps, c.max_angular_error_radps})
  {
    if (!std::isfinite(value) || value <= 0)
      return {ErrorCode::INVALID_ARGUMENT, "执行时间/误差门槛必须为有限正数"};
  }
  if (c.compute_budget_ms >= 1000 * period || c.max_publish_lateness_s >= period ||
      c.max_prediction_s + 1e-12 < period + c.max_state_age_s)
    return {ErrorCode::INVALID_ARGUMENT, "计算预算需小于周期，预测跨度需覆盖状态龄加一个周期"};
  return {};
}

Result<PredictionStep>
predictAtApplyTime(const HippoDynamics &model, const AuvCtrlStateVector &feedback,
                   std::int64_t state_stamp, const std::deque<AppliedInputSample> &history,
                   std::int64_t target_stamp, double max_span, double max_step)
{
  auto failure = [](const std::string &reason)
  { return Result<PredictionStep>::failure(ErrorCode::INVALID_ARGUMENT, reason); };
  if (state_stamp < 0 || target_stamp < state_stamp || !std::isfinite(max_span) || max_span <= 0 ||
      !std::isfinite(max_step) || max_step <= 0 || history.empty() ||
      history.front().stamp_ns > state_stamp || !feedback.allFinite())
    return failure("执行起点预测：时间/初态/输入历史无效或历史未覆盖反馈");
  const double span = static_cast<double>(target_stamp - state_stamp) * 1e-9;
  if (span > max_span + 1e-12)
    return failure("执行起点预测跨度[s]=" + std::to_string(span) + " 超过 " +
                   std::to_string(max_span));
  for (std::size_t i = 0; i < history.size(); ++i)
  {
    const auto &entry = history[i];
    if (entry.stamp_ns < 0 || (i && entry.stamp_ns <= history[i - 1].stamp_ns) ||
        entry.source.empty() || !std::isfinite(entry.input.force_x_N) ||
        !entry.input.torque_B_Nm.allFinite())
      return failure("执行起点预测：发布历史必须严格递增、有限并标明输入来源");
  }
  const auto &settings = model.quaternionSettings();
  const double norm = feedback.segment<4>(3).norm();
  if (norm < settings.min_norm || std::abs(norm - 1) > settings.norm_tolerance)
    return failure("执行起点预测：反馈四元数范数无效");
  PredictionStep out;
  out.state = feedback;
  out.state.segment<4>(3) /= norm;
  std::size_t index = 0;
  while (index + 1 < history.size() && history[index + 1].stamp_ns <= state_stamp)
    ++index;
  const auto initial = model.evaluate(out.state, history[index].input);
  if (!initial.ok())
    return Result<PredictionStep>::failure(initial.status().code, initial.status().message);
  if (initial.value().submergence_margin_m < 0)
    return Result<PredictionStep>::failure(ErrorCode::OUTSIDE_MODEL_DOMAIN,
                                           "执行起点预测初态不在完全浸没域");
  out.min_submergence_margin_m = initial.value().submergence_margin_m;
  std::int64_t cursor = state_stamp;
  while (cursor < target_stamp)
  {
    const std::int64_t end = index + 1 < history.size()
                                 ? std::min(target_stamp, history[index + 1].stamp_ns)
                                 : target_stamp;
    const double duration = static_cast<double>(end - cursor) * 1e-9;
    const double steps = std::ceil(duration / max_step - 1e-12);
    if (!std::isfinite(steps) || steps > 10000)
      return failure("执行起点预测内部积分子步数超范围");
    IntegrationSettings integration{duration, static_cast<std::size_t>(std::max(1.0, steps))};
    const auto predictor = Rk4Predictor::create(model, integration);
    if (!predictor.ok())
      return Result<PredictionStep>::failure(predictor.status().code, predictor.status().message);
    const auto step = predictor.value().step(out.state, history[index].input);
    if (!step.ok())
      return Result<PredictionStep>::failure(step.status().code, step.status().message);
    out.state = step.value().state;
    out.min_submergence_margin_m =
        std::min(out.min_submergence_margin_m, step.value().min_submergence_margin_m);
    out.max_quaternion_norm_error =
        std::max(out.max_quaternion_norm_error, step.value().max_quaternion_norm_error);
    out.model_evaluations += step.value().model_evaluations;
    cursor = end;
    if (index + 1 < history.size() && history[index + 1].stamp_ns == cursor)
      ++index;
  }
  return Result<PredictionStep>::success(out);
}

SubmissionCheck checkSubmission(const SubmissionContext &c, const ExecutionLimits &limits)
{
  SubmissionCheck out;
  auto reject = [&](const std::string &reason)
  {
    out.status = {ErrorCode::INVALID_ARGUMENT, reason};
    return out;
  };
  if (c.task != c.result_task || c.cycle != c.result_cycle)
    return reject("提交拒绝：结果属于旧任务或其他周期");
  if (c.apply_stamp_ns < 0 || c.check_stamp_ns < c.apply_stamp_ns)
    return reject("提交拒绝：尚未到计划执行时刻");
  out.lateness_s = static_cast<double>(c.check_stamp_ns - c.apply_stamp_ns) * 1e-9;
  if (!std::isfinite(c.compute_ms) || c.compute_ms < 0 || c.compute_ms >= limits.compute_budget_ms)
    return reject("提交拒绝：计算超期[ms]=" + std::to_string(c.compute_ms));
  if (out.lateness_s > limits.max_publish_lateness_s)
    return reject("提交拒绝：发布迟到[s]=" + std::to_string(out.lateness_s));
  if (!c.planned.allFinite() || !c.observed.allFinite() || !c.allocation.forces_N.allFinite() ||
      !c.allocation.achieved.allFinite() || !std::isfinite(c.allocation.scale) ||
      c.allocation.scale <= 0 || c.allocation.scale > 1 || !std::isfinite(c.force_limit_N) ||
      c.force_limit_N <= 0 || !std::isfinite(c.force_tolerance_N) || c.force_tolerance_N < 0)
    return reject("提交拒绝：状态/分配或力边界非有限或无效");
  for (double command : c.allocation.throttle)
    if (!std::isfinite(command) || std::abs(command) > 1)
      return reject("提交拒绝：油门接口越界");
  if ((1 - c.allocation.scale) * c.force_limit_N > c.allocation.scale * c.force_tolerance_N ||
      c.allocation.forces_N.cwiseAbs().maxCoeff() > c.force_limit_N + c.force_tolerance_N)
    return reject("提交拒绝：分配发生超容差缩放或单桨越界");
  Eigen::Quaterniond qp(c.planned[3], c.planned[4], c.planned[5], c.planned[6]);
  Eigen::Quaterniond qo(c.observed[3], c.observed[4], c.observed[5], c.observed[6]);
  if (std::abs(qp.norm() - 1) > 1e-3 || std::abs(qo.norm() - 1) > 1e-3)
    return reject("提交拒绝：执行起点四元数无效");
  qp.normalize();
  qo.normalize();
  out.position_error_m = (c.planned.head<3>() - c.observed.head<3>()).norm();
  out.attitude_error_rad = qp.angularDistance(qo);
  // 速度转到同一世界系后比较，避免姿态差同时造成机体系分量差。
  out.velocity_error_mps = (qp * c.planned.segment<3>(7) - qo * c.observed.segment<3>(7)).norm();
  out.angular_error_radps = (qp * c.planned.tail<3>() - qo * c.observed.tail<3>()).norm();
  if (out.position_error_m > limits.max_position_error_m ||
      out.attitude_error_rad > limits.max_attitude_error_rad ||
      out.velocity_error_mps > limits.max_velocity_error_mps ||
      out.angular_error_radps > limits.max_angular_error_radps)
    return reject(
        "提交拒绝：执行起点偏差[m,rad,m/s,rad/s]=" + std::to_string(out.position_error_m) + "," +
        std::to_string(out.attitude_error_rad) + "," + std::to_string(out.velocity_error_mps) +
        "," + std::to_string(out.angular_error_radps));
  return out;
}
} // namespace rov_control_core
