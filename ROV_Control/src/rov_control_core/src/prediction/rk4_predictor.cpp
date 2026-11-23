#include "rov_control_core/prediction/rk4_predictor.h"
#include <algorithm>
#include <cmath>
#include <new>
#include <stdexcept>
#include <string>

namespace rov_control_core
{
Rk4Predictor::Rk4Predictor(const HippoDynamics &model, const IntegrationSettings &settings)
    : model_(model), settings_(settings)
{
}

Result<Rk4Predictor> Rk4Predictor::create(const HippoDynamics &model,
                                          const IntegrationSettings &settings)
{
  if (!std::isfinite(settings.sample_period_s) || settings.sample_period_s <= 0.0 ||
      settings.substeps == 0 || settings.substeps > std::numeric_limits<std::size_t>::max() / 4)
  {
    return Result<Rk4Predictor>::failure(ErrorCode::INVALID_SAMPLING, "积分周期/子步数不合法");
  }
  const double h = settings.sample_period_s / static_cast<double>(settings.substeps);
  if (!std::isfinite(h) || h <= 0.0)
  {
    return Result<Rk4Predictor>::failure(ErrorCode::INVALID_SAMPLING, "内部积分步长不可表示");
  }
  return Result<Rk4Predictor>::success(Rk4Predictor(model, settings));
}

Result<AuvCtrlStateVector>
Rk4Predictor::normalizeInitialState(const AuvCtrlStateVector &state) const
{
  if (!state.allFinite())
  {
    return Result<AuvCtrlStateVector>::failure(ErrorCode::NON_FINITE, "积分初态包含 NaN/Inf");
  }
  const double norm = state.segment<4>(prediction_index::QUATERNION).stableNorm();
  const auto &checks = model_.quaternionSettings();
  if (!std::isfinite(norm) || norm <= checks.min_norm ||
      std::abs(norm - 1.0) > checks.norm_tolerance)
  {
    return Result<AuvCtrlStateVector>::failure(ErrorCode::INVALID_QUATERNION,
                                               "积分初态四元数不是容差内的单位四元数");
  }
  AuvCtrlStateVector normalized = state;
  normalized.segment<4>(prediction_index::QUATERNION) /= norm;
  return Result<AuvCtrlStateVector>::success(normalized);
}

Result<PredictionStep> Rk4Predictor::rk4Substep(const AuvCtrlStateVector &state,
                                                const ControlInput &input, double h) const
{
  PredictionStep out;
  // 局部辅助调用只收集本子步诊断；不会把中间估计当成新反馈。
  const auto evaluateStage = [&](const AuvCtrlStateVector &stage,
                                 int stageIndex) -> Result<ModelEvaluation>
  {
    auto result = model_.evaluate(stage, input);
    if (!result.ok())
    {
      return Result<ModelEvaluation>::failure(result.status().code,
                                              "RK4阶段" + std::to_string(stageIndex) + ": " +
                                                  result.status().message);
    }
    const double margin = result.value().submergence_margin_m;
    if (margin < 0.0)
    {
      return Result<ModelEvaluation>::failure(
          ErrorCode::OUTSIDE_MODEL_DOMAIN,
          "RK4阶段" + std::to_string(stageIndex) +
              "浮心越出完全浸没域，余量[m]=" + std::to_string(margin));
    }
    out.min_submergence_margin_m = std::min(out.min_submergence_margin_m, margin);
    const double norm = stage.segment<4>(prediction_index::QUATERNION).stableNorm();
    out.max_quaternion_norm_error = std::max(out.max_quaternion_norm_error, std::abs(norm - 1.0));
    ++out.model_evaluations;
    return result;
  };
  const auto first = evaluateStage(state, 1);
  if (!first.ok())
  {
    return Result<PredictionStep>::failure(first.status().code, first.status().message);
  }
  const AuvCtrlStateVector stage2 = state + (h / 2.0) * first.value().dx_dt;
  const auto second = evaluateStage(stage2, 2);
  if (!second.ok())
  {
    return Result<PredictionStep>::failure(second.status().code, second.status().message);
  }
  const AuvCtrlStateVector stage3 = state + (h / 2.0) * second.value().dx_dt;
  const auto third = evaluateStage(stage3, 3);
  if (!third.ok())
  {
    return Result<PredictionStep>::failure(third.status().code, third.status().message);
  }
  const AuvCtrlStateVector stage4 = state + h * third.value().dx_dt;
  const auto fourth = evaluateStage(stage4, 4);
  if (!fourth.ok())
  {
    return Result<PredictionStep>::failure(fourth.status().code, fourth.status().message);
  }
  out.state = state + (h / 6.0) * (first.value().dx_dt + 2.0 * second.value().dx_dt +
                                   2.0 * third.value().dx_dt + fourth.value().dx_dt);
  if (!out.state.allFinite())
  {
    return Result<PredictionStep>::failure(ErrorCode::NUMERICAL_RANGE, "RK4加权结果溢出");
  }
  const double norm = out.state.segment<4>(prediction_index::QUATERNION).stableNorm();
  if (!std::isfinite(norm) || norm <= model_.quaternionSettings().min_norm)
  {
    return Result<PredictionStep>::failure(ErrorCode::INVALID_QUATERNION,
                                           "RK4终态四元数无法规范化");
  }
  out.max_quaternion_norm_error = std::max(out.max_quaternion_norm_error, std::abs(norm - 1.0));
  out.state.segment<4>(prediction_index::QUATERNION) /= norm;
  // 终态也可能越界，不能只检查四个阶段。此处只算几何量，不增加模型评估次数。
  const Eigen::Vector4d q = out.state.segment<4>(prediction_index::QUATERNION);
  const Eigen::Quaterniond rotation(q[0], q[1], q[2], q[3]);
  const double height = out.state[prediction_index::POSITION + 2] +
                        (rotation * model_.params().buoyancy_center_B_m).z();
  const double margin = model_.params().full_submergence_z_W_m - height;
  if (!std::isfinite(margin))
  {
    return Result<PredictionStep>::failure(ErrorCode::NUMERICAL_RANGE, "RK4终态浮心高度溢出");
  }
  if (margin < 0.0)
  {
    return Result<PredictionStep>::failure(ErrorCode::OUTSIDE_MODEL_DOMAIN,
                                           "RK4终态越出完全浸没域");
  }
  out.min_submergence_margin_m = std::min(out.min_submergence_margin_m, margin);
  return Result<PredictionStep>::success(out);
}

Result<PredictionStep> Rk4Predictor::step(const AuvCtrlStateVector &state,
                                          const ControlInput &input) const
{
  const auto initial = normalizeInitialState(state);
  if (!initial.ok())
  {
    return Result<PredictionStep>::failure(initial.status().code, initial.status().message);
  }
  PredictionStep out;
  out.state = initial.value();
  const double h = settings_.sample_period_s / static_cast<double>(settings_.substeps);
  for (std::size_t substep = 0; substep < settings_.substeps; ++substep)
  {
    const auto result = rk4Substep(out.state, input, h);
    if (!result.ok())
    {
      return Result<PredictionStep>::failure(
          result.status().code, "子步" + std::to_string(substep) + ": " + result.status().message);
    }
    out.state = result.value().state;
    out.min_submergence_margin_m =
        std::min(out.min_submergence_margin_m, result.value().min_submergence_margin_m);
    out.max_quaternion_norm_error =
        std::max(out.max_quaternion_norm_error, result.value().max_quaternion_norm_error);
    out.model_evaluations += result.value().model_evaluations;
  }
  return Result<PredictionStep>::success(out);
}

Result<PredictionResult> Rk4Predictor::rollout(const AuvCtrlStateVector &initialState,
                                               const std::vector<ControlInput> &inputs) const
{
  PredictionResult out;
  const std::size_t evaluationsPerStep = 4 * settings_.substeps;
  if (inputs.empty() || inputs.size() >= out.states.max_size() ||
      inputs.size() > out.steps.max_size() ||
      inputs.size() > std::numeric_limits<std::size_t>::max() / evaluationsPerStep ||
      !std::isfinite(static_cast<double>(inputs.size()) * settings_.sample_period_s))
  {
    return Result<PredictionResult>::failure(ErrorCode::INVALID_SAMPLING,
                                             "输入序列为空或预测长度/计数不可表示");
  }
  const auto initial = normalizeInitialState(initialState);
  if (!initial.ok())
  {
    return Result<PredictionResult>::failure(initial.status().code, initial.status().message);
  }
  try
  {
    out.states.reserve(inputs.size() + 1);
    out.steps.reserve(inputs.size());
    out.states.push_back(initial.value());
    for (std::size_t i = 0; i < inputs.size(); ++i)
    {
      const auto next = step(out.states.back(), inputs[i]);
      if (!next.ok())
      {
        return Result<PredictionResult>::failure(
            next.status().code, "预测区间" + std::to_string(i) + ": " + next.status().message);
      }
      out.steps.push_back(next.value());
      out.states.push_back(next.value().state);
      out.model_evaluations += next.value().model_evaluations;
    }
  }
  catch (const std::bad_alloc &)
  {
    return Result<PredictionResult>::failure(ErrorCode::NUMERICAL_RANGE, "预测序列内存不足");
  }
  return Result<PredictionResult>::success(std::move(out));
}
} // namespace rov_control_core
