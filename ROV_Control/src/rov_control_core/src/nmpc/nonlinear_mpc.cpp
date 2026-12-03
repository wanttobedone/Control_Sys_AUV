#include "rov_control_core/nmpc/nonlinear_mpc.h"
#include <algorithm>
#include <cmath>

namespace rov_control_core
{
Status checkDeadline(double elapsed_ms, bool enforce, double budget_ms)
{
  if (!std::isfinite(elapsed_ms) || elapsed_ms < 0 || !std::isfinite(budget_ms) || budget_ms <= 0)
  {
    return {ErrorCode::INVALID_ARGUMENT, "周期计时无效"};
  }
  if (enforce && elapsed_ms >= budget_ms)
  {
    return {ErrorCode::INVALID_SAMPLING, "提交超期，耗时[ms]=" + std::to_string(elapsed_ms) +
                                             "，截止[ms]=" + std::to_string(budget_ms)};
  }
  return {};
}

NonlinearMpc::NonlinearMpc(const HippoDynamics &model, const NmpcConfig &config,
                           const Rk4Predictor &predictor, const IpoptBackend &backend,
                           const Eigen::Matrix4d &inverse)
    : config_(config), checks_(model.quaternionSettings()), predictor_(predictor),
      backend_(backend), inverse_(inverse),
      force_limit_N_(HippoAllocator::forceFromThrottle(config.max_command))
{
}
Result<NonlinearMpc> NonlinearMpc::create(const HippoDynamics &model, const NmpcConfig &config)
{
  const auto valid = validateConfig(config);
  if (!valid.ok())
  {
    return Result<NonlinearMpc>::failure(valid.code, valid.message);
  }
  const auto predictor = Rk4Predictor::create(model, config.integration);
  if (!predictor.ok())
  {
    return Result<NonlinearMpc>::failure(predictor.status().code, predictor.status().message);
  }
  try
  {
    const HippoAllocator allocator(config.max_command);
    const auto lu = allocator.matrix().fullPivLu();
    if (!lu.isInvertible())
    {
      return Result<NonlinearMpc>::failure(ErrorCode::INVALID_ARGUMENT, "四桨分配矩阵不可逆");
    }
    const Eigen::Matrix4d inverse = lu.inverse();
    const auto step = buildStepFunction(model, config.integration);
    const auto problem =
        buildProblem(config, step, inverse, HippoAllocator::forceFromThrottle(config.max_command));
    const auto backend = IpoptBackend::create(problem, config);
    if (!backend.ok())
    {
      return Result<NonlinearMpc>::failure(backend.status().code, backend.status().message);
    }
    return Result<NonlinearMpc>::success(
        NonlinearMpc(model, config, predictor.value(), backend.value(), inverse));
  }
  catch (const std::exception &e)
  {
    return Result<NonlinearMpc>::failure(ErrorCode::INVALID_ARGUMENT, e.what());
  }
}

Status NonlinearMpc::reset(std::uint64_t task, const ControlInput &initial,
                           const std::string &source)
{
  if (source.empty() || !wrenchVector(initial).allFinite())
  {
    return {ErrorCode::INVALID_ARGUMENT, "复位时需要已知施加输入及来源"};
  }
  task_ = task;
  last_cycle_.reset();
  pending_cycle_.reset();
  last_inputs_.clear();
  pending_inputs_.clear();
  previous_ = initial;
  source_ = source;
  return {};
}

Result<std::vector<double>> NonlinearMpc::makeInitialGuess(const CycleInput &cycle,
                                                           bool shifted) const
{
  std::vector<ControlInput> inputs(config_.horizon);
  if (shifted)
  {
    for (std::size_t i = 0; i < inputs.size(); ++i)
    {
      inputs[i] = last_inputs_[std::min(i + 1, inputs.size() - 1)];
    }
  }
  const auto prediction = predictor_.rollout(cycle.state, inputs);
  if (!prediction.ok())
  {
    return Result<std::vector<double>>::failure(prediction.status().code,
                                                prediction.status().message);
  }
  std::vector<double> guess;
  for (std::size_t i = 0; i < prediction.value().states.size(); ++i)
  {
    const auto &state = prediction.value().states[i];
    guess.insert(guess.end(), state.data(), state.data() + 13);
    if (i < inputs.size())
    {
      const auto u = wrenchVector(inputs[i]);
      guess.insert(guess.end(), u.data(), u.data() + 4);
    }
  }
  return Result<std::vector<double>>::success(std::move(guess));
}

CandidateCheck NonlinearMpc::validateCandidate(const CycleInput &cycle,
                                               const SolverResult &candidate) const
{
  CandidateCheck out;
  if (candidate.status != "Solve_Succeeded" || !std::isfinite(candidate.objective) ||
      candidate.decision.size() != std::size_t(17 * config_.horizon + 13) ||
      !cycle.state.allFinite() ||
      !std::all_of(candidate.decision.begin(), candidate.decision.end(),
                   [](double v) { return std::isfinite(v); }))
  {
    out.status = {ErrorCode::INVALID_ARGUMENT, "候选未收敛、维数错误或非有限: " + candidate.status};
    return out;
  }
  // 每段从候选自身节点出发，能定位第一处接续错误；不允许四元数临时改符号。
  AuvCtrlStateVector expected = cycle.state;
  for (int i = 0; i <= config_.horizon; ++i)
  {
    const double *row = candidate.decision.data() + 17 * i;
    const Eigen::Map<const AuvCtrlStateVector> state(row);
    for (int j = 0; j < 13; ++j)
    {
      const int group = j < 3 ? 0 : (j < 7 ? 1 : (j < 10 ? 2 : 3));
      const double ratio = std::abs(state[j] - expected[j]) / config_.defect_tolerance[group];
      if (ratio > out.worst_defect_ratio)
      {
        out.worst_defect_ratio = ratio;
        out.worst_interval = i - 1;
        out.worst_component = j;
      }
    }
    if (out.worst_defect_ratio > 1 ||
        std::abs(state.segment<4>(3).norm() - 1) > checks_.norm_tolerance)
    {
      out.status = {ErrorCode::NUMERICAL_RANGE,
                    "节点 " + std::to_string(i) + " 状态缺陷/四元数，分量 " +
                        std::to_string(out.worst_component) +
                        "，误差/容差=" + std::to_string(out.worst_defect_ratio)};
      return out;
    }
    if (i == config_.horizon)
    {
      break;
    }
    const Eigen::Map<const Eigen::Vector4d> u(row + 13);
    const Eigen::Vector4d forces = inverse_ * u;
    Eigen::Index thruster;
    const double peak = forces.cwiseAbs().maxCoeff(&thruster);
    out.max_force_N = std::max(out.max_force_N, peak);
    if (peak > force_limit_N_ + config_.force_tolerance_N)
    {
      out.status = {ErrorCode::INVALID_LIMITS, "区间 " + std::to_string(i) + " 桨 " +
                                                   std::to_string(thruster) +
                                                   " 需求[N]=" + std::to_string(forces[thruster]) +
                                                   "，限幅[N]=" + std::to_string(force_limit_N_)};
      return out;
    }
    const auto numerical = predictor_.step(state, controlFromVector(u));
    if (!numerical.ok())
    {
      out.status = {numerical.status().code,
                    "区间 " + std::to_string(i) + " " + numerical.status().message};
      return out;
    }
    out.min_margin_m = std::min(out.min_margin_m, numerical.value().min_submergence_margin_m);
    expected = numerical.value().state;
  }
  return out;
}

CycleResult NonlinearMpc::compute(const CycleInput &cycle)
{
  CycleResult out;
  const auto start = CycleClock::now();
  if (task_ != cycle.task || !task_ ||
      (last_cycle_ && (cycle.cycle <= *last_cycle_ || cycle.time_s <= last_time_s_)) ||
      (pending_cycle_ && cycle.cycle <= *pending_cycle_))
  {
    out.status = {ErrorCode::INVALID_ARGUMENT, "任务或周期已过期，先核查执行记录"};
    return out;
  }
  pending_cycle_.reset();
  out.previous_applied = previous_;
  out.previous_source = source_;
  const auto parameters = packParameters(cycle, previous_, config_, checks_);
  if (!parameters.ok())
  {
    out.status = parameters.status();
    return out;
  }
  out.shifted = last_cycle_ && cycle.cycle - *last_cycle_ == 1 &&
                std::abs(cycle.time_s - last_time_s_ - config_.integration.sample_period_s) < 1e-8;
  const auto guess = makeInitialGuess(cycle, out.shifted);
  if (!guess.ok())
  {
    out.status = guess.status();
    return out;
  }
  out.preparation_ms = std::chrono::duration<double, std::milli>(CycleClock::now() - start).count();
  out.solver = backend_.solve(parameters.value(), guess.value());
  out.check = validateCandidate(cycle, out.solver);
  out.status = out.check.status;
  if (!out.status.ok())
  {
    return out;
  }
  const auto *data = out.solver.decision.data();
  pending_inputs_.resize(config_.horizon);
  for (int i = 0; i < config_.horizon; ++i)
  {
    pending_inputs_[i] = controlFromVector(Eigen::Map<const Eigen::Vector4d>(data + 17 * i + 13));
  }
  pending_cycle_ = cycle.cycle;
  pending_time_s_ = cycle.time_s;
  out.request = pending_inputs_.front();
  out.first_prediction = Eigen::Map<const AuvCtrlStateVector>(data + 17);
  return out;
}

Status NonlinearMpc::commitApplied(std::uint64_t task, std::uint64_t cycle,
                                   const ControlInput &achieved, const std::string &source)
{
  if (!task_ || *task_ != task || !pending_cycle_ || *pending_cycle_ != cycle || source.empty() ||
      !wrenchVector(achieved).allFinite())
  {
    return {ErrorCode::INVALID_ARGUMENT, "执行记录不匹配、重复提交或缺实际输入来源"};
  }
  previous_ = achieved;
  source_ = source;
  last_time_s_ = pending_time_s_;
  last_cycle_ = pending_cycle_;
  last_inputs_.swap(pending_inputs_);
  pending_cycle_.reset();
  return {};
}
} // namespace rov_control_core
