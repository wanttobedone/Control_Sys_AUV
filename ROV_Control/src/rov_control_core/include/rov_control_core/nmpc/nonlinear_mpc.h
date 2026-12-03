/** 单任务串行 NMPC。compute 验收整窗；只有被控体使用了第一步才提交历史。 */
#pragma once
#include "rov_control_core/nmpc/ipopt_backend.h"
#include <chrono>

namespace rov_control_core
{
struct CandidateCheck
{
  Status status;
  double worst_defect_ratio = 0; // 最差分量的绝对误差除以同单位容差。
  int worst_interval = -1, worst_component = -1;
  double max_force_N = 0;
  double min_margin_m = std::numeric_limits<double>::infinity();
};
struct CycleResult
{
  Status status;
  SolverResult solver;
  CandidateCheck check;
  // 与本轮打包参数相同的上一施加值及来源，供日志复核首步变化代价。
  ControlInput previous_applied;
  std::string previous_source;
  double preparation_ms = 0;
  std::optional<ControlInput> request;
  AuvCtrlStateVector first_prediction = AuvCtrlStateVector::Zero();
  bool shifted = false;
};
using CycleClock = std::chrono::steady_clock;
// 分配完成、提交执行前检查，同一单调时钟，离线模式仅记录耗时。
Status checkDeadline(double elapsed_ms, bool enforce, double budget_ms);

class NonlinearMpc
{
public:
  // 启动时建立一次固定的符号图与后端。配置改变时由调用方重建实例。
  static Result<NonlinearMpc> create(const HippoDynamics &model, const NmpcConfig &config);
  // 新任务清空初猜和待提交记录。initial_applied 在首步变化代价中使用。
  Status reset(std::uint64_t task, const ControlInput &initial_applied, const std::string &source);
  // 单一调用者串行使用；即使求解成功也要等到执行层回执才改变历史。
  CycleResult compute(const CycleInput &cycle);
  CandidateCheck validateCandidate(const CycleInput &cycle, const SolverResult &candidate) const;
  Status commitApplied(std::uint64_t task, std::uint64_t cycle, const ControlInput &achieved,
                       const std::string &source);

private:
  NonlinearMpc(const HippoDynamics &model, const NmpcConfig &config, const Rk4Predictor &predictor,
               const IpoptBackend &backend, const Eigen::Matrix4d &inverse);
  Result<std::vector<double>> makeInitialGuess(const CycleInput &cycle, bool shifted) const;
  NmpcConfig config_;
  QuaternionSettings checks_;
  Rk4Predictor predictor_;
  IpoptBackend backend_;
  Eigen::Matrix4d inverse_;
  double force_limit_N_;
  std::optional<std::uint64_t> task_, last_cycle_, pending_cycle_;
  double last_time_s_ = 0, pending_time_s_ = 0;
  std::vector<ControlInput> last_inputs_, pending_inputs_;
  ControlInput previous_;
  std::string source_;
};
} // namespace rov_control_core
