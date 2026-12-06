/** IPOPT 后端持有固定问题的求解器对象。它只返回候选数组，不执行控制。 */
#pragma once
#include "rov_control_core/nmpc/nmpc_problem.h"

namespace rov_control_core
{
// 启动固定配置 → CasADi/IPOPT选项。JIT检查工作目录和插件，失败不降级为原模式。
Result<casadi::Dict> makeBackendOptions(const NmpcConfig &config);

// CasADi版本可能不导出全部统计；缺失保留nullopt，不把它写成耗时为零。
struct EvaluationTiming
{
  std::string name;
  std::optional<int> calls;
  std::optional<double> wall_ms;
  std::optional<double> cpu_ms;
};
struct SolverResult
{
  std::string status;
  int iterations = 0;
  double objective = 0;
  double solve_ms = 0;
  std::optional<double> primal_residual, dual_residual;
  std::vector<double> decision;
  std::vector<EvaluationTiming> evaluations;
};

class IpoptBackend
{
public:
  static Result<IpoptBackend> create(const NlpProblem &problem, const NmpcConfig &config);
  SolverResult solve(const std::vector<double> &parameters, const std::vector<double> &guess) const;

private:
  casadi::Function solver_;
  casadi::DM lower_, upper_;
};
} // namespace rov_control_core
