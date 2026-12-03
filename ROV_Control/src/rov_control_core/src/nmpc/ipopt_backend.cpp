#include "rov_control_core/nmpc/ipopt_backend.h"
#include <chrono>
#include <cmath>

namespace rov_control_core
{
Result<IpoptBackend> IpoptBackend::create(const NlpProblem &problem, const NmpcConfig &c)
{
  try
  {
    casadi::Dict options;
    options["print_time"] = false;
    options["record_time"] = true;
    options["expand"] = c.expand_functions;
    options["error_on_fail"] = false; // 保留失败状态及耗时，由控制器决定是否取第一步。
    options["ipopt.print_level"] = 0;
    options["ipopt.sb"] = "yes";
    options["ipopt.max_iter"] = c.max_iterations;
    options["ipopt.max_cpu_time"] = c.cpu_budget_s;
    options["ipopt.tol"] = c.solver_tolerance;
    options["ipopt.bound_relax_factor"] = 0.0;
    options["ipopt.mu_strategy"] = "adaptive";
    IpoptBackend backend;
    backend.solver_ = casadi::nlpsol("hippo_solver", "ipopt", problem.expressions, options);
    backend.lower_ = casadi::DM(problem.lower);
    backend.upper_ = casadi::DM(problem.upper);
    return Result<IpoptBackend>::success(std::move(backend));
  }
  catch (const std::exception &e)
  {
    return Result<IpoptBackend>::failure(ErrorCode::INVALID_ARGUMENT, e.what());
  }
}

SolverResult IpoptBackend::solve(const std::vector<double> &parameters,
                                 const std::vector<double> &guess) const
{
  SolverResult out;
  const auto start = std::chrono::steady_clock::now();
  try
  {
    const casadi::DMDict args = {
        {"x0", guess}, {"p", parameters}, {"lbg", lower_}, {"ubg", upper_}};
    const auto result = solver_(args);
    const auto stats = solver_.stats();
    out.status = stats.at("return_status").to_string();
    out.iterations = stats.at("iter_count").to_int();
    out.objective = static_cast<double>(result.at("f"));
    out.decision = result.at("x").get_elements();
    // 这些是函数求值统计。总耗时减去它们不能直接叫作“矩阵分解时间”。
    for (const std::string name : {"nlp_f", "nlp_g", "nlp_grad_f", "nlp_jac_g", "nlp_hess_l"})
    {
      EvaluationTiming timing;
      timing.name = name;
      if (stats.count("n_call_" + name))
        timing.calls = stats.at("n_call_" + name).to_int();
      if (stats.count("t_wall_" + name))
        timing.wall_ms = 1000 * stats.at("t_wall_" + name).to_double();
      if (stats.count("t_proc_" + name))
        timing.cpu_ms = 1000 * stats.at("t_proc_" + name).to_double();
      out.evaluations.push_back(std::move(timing));
    }
    if (stats.count("iterations"))
    {
      const auto history = stats.at("iterations").to_dict();
      auto last = [&](const std::string &key) -> std::optional<double>
      {
        if (history.count(key))
        {
          const auto values = history.at(key).to_double_vector();
          if (!values.empty())
          {
            return values.back();
          }
        }
        return std::nullopt;
      };
      out.primal_residual = last("inf_pr");
      out.dual_residual = last("inf_du");
    }
  }
  catch (const std::exception &e)
  {
    out.status = std::string("IPOPT异常: ") + e.what();
  }
  out.solve_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
  return out;
}
} // namespace rov_control_core
