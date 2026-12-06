#include "rov_control_core/nmpc/ipopt_backend.h"
#include <chrono>
#include <cmath>
#include <filesystem>

namespace rov_control_core
{
Result<casadi::Dict> makeBackendOptions(const NmpcConfig &c)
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
    if (c.jit_functions)
    {
#ifdef __linux__
      namespace fs = std::filesystem;
      if (c.jit_working_directory.empty() || !fs::path(c.jit_working_directory).is_absolute())
        throw std::invalid_argument("JIT需要专用临时目录的绝对路径jit_working_directory");
      const auto directory = fs::canonical(c.jit_working_directory);
      const auto relative = directory.lexically_relative(fs::canonical("/tmp"));
      if (!fs::is_directory(directory) || relative.empty() ||
          relative.begin()->string().rfind("rov-nmpc-", 0) != 0 ||
          directory != fs::canonical(fs::current_path()))
        throw std::invalid_argument("JIT的cwd必须等于/tmp/rov-nmpc-*内的专用运行目录");
      // 3.7.2的NLP源码在cwd生成，编译路径由插件拼接为shell命令。
      // 使用入口mktemp产生的简单路径；不接收空格、引号或shell元字符。
      if (directory.string().find_first_not_of(
              "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789/_-.") !=
          std::string::npos)
        throw std::invalid_argument("JIT临时目录只能含字母、数字、/、_、-和.");
      if (!casadi::Importer::has_plugin("shell"))
        throw std::invalid_argument("当前CasADi没有shell编译插件");
      options["jit"] = true;
      options["compiler"] = "shell";
      options["jit_cleanup"] = true;
      options["jit_temp_suffix"] = true;
      // source/object/library均在cwd。CasADi卸载时删除生成文件，入口在退出后清理目录。
      // 完整30段问题用-O3首次编译超过14分钟；首版固定-O1控制启动成本。
      // 保持正常浮点语义，不加入fast-math；不对外开放任意编译命令。
      options["jit_options"] = casadi::Dict{{"compiler", "gcc"},
                                            {"linker", "gcc"},
                                            {"flags", std::vector<std::string>{"-O1"}},
                                            {"cleanup", true}};
#else
      throw std::invalid_argument("本批JIT入口仅支持Linux/WSL，原求值模式仍可用");
#endif
    }
    return Result<casadi::Dict>::success(std::move(options));
  }
  catch (const std::exception &e)
  {
    return Result<casadi::Dict>::failure(ErrorCode::INVALID_ARGUMENT, e.what());
  }
}

Result<IpoptBackend> IpoptBackend::create(const NlpProblem &problem, const NmpcConfig &c)
{
  const auto options = makeBackendOptions(c);
  if (!options.ok())
    return Result<IpoptBackend>::failure(options.status().code, options.status().message);
  try
  {
    IpoptBackend backend;
    backend.solver_ = casadi::nlpsol("hippo_solver", "ipopt", problem.expressions, options.value());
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
