/** 第2批正式回归用例。解析最优解、Eigen 积分和中心差分提供独立对照。 */
#include "rov_control_core/nmpc/nonlinear_mpc.h"
#include <filesystem>
#include <gtest/gtest.h>
#include <iomanip>
#include <iostream>
#include <set>

namespace rov_control_core
{
namespace
{
HippoModelParams testParams()
{
  HippoModelParams p;
  p.mass_kg = 2.31;
  p.inertia_B_kgm2 << 0.0024, 0.0001, 0, 0.0001, 0.010717, 0, 0, 0, 0.010717;
  p.linear_damping_Ns_per_m << 5.39, 17.36, 17.36;
  p.angular_damping_Nms_per_rad << 0.00174, 0.007, 0.007;
  p.added_mass_linear_kg << 1.11, 2.8, 2.8;
  p.added_mass_angular_kgm2 << 0.00451, 0.0163, 0.0163;
  p.buoyancy_force_N = 22.887711;
  p.buoyancy_center_B_m.z() = 0.01;
  p.full_submergence_z_W_m = -0.1;
  return p;
}

CycleInput startCycle(const NmpcConfig &c)
{
  CycleInput cycle;
  cycle.task = 17;
  cycle.state[3] = 1;
  cycle.state[2] = -0.5;
  cycle.reference.resize(c.horizon + 1);
  for (int i = 0; i <= c.horizon; ++i)
  {
    cycle.reference[i].t_from_start_s = i * c.integration.sample_period_s;
  }
  return cycle;
}
template <class Derived> casadi::DM column(const Eigen::MatrixBase<Derived> &v)
{
  const Eigen::VectorXd dense = v;
  return casadi::DM(std::vector<double>(dense.data(), dense.data() + dense.size()));
}
} // namespace

TEST(HippoNmpc, AnalyticRollLimitUsesRealIpopt)
{
  // 固定前向8 N、其余两力矩零，1、3号桨首先到2.6396 N，手算 Mx=0.025584 N·m。
  using casadi::MX;
  const auto m = MX::sym("Mx");
  const HippoAllocator allocator(0.4);
  std::vector<MX> forces;
  const Eigen::Matrix4d inverse = allocator.matrix().inverse();
  for (int i = 0; i < 4; ++i)
  {
    forces.push_back(8 * inverse(i, 0) + inverse(i, 1) * m);
  }
  const double bound = HippoAllocator::forceFromThrottle(0.4);
  NlpProblem problem;
  problem.expressions = {{"x", m}, {"f", sq((m - 0.04) / 0.02)}, {"g", MX::vertcat(forces)}};
  problem.lower.assign(4, -bound);
  problem.upper.assign(4, bound);
  const auto backend = IpoptBackend::create(problem, {});
  ASSERT_TRUE(backend.ok()) << backend.status().message;
  const auto result = backend.value().solve({}, {0});
  ASSERT_EQ(result.status, "Solve_Succeeded");
  ASSERT_EQ(result.decision.size(), 1U);
  const double moment = result.decision[0];
  const Eigen::Vector4d force = inverse * Eigen::Vector4d(8, moment, 0, 0);
  std::cout << std::setprecision(12) << "IPOPT Mx=" << moment << " 桨力[N] " << force.transpose()
            << "\n";
  EXPECT_NEAR(moment, 0.025584, 1e-7);
  EXPECT_NEAR(force[1], bound, 2e-6);
  EXPECT_NEAR(force[3], bound, 2e-6);
}

TEST(HippoNmpc, AnalyticTwoStepBoundsChangeBothInputs)
{
  using casadi::MX;
  const auto z = MX::sym("u", 2);
  const MX a = z(0), b = z(1);
  NlpProblem problem;
  problem.expressions = {{"x", z}, {"f", sq(a - 1) + sq(a + b - 1) + sq(a) + sq(b)}, {"g", z}};
  for (const double bound : {std::numeric_limits<double>::infinity(), 0.4})
  {
    problem.lower.assign(2, -bound);
    problem.upper.assign(2, bound);
    const auto backend = IpoptBackend::create(problem, {});
    ASSERT_TRUE(backend.ok());
    const auto result = backend.value().solve({}, {0, 0});
    ASSERT_EQ(result.status, "Solve_Succeeded");
    ASSERT_EQ(result.decision.size(), 2U);
    std::cout << "两步解 " << result.decision[0] << " " << result.decision[1] << "\n";
    EXPECT_NEAR(result.decision[0], std::isinf(bound) ? 0.6 : 0.4, 1e-6);
    EXPECT_NEAR(result.decision[1], std::isinf(bound) ? 0.2 : 0.3, 1e-6);
  }
}

TEST(HippoNmpc, SymbolicStepMatchesEigenAndDerivatives)
{
  const auto model = HippoDynamics::create(testParams()).value();
  const IntegrationSettings settings{0.05, 4};
  const auto eigen = Rk4Predictor::create(model, settings).value();
  const auto symbolic = buildStepFunction(model, settings);
  const casadi::MX sx = casadi::MX::sym("x", 13), su = casadi::MX::sym("u", 4);
  const auto end = symbolic(casadi::MXVector{sx, su})[0];
  const casadi::Function derivatives("derivatives", {sx, su}, {jacobian(end, vertcat(sx, su))});
  auto x = startCycle({}).state;
  // 含零输入、四轴脉冲和带姿态/速度耦合的近边界点。
  for (int i = 0; i < 6; ++i)
  {
    Eigen::Vector4d u = Eigen::Vector4d::Zero();
    if (i >= 1 && i <= 4)
    {
      u[i - 1] = i == 1 ? 0.8 : 0.004;
    }
    if (i == 5)
    {
      x[2] = -0.119;
      x.segment<4>(3) = Eigen::Vector4d(0.95, 0.1, -0.2, 0.1).normalized();
      x.tail<6>() << 0.08, 0.02, -0.04, 0.1, 0.2, 0.3;
      u << 0.3, 0.002, 0.004, -0.005;
    }
    const auto prediction = eigen.step(x, controlFromVector(u));
    ASSERT_TRUE(prediction.ok()) << prediction.status().message;
    const auto output = symbolic(casadi::DMVector{column(x), column(u)});
    const auto state = output[0].get_elements(), margins = output[1].get_elements();
    EXPECT_LT(
        (Eigen::Map<const AuvCtrlStateVector>(state.data()) - prediction.value().state).norm(),
        2e-12);
    EXPECT_EQ(margins.size(), 20U);
    EXPECT_NEAR(*std::min_element(margins.begin(), margins.end()),
                prediction.value().min_submergence_margin_m, 2e-12);
    if (i != 5)
    {
      continue;
    }
    // 在同一物理点对13个状态和4个控制分量逐列扰动。两侧运行独立的 Eigen 积分。
    const auto jac = derivatives(casadi::DMVector{column(x), column(u)})[0].get_elements();
    constexpr double eps = 1e-6;
    for (int j = 0; j < 17; ++j)
    {
      auto xp = x, xm = x;
      auto up = u, um = u;
      if (j < 13)
      {
        xp[j] += eps;
        xm[j] -= eps;
      }
      else
      {
        up[j - 13] += eps;
        um[j - 13] -= eps;
      }
      const auto plus = eigen.step(xp, controlFromVector(up));
      const auto minus = eigen.step(xm, controlFromVector(um));
      ASSERT_TRUE(plus.ok() && minus.ok());
      const auto difference = (plus.value().state - minus.value().state) / (2 * eps);
      EXPECT_LT((difference - Eigen::Map<const AuvCtrlStateVector>(jac.data() + 13 * j)).norm(),
                3e-7)
          << j;
    }
  }
}

TEST(HippoNmpc, CandidateIsCheckedBeforeCommitAndResetInvalidatesCache)
{
  NmpcConfig config;
  config.horizon = 2;
  const auto model = HippoDynamics::create(testParams()).value();
  auto controller = NonlinearMpc::create(model, config).value();
  auto cycle = startCycle(config);
  ASSERT_TRUE(controller.reset(cycle.task, {}, "已知零输入").ok());
  const auto result = controller.compute(cycle);
  ASSERT_TRUE(result.request.has_value()) << result.status.message;
  EXPECT_FALSE(result.shifted);
  auto bad = result.solver;
  bad.decision[17 + 3] *= -1; // 姿态几何等价，打靶等式的四元数分量仍然不连续。
  EXPECT_FALSE(controller.validateCandidate(cycle, bad).status.ok());
  bad = result.solver;
  bad.decision[13] = 18;
  EXPECT_EQ(controller.validateCandidate(cycle, bad).status.code, ErrorCode::INVALID_LIMITS);
  bad = result.solver;
  bad.decision[13] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(controller.validateCandidate(cycle, bad).status.ok());
  bad = result.solver;
  bad.status = "Maximum_Iterations_Exceeded";
  EXPECT_FALSE(controller.validateCandidate(cycle, bad).status.ok());
  EXPECT_FALSE(controller.commitApplied(cycle.task, 1, {}, "提前提交").ok());
  ASSERT_TRUE(controller.commitApplied(cycle.task, 0, *result.request, "模拟已施加").ok());
  EXPECT_FALSE(controller.commitApplied(cycle.task, 0, {}, "重复提交").ok());
  EXPECT_FALSE(controller.compute(cycle).request);
  cycle.cycle = 1;
  cycle.time_s = config.integration.sample_period_s;
  for (auto &ref : cycle.reference)
  {
    ref.t_from_start_s += cycle.time_s;
  }
  cycle.state = result.first_prediction;
  const auto second = controller.compute(cycle);
  ASSERT_TRUE(second.request) << second.status.message;
  EXPECT_TRUE(second.shifted);
  ASSERT_TRUE(controller.reset(18, {}, "新任务").ok());
  EXPECT_FALSE(controller.commitApplied(cycle.task, 1, {}, "过期").ok());
  EXPECT_FALSE(controller.compute(cycle).request);
  EXPECT_FALSE(checkDeadline(52, true, 50).ok());
  EXPECT_TRUE(checkDeadline(52, false, 50).ok());
  EXPECT_TRUE(checkDeadline(49, true, 50).ok());
}

TEST(HippoNmpc, FirstChangeAndTerminalReferenceHaveIndependentCosts)
{
  // 给一段任意候选单独打分。首步与历史相差1 N增加1分，终点偏离5 cm另增1分。
  NmpcConfig c;
  c.horizon = 1;
  const auto model = HippoDynamics::create(testParams()).value();
  const HippoAllocator allocator;
  const auto problem =
      buildProblem(c, buildStepFunction(model, c.integration), allocator.matrix().inverse(),
                   HippoAllocator::forceFromThrottle(0.4));
  const auto &graph = problem.expressions;
  casadi::Function score("score", {graph.at("x"), graph.at("p")}, {graph.at("f")});
  auto cycle = startCycle(c);
  std::vector<double> z(30);
  std::copy_n(cycle.state.data(), 13, z.begin());
  std::copy_n(cycle.state.data(), 13, z.begin() + 17);
  z[13] = 1;
  auto cost = [&](const ControlInput &last)
  {
    const auto p = packParameters(cycle, last, c, {}).value();
    return static_cast<double>(score(casadi::DMVector{z, p})[0]);
  };
  ControlInput previous;
  EXPECT_NEAR(cost(previous), 1.05, 1e-12);
  previous.force_x_N = 1;
  EXPECT_NEAR(cost(previous), 0.05, 1e-12);
  cycle.reference.back().p_W.x() += 0.05;
  cycle.reference.back().q_WB_des.coeffs() *= -1;
  EXPECT_NEAR(cost(previous), 1.05, 1e-12);
}

TEST(HippoNmpc, RejectsBadReferenceAndOutsideDomain)
{
  NmpcConfig c;
  c.horizon = 1;
  const auto model = HippoDynamics::create(testParams()).value();
  auto mpc = NonlinearMpc::create(model, c).value();
  auto cycle = startCycle(c);
  ASSERT_FALSE(mpc.reset(cycle.task, {}, "").ok());
  ASSERT_TRUE(mpc.reset(cycle.task, {}, "已知").ok());
  cycle.reference.back().t_from_start_s += 0.01;
  EXPECT_FALSE(mpc.compute(cycle).request);
  cycle = startCycle(c);
  cycle.state[2] = -0.10; // 浮心在原点上方1cm，初始点已不满足完全浸没模型。
  EXPECT_EQ(mpc.compute(cycle).status.code, ErrorCode::OUTSIDE_MODEL_DOMAIN);
  c.input_scale[0] = 0;
  EXPECT_FALSE(NonlinearMpc::create(model, c).ok());
}
TEST(HippoNmpc, ExpandedGraphPreservesValuesAndDerivatives)
{
  NmpcConfig c;
  c.horizon = 2;
  const auto model = HippoDynamics::create(testParams()).value();
  const HippoAllocator allocator;
  const auto p = buildProblem(c, buildStepFunction(model, c.integration),
                              allocator.matrix().inverse(), HippoAllocator::forceFromThrottle(0.4));
  const auto &x = p.expressions.at("x");
  const auto &online = p.expressions.at("p");
  const auto &f = p.expressions.at("f");
  const auto &g = p.expressions.at("g");
  const casadi::Function original("evaluate_original", {x, online},
                                  {f, g, gradient(f, x), jacobian(g, x)});
  const auto expanded = original.expand();
  auto cycle = startCycle(c);
  std::vector<double> plan(17 * c.horizon + 13, 0);
  for (int i = 0; i <= c.horizon; ++i)
  {
    std::copy_n(cycle.state.data(), 13, plan.begin() + 17 * i);
    plan[17 * i + 7] = 0.02;
    if (i < c.horizon)
      plan[17 * i + 13] = 0.3;
  }
  const auto parameters = packParameters(cycle, {}, c, {}).value();
  const auto before = original(casadi::DMVector{plan, parameters});
  const auto after = expanded(casadi::DMVector{plan, parameters});
  for (std::size_t block = 0; block < before.size(); ++block)
  {
    const auto a = before[block].get_elements(), b = after[block].get_elements();
    ASSERT_EQ(a.size(), b.size());
    for (std::size_t i = 0; i < a.size(); ++i)
      EXPECT_NEAR(a[i], b[i], 1e-10);
  }
  for (const bool expand : {false, true})
  {
    c.expand_functions = expand;
    auto mpc = NonlinearMpc::create(model, c).value();
    ASSERT_TRUE(mpc.reset(cycle.task, {}, "两种求值模式均为零输入启动").ok());
    EXPECT_TRUE(mpc.compute(cycle).status.ok());
  }
}
TEST(HippoNmpc, JitRejectsMissingOrDifferentWorkingDirectory)
{
  NmpcConfig c;
  c.jit_functions = true;
  EXPECT_FALSE(makeBackendOptions(c).ok());
  c.jit_working_directory = "/tmp";
  EXPECT_FALSE(makeBackendOptions(c).ok());
  c.jit_working_directory = "/tmp/rov-nmpc-not-existing/directory";
  EXPECT_FALSE(makeBackendOptions(c).ok());
  // 原模式无需编译器或JIT目录；兼容已有入口。
  c.jit_functions = false;
  EXPECT_TRUE(makeBackendOptions(c).ok());
}

TEST(HippoNmpc, JitPreservesDerivativesSolutionAndCleansFiles)
{
#ifndef __linux__
  GTEST_SKIP() << "编译求值首版使用Linux系统编译器";
#else
  namespace fs = std::filesystem;
  auto files = []
  {
    std::set<std::string> names;
    for (const auto &entry : fs::directory_iterator(fs::current_path()))
      names.insert(entry.path().filename().string());
    return names;
  };
  const auto before_files = files();
  {
    NmpcConfig c;
    c.horizon = 2;
    c.jit_functions = true;
    c.jit_working_directory = fs::current_path().string();
    const auto settings = makeBackendOptions(c);
    ASSERT_TRUE(settings.ok()) << settings.status().message;
    casadi::Dict function_options;
    for (const std::string key :
         {"jit", "compiler", "jit_cleanup", "jit_temp_suffix", "jit_options"})
      function_options[key] = settings.value().at(key);
    const auto model = HippoDynamics::create(testParams()).value();
    const HippoAllocator allocator;
    const auto problem =
        buildProblem(c, buildStepFunction(model, c.integration), allocator.matrix().inverse(),
                     HippoAllocator::forceFromThrottle(c.max_command));
    const auto &x = problem.expressions.at("x");
    const auto &online = problem.expressions.at("p");
    const auto &f = problem.expressions.at("f");
    const auto &g = problem.expressions.at("g");
    const auto multiplier = casadi::MX::sym("constraint_multiplier", g.numel());
    // 比较同一拉格朗日函数的二阶导数，非零乘子让动力学约束也贡献Hessian。
    const auto lagrangian = f + dot(multiplier, g);
    const casadi::MXVector inputs{x, online, multiplier};
    const casadi::MXVector outputs{f, g, gradient(f, x), jacobian(g, x), hessian(lagrangian, x)};
    const casadi::Function interpreted("interpreted_evaluation", inputs, outputs);
    const casadi::Function compiled("compiled_evaluation", inputs, outputs, function_options);
    auto cycle = startCycle(c);
    const auto parameters = packParameters(cycle, {}, c, {}).value();
    std::vector<double> plan(17 * c.horizon + 13, 0);
    for (int i = 0; i <= c.horizon; ++i)
    {
      std::copy_n(cycle.state.data(), 13, plan.begin() + 17 * i);
      plan[17 * i + 7] = 0.02;
      plan[17 * i + 8] = -0.01;
      plan[17 * i + 12] = 0.015;
      if (i < c.horizon)
        plan[17 * i + 13] = 0.3;
    }
    const casadi::DMVector values{plan, parameters, std::vector<double>(g.numel(), 0.01)};
    const auto a = interpreted(values), b = compiled(values);
    for (std::size_t block = 0; block < a.size(); ++block)
    {
      const auto left = a[block].get_elements(), right = b[block].get_elements();
      ASSERT_EQ(left.size(), right.size());
      for (std::size_t i = 0; i < left.size(); ++i)
        EXPECT_NEAR(left[i], right[i], 1e-10 + 1e-9 * std::abs(left[i]));
    }
    // 两个真实后端从相同零输入和相同初猜求解，再走各自的Eigen物理复核。
    auto jit = NonlinearMpc::create(model, c).value();
    c.jit_functions = false;
    auto original = NonlinearMpc::create(model, c).value();
    ASSERT_TRUE(jit.reset(cycle.task, {}, "JIT零输入").ok());
    ASSERT_TRUE(original.reset(cycle.task, {}, "原模式零输入").ok());
    const auto jit_result = jit.compute(cycle), original_result = original.compute(cycle);
    ASSERT_TRUE(jit_result.status.ok()) << jit_result.status.message;
    ASSERT_TRUE(original_result.status.ok()) << original_result.status.message;
    EXPECT_NEAR(jit_result.solver.objective, original_result.solver.objective, 1e-7);
    EXPECT_LT((wrenchVector(*jit_result.request) - wrenchVector(*original_result.request)).norm(),
              1e-7);
  }
  // 所有Function/后端已析构，源码、对象和动态库应一并清理。
  EXPECT_EQ(files(), before_files);
#endif
}

TEST(HippoNmpc, FailedJitConstructionCleansTemporaryFiles)
{
#ifndef __linux__
  GTEST_SKIP() << "编译求值首版使用Linux系统编译器";
#else
  namespace fs = std::filesystem;
  auto files = []
  {
    std::set<std::string> names;
    for (const auto &entry : fs::directory_iterator(fs::current_path()))
      names.insert(entry.path().filename().string());
    return names;
  };
  const auto before = files();
  NmpcConfig c;
  c.jit_functions = true;
  c.jit_working_directory = fs::current_path().string();
  NlpProblem problem;
  const auto x = casadi::MX::sym("x");
  const auto free = casadi::MX::sym("unbound_parameter");
  problem.expressions = {{"x", x}, {"f", sq(x) + free}};
  const auto bad = IpoptBackend::create(problem, c);
  EXPECT_FALSE(bad.ok()); // 缺少在线参数声明，构造失败不能静默回到原模式。
  EXPECT_EQ(files(), before);
#endif
}
} // namespace rov_control_core
