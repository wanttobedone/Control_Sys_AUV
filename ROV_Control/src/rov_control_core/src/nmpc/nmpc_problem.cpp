#include "rov_control_core/nmpc/nmpc_problem.h"
#include <cmath>

namespace rov_control_core
{
using casadi::DM;
using casadi::MX;
using casadi::Slice;
using casadi::SX;
namespace
{
// CasADi 和 Eigen 均按列存储。显式传入行列数，避免惯量和分配矩阵转置。
template <class Derived> DM constant(const Eigen::MatrixBase<Derived> &value)
{
  const Eigen::MatrixXd dense = value;
  return reshape(DM(std::vector<double>(dense.data(), dense.data() + dense.size())), dense.rows(),
                 dense.cols());
}

// 只在低于模型允许范数的试探区保护分母。有效姿态直接按实际范数归一化。
template <class Expr> Expr unitQuaternion(const Expr &q, double minimum)
{
  return q / sqrt(fmax(dot(q, q), minimum * minimum));
}

// Hamilton wxyz。对单位四元数，R(q)v = v + 2*qv × (qv × v + qw*v)。
template <class Expr> Expr rotate(const Expr &q, const Expr &v)
{
  const Expr axis = q(Slice(1, 4));
  return v + 2 * cross(axis, cross(axis, v) + q(0) * v);
}

casadi::Function buildDerivative(const HippoDynamics &model)
{
  const auto &p = model.params();
  const SX x = SX::sym("state", 13), u = SX::sym("wrench", 4);
  const SX raw = x(Slice(3, 7)), v = x(Slice(7, 10)), w = x(Slice(10, 13));
  const SX q = unitQuaternion(raw, model.quaternionSettings().min_norm);
  const SX inverse = SX::vertcat({q(0), -q(Slice(1, 4))});
  const SX up_B = rotate(inverse, SX::vertcat({0, 0, 1}));
  const SX linear_momentum = SX(constant(p.added_mass_linear_kg)) * v;
  const SX angular_momentum = SX(constant(p.added_mass_angular_kgm2)) * w;
  const SX offset = SX(constant(p.buoyancy_center_B_m));
  // 水动力插件的附加质量只参与速度耦合；基体加速度使用自身质量和惯量。
  const SX force = SX::vertcat({u(0), 0, 0}) - SX(constant(p.linear_damping_Ns_per_m)) * v -
                   cross(linear_momentum, w) +
                   (p.buoyancy_force_N - p.mass_kg * p.gravity_mps2) * up_B;
  const SX torque = u(Slice(1, 4)) - SX(constant(p.angular_damping_Nms_per_rad)) * w -
                    cross(linear_momentum, v) - cross(angular_momentum, w) +
                    cross(offset, p.buoyancy_force_N * up_B);
  const SX rigid_momentum = mtimes(SX(constant(p.inertia_B_kgm2)), w);
  const SX dw = mtimes(SX(constant(p.inertia_B_kgm2.inverse())), torque - cross(w, rigid_momentum));
  const SX xyz = raw(Slice(1, 4));
  const SX dq = 0.5 * SX::vertcat({-dot(xyz, w), raw(0) * w + cross(xyz, w)});
  const SX height = x(2) + rotate(q, offset)(2);
  return casadi::Function("dynamics", {x, u},
                          {SX::vertcat({rotate(q, v), dq, force / p.mass_kg - cross(w, v), dw}),
                           p.full_submergence_z_W_m - height});
}

MX trackingCost(const MX &x, const MX &ref, const NmpcConfig &c)
{
  // 周期参考顺序 p_xy、v_xy、q_wxyz、omega_B；所有尺度只在这里用于无量纲化。
  const MX q = unitQuaternion(MX(x(Slice(3, 7))), 1e-12);
  const MX velocity_W = rotate(q, MX(x(Slice(7, 10))));
  const MX position_error = (x(Slice(0, 2)) - ref(Slice(0, 2))) / c.tracking_scale[0];
  const MX speed_error = (velocity_W(Slice(0, 2)) - ref(Slice(2, 4))) / c.tracking_scale[1];
  const MX agreement = dot(q, ref(Slice(4, 8)));
  const double half_angle = std::sin(0.5 * c.tracking_scale[2]);
  // 将参考机体系下的角速度先转到世界，再转回候选机体系。固定姿态任务该向量为零。
  const MX conjugate = MX::vertcat({q(0), -q(Slice(1, 4))});
  const MX desired_W = rotate(MX(ref(Slice(4, 8))), MX(ref(Slice(8, 11))));
  const MX angular_error = (x(Slice(10, 13)) - rotate(conjugate, desired_W)) / c.tracking_scale[3];
  return c.tracking_weight[0] * dot(position_error, position_error) +
         c.tracking_weight[1] * dot(speed_error, speed_error) +
         c.tracking_weight[2] * (1 - agreement * agreement) / (half_angle * half_angle) +
         c.tracking_weight[3] * dot(angular_error, angular_error);
}
} // namespace

Eigen::Vector4d wrenchVector(const ControlInput &input)
{
  return {input.force_x_N, input.torque_B_Nm.x(), input.torque_B_Nm.y(), input.torque_B_Nm.z()};
}
ControlInput controlFromVector(const Eigen::Vector4d &value)
{
  return {value[0], value.tail<3>()};
}
Status validateConfig(const NmpcConfig &c)
{
  // 上界来自打包索引 17*N+13 的可表示范围。积分器独立检查周期和子步数。
  if (c.horizon <= 0 || c.horizon > (std::numeric_limits<int>::max() - 13) / 17 ||
      c.max_iterations <= 0 || !std::isfinite(c.cpu_budget_s) || c.cpu_budget_s <= 0 ||
      !std::isfinite(c.solver_tolerance) || c.solver_tolerance <= 0 ||
      !std::isfinite(c.force_tolerance_N) || c.force_tolerance_N <= 0 ||
      !std::isfinite(c.terminal_weight) || c.terminal_weight < 0)
  {
    return {ErrorCode::INVALID_LIMITS, "时域、求解预算、终端权重或容差无效"};
  }
  for (const auto *scales :
       {&c.tracking_scale, &c.input_scale, &c.change_scale, &c.defect_tolerance})
  {
    if (!scales->allFinite() || scales->minCoeff() <= 0)
    {
      return {ErrorCode::INVALID_LIMITS, "所有归一化尺度和缺陷容差必须为有限正数"};
    }
  }
  for (const auto *weights : {&c.tracking_weight, &c.input_weight, &c.change_weight})
  {
    if (!weights->allFinite() || weights->minCoeff() < 0)
    {
      return {ErrorCode::INVALID_LIMITS, "权重必须为非负有限数"};
    }
  }
  if (c.tracking_scale[2] > std::acos(-1.0))
  {
    return {ErrorCode::INVALID_LIMITS, "姿态尺度范围为 (0,pi] rad"};
  }
  return HippoAllocator::validateMaxCommand(c.max_command);
}

casadi::Function buildStepFunction(const HippoDynamics &model, const IntegrationSettings &settings)
{
  const auto rhs = buildDerivative(model);
  const double h = settings.sample_period_s / settings.substeps;
  const double minimum = model.quaternionSettings().min_norm;
  const SX x = SX::sym("start", 13), u = SX::sym("held_input", 4);
  // 一个子步建一次表达式；所有四个阶段及子步终点都保留浸没余量[m]。
  auto stage = [&](const SX &state) { return rhs(casadi::SXVector{state, u}); };
  const auto a = stage(x), b = stage(x + h / 2 * a[0]), c = stage(x + h / 2 * b[0]),
             d = stage(x + h * c[0]);
  SX end = x + h / 6 * (a[0] + 2 * b[0] + 2 * c[0] + d[0]);
  end(Slice(3, 7)) = unitQuaternion(SX(end(Slice(3, 7))), minimum);
  const auto substep = casadi::Function(
      "rk4_substep", {x, u}, {end, SX::vertcat({a[1], b[1], c[1], d[1], stage(end)[1]})});
  const MX start = MX::sym("x", 13), held = MX::sym("u", 4);
  MX state = start;
  state(Slice(3, 7)) = unitQuaternion(MX(start(Slice(3, 7))), minimum);
  std::vector<MX> margins;
  for (std::size_t j = 0; j < settings.substeps; ++j)
  {
    const auto result = substep(casadi::MXVector{state, held});
    state = result[0];
    margins.push_back(result[1]);
  }
  return casadi::Function("hippo_step", {start, held}, {state, MX::vertcat(margins)});
}

NlpProblem buildProblem(const NmpcConfig &c, const casadi::Function &step,
                        const Eigen::Matrix4d &inverse, double limit)
{
  NlpProblem out;
  // z 为候选轨迹：每段占 13 个状态 + 4 个输入，最后单独存一个13维状态。
  // p 为本轮已知数：13 个反馈 + 4 个历史输入，随后每个节点取11个参考分量。
  const MX z = MX::sym("plan", 17 * c.horizon + 13);
  const MX p = MX::sym("online", 17 + 11 * (c.horizon + 1));
  std::vector<MX> rows;
  auto constrain = [&](const MX &value, double lo, double hi)
  {
    rows.push_back(value);
    out.lower.insert(out.lower.end(), value.numel(), lo);
    out.upper.insert(out.upper.end(), value.numel(), hi);
  };
  constrain(z(Slice(0, 13)) - p(Slice(0, 13)), 0, 0);
  MX previous = p(Slice(13, 17)), cost = 0;
  for (int i = 0; i <= c.horizon; ++i)
  {
    const int offset = 17 * i, reference = 17 + 11 * i;
    const MX x = z(Slice(offset, offset + 13));
    const MX tracking = trackingCost(x, p(Slice(reference, reference + 11)), c);
    if (i == c.horizon)
    {
      cost += c.terminal_weight * tracking;
      break;
    }
    const MX u = z(Slice(offset + 13, offset + 17));
    // input/change 是逐通道尺度。先除尺度、再平方乘权重，各项相加后无量纲。
    const MX amplitude = u / MX(constant(c.input_scale));
    const MX change = (u - previous) / MX(constant(c.change_scale));
    cost += tracking + dot(MX(constant(c.input_weight)), amplitude * amplitude) +
            dot(MX(constant(c.change_weight)), change * change);
    previous = u;
    const auto predicted = step(casadi::MXVector{x, u});
    // 三组硬约束依次为下一状态接续、四台桨的可实现范围、各子步完全浸没。
    constrain(z(Slice(offset + 17, offset + 30)) - predicted[0], 0, 0);
    constrain(mtimes(MX(constant(inverse)), u), -limit, limit);
    constrain(predicted[1], 0, std::numeric_limits<double>::infinity());
  }
  out.expressions = {{"x", z}, {"p", p}, {"f", cost}, {"g", MX::vertcat(rows)}};
  return out;
}

Result<std::vector<double>> packParameters(const CycleInput &cycle, const ControlInput &previous,
                                           const NmpcConfig &config,
                                           const QuaternionSettings &checks)
{
  using Packed = Result<std::vector<double>>;
  if (!std::isfinite(cycle.time_s) || !cycle.state.allFinite() ||
      !wrenchVector(previous).allFinite() ||
      cycle.reference.size() != std::size_t(config.horizon) + 1)
  {
    return Packed::failure(ErrorCode::INVALID_ARGUMENT, "周期时间、反馈、历史输入或参考长度无效");
  }
  const double norm = cycle.state.segment<4>(3).norm();
  if (std::abs(norm - 1) > checks.norm_tolerance || norm <= checks.min_norm)
  {
    return Packed::failure(ErrorCode::INVALID_QUATERNION, "反馈四元数无效");
  }
  std::vector<double> p(cycle.state.data(), cycle.state.data() + 13);
  const auto applied = wrenchVector(previous);
  p.insert(p.end(), applied.data(), applied.data() + 4);
  for (std::size_t i = 0; i < cycle.reference.size(); ++i)
  {
    const auto &r = cycle.reference[i];
    const double time = cycle.time_s + i * config.integration.sample_period_s;
    const double length = r.q_WB_des.norm();
    if (!std::isfinite(r.t_from_start_s) || std::abs(r.t_from_start_s - time) > 1e-8 ||
        !r.p_W.allFinite() || !r.v_W.allFinite() || !r.omega_B_des.allFinite() ||
        !std::isfinite(length) || std::abs(length - 1) > checks.norm_tolerance ||
        length <= checks.min_norm)
    {
      return Packed::failure(ErrorCode::INVALID_ARGUMENT,
                             "参考时刻/状态无效，节点 " + std::to_string(i));
    }
    const Eigen::Quaterniond q = r.q_WB_des.normalized();
    p.insert(p.end(), {r.p_W.x(), r.p_W.y(), r.v_W.x(), r.v_W.y(), q.w(), q.x(), q.y(), q.z(),
                       r.omega_B_des.x(), r.omega_B_des.y(), r.omega_B_des.z()});
  }
  return Packed::success(std::move(p));
}
} // namespace rov_control_core
