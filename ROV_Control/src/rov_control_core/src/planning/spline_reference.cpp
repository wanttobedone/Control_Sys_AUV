#include "rov_control_core/planning/spline_reference.h"
#include "rov_control_core/planning/workspace_bounds.h"
#include <algorithm>
#include <cmath>

namespace rov_control_core
{
Result<SplineReference> SplineReference::create(const LinePath &line, const WorkspaceBounds &bounds,
                                                const MotionLimits &limits, double offsetRatio,
                                                double yawRateLimit)
{
  const auto valid = validateBounds(bounds);
  if (!valid.ok())
  {
    return Result<SplineReference>::failure(valid.code, valid.message);
  }
  if (line.startPosition().z() != line.goalPosition().z() || !std::isfinite(offsetRatio) ||
      offsetRatio <= 0.0 || !std::isfinite(yawRateLimit) || yawRateLimit <= 0.0)
  {
    return Result<SplineReference>::failure(ErrorCode::INVALID_ARGUMENT,
                                            "固定 S 弯需要水平端点、正的偏移比与偏航速度限制");
  }
  for (double limit : {limits.v_max_mps, limits.a_max_mps2, limits.min_duration_s,
                       limits.j_max_mps3.value_or(1.0)})
  {
    if (!std::isfinite(limit) || limit <= 0.0)
    {
      return Result<SplineReference>::failure(ErrorCode::INVALID_LIMITS,
                                              "样条运动限制必须为有限正数");
    }
  }

  SplineReference curve;
  curve.forward_ = line.direction();
  const Eigen::Vector3d left(-curve.forward_.y(), curve.forward_.x(), 0.0);
  const Eigen::Vector3d chord = line.goalPosition() - line.startPosition();
  const Eigen::Vector3d offset = left * (line.length() * offsetRatio);
  const auto &start = line.startPosition();
  const auto &goal = line.goalPosition();
  curve.points_ = {start,
                   start,
                   start,
                   start + 0.18 * chord,
                   start + 0.32 * chord + offset,
                   start + 0.68 * chord - offset,
                   start + 0.82 * chord,
                   goal,
                   goal,
                   goal};
  for (const auto &point : curve.points_)
  {
    if (!contains(bounds, point))
    {
      return Result<SplineReference>::failure(ErrorCode::OUTSIDE_WORKSPACE,
                                              "S 弯控制点越出活动盒，无法签发该参考");
    }
  }

  // 均匀样条的速度/加速度/jerk分别是相邻一/二/三阶差分除以节点间隔的相应次方。
  // 导数曲线位于对应导数控制点的凸包，控制点范数的最大值给出保守上界。
  double spacing = limits.min_duration_s / 7.0;
  double secondMax = 0.0;
  for (std::size_t i = 1; i < curve.points_.size(); ++i)
  {
    const Eigen::Vector3d d = curve.points_[i] - curve.points_[i - 1];
    spacing = std::max(spacing, d.norm() / limits.v_max_mps);
    if (i >= 2)
    {
      const Eigen::Vector3d prev = curve.points_[i - 1] - curve.points_[i - 2];
      const Eigen::Vector3d second = d - prev;
      secondMax = std::max(secondMax, second.norm());
      if (i >= 3 && limits.j_max_mps3)
      {
        const Eigen::Vector3d older = curve.points_[i - 2] - curve.points_[i - 3];
        spacing = std::max(spacing, std::cbrt((second - prev + older).norm() / *limits.j_max_mps3));
      }
    }
  }
  spacing = std::max(spacing, std::sqrt(secondMax / limits.a_max_mps2));
  // 首末段沿弦直行。内五段的前向一阶差分至少为 0.14L，除边缘零差分外，
  // 非零项权重之和至少为 1/2，因此 |dp/du| >= 0.07L，|d航向/dt| <= |p''|/(0.07L*间隔)。
  spacing = std::max(spacing, secondMax / (0.07 * line.length() * yawRateLimit));
  curve.interval_s_ = spacing;
  if (!std::isfinite(curve.duration()) || spacing <= 0.0)
  {
    return Result<SplineReference>::failure(ErrorCode::NUMERICAL_RANGE, "样条时间尺度不可表示");
  }
  for (std::size_t i = 0; i < 7; ++i)
  {
    curve.arc_m_[i + 1] = curve.arc_m_[i] + curve.arcLength(i, 1.0);
  }
  if (!std::isfinite(curve.arc_m_.back()))
  {
    return Result<SplineReference>::failure(ErrorCode::NUMERICAL_RANGE, "累计弧长超出数值范围");
  }
  return Result<SplineReference>::success(curve);
}

double SplineReference::duration() const
{
  return 7.0 * interval_s_;
}

SplineReference::SpanValue SplineReference::evaluate(std::size_t i, double u) const
{
  // 段内参数 u 从 0 到 1。用相邻控制点之差写均匀三次基函数，避免对大坐标求差分导数。
  const auto &p = points_;
  const Eigen::Vector3d a = p[i + 1] - p[i];
  const Eigen::Vector3d b = p[i + 2] - p[i + 1];
  const Eigen::Vector3d c = p[i + 3] - p[i + 2];
  const double v = 1.0 - u;
  SpanValue value;
  value.position = p[i + 1] - (v * v * v / 6.0) * a +
                   ((1.0 + 3.0 * u + 3.0 * u * u - 2.0 * u * u * u) / 6.0) * b +
                   (u * u * u / 6.0) * c;
  value.first = (0.5 * v * v) * a + (0.5 + u * v) * b + (0.5 * u * u) * c;
  value.second = v * (b - a) + u * (c - b);
  return value;
}

double SplineReference::arcLength(std::size_t span, double u) const
{
  // 对 |dp/du| 用五点 Gauss-Legendre 积分，区间由 [-1,1] 映射到 [0,u]。
  // 弧长供记录；位置、速度和偏航都直接由解析导数计算。
  constexpr double nodes[] = {-0.906179845938664, -0.538469310105683, 0, 0.538469310105683,
                              0.906179845938664};
  constexpr double weights[] = {0.236926885056189, 0.478628670499366, 0.568888888888889,
                                0.478628670499366, 0.236926885056189};
  double sum = 0.0;
  for (std::size_t j = 0; j < 5; ++j)
  {
    sum += weights[j] * evaluate(span, 0.5 * u * (1.0 + nodes[j])).first.norm();
  }
  return 0.5 * u * sum;
}

Result<ReferenceSample> SplineReference::sample(double time) const
{
  if (!std::isfinite(time))
  {
    return Result<ReferenceSample>::failure(ErrorCode::INVALID_SAMPLING, "样条时间必须有限");
  }
  ReferenceSample out;
  out.t_from_start_s = time;
  Eigen::Vector3d tangent = forward_;
  if (time <= 0.0)
  {
    out.p_W = points_.front();
  }
  else if (time >= duration())
  {
    out.p_W = points_.back();
    out.s_m = arc_m_.back();
  }
  else
  {
    const double phase = time / interval_s_;
    const std::size_t i = std::min(static_cast<std::size_t>(phase), std::size_t{6});
    const double u = std::clamp(phase - static_cast<double>(i), 0.0, 1.0);
    const auto value = evaluate(i, u);
    out.p_W = value.position;
    out.v_W = value.first / interval_s_;
    out.a_W = value.second / interval_s_ / interval_s_;
    out.s_m = arc_m_[i] + arcLength(i, u);
    out.v_s_mps = out.v_W.norm();
    // 首末段的切向由几何确定，即使速度已非常接近零也无需除以它。
    if (i > 0 && i < 6)
    {
      tangent = value.first.normalized();
      out.omega_B_des.z() = (tangent.x() * out.a_W.y() - tangent.y() * out.a_W.x()) / out.v_s_mps;
    }
    out.a_s_mps2 = tangent.dot(out.a_W);
  }
  const double yaw = std::atan2(tangent.y(), tangent.x());
  out.q_WB_des = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ());
  if (!out.p_W.allFinite() || !out.v_W.allFinite() || !out.a_W.allFinite() ||
      !out.omega_B_des.allFinite() || !out.q_WB_des.coeffs().allFinite() ||
      !std::isfinite(out.v_s_mps) || !std::isfinite(out.a_s_mps2) || !std::isfinite(out.s_m))
  {
    return Result<ReferenceSample>::failure(ErrorCode::NUMERICAL_RANGE, "样条采样或切线航向超出数值范围");
  }
  return Result<ReferenceSample>::success(out);
}
} // namespace rov_control_core
