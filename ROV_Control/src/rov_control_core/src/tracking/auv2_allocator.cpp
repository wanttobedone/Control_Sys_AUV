#include "rov_control_core/tracking/auv2_allocator.h"
#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <algorithm>
#include <cmath>

namespace rov_control_core
{
namespace
{
using Decomposition = Eigen::JacobiSVD<Auv2Matrix>;

// 对秩亏子问题也有定义。始终保留 8 列，将受约束列置零，避免重排 T1…T8。
void factor(Decomposition &svd, const Auv2Matrix &matrix)
{
  svd.compute(matrix, Eigen::ComputeFullU | Eigen::ComputeFullV);
  svd.setThreshold(1e-10);
}
} // namespace

Result<Auv2Allocator> Auv2Allocator::create(const Auv2Geometry &geometry)
{
  using Build = Result<Auv2Allocator>;
  if (!geometry.reference_frd_m.allFinite() || !geometry.error_scale.allFinite() ||
      (geometry.error_scale.array() <= 0.0).any())
  {
    return Build::failure(ErrorCode::INVALID_ARGUMENT, "参考点须有限，六轴误差尺度须为正");
  }
  Auv2Allocator out;
  out.scale_ = geometry.error_scale;
  for (int i = 0; i < 8; ++i)
  {
    const auto &t = geometry.thrusters[static_cast<std::size_t>(i)];
    const std::string label = "T" + std::to_string(i + 1);
    if (!t.position_frd_m.allFinite() || !t.axis_frd.allFinite() ||
        std::abs(t.axis_frd.norm() - 1.0) > 1e-5)
    {
      return Build::failure(ErrorCode::INVALID_ARGUMENT, label + " 位置或正推单位向量无效");
    }
    if (!std::isfinite(t.min_N) || !std::isfinite(t.max_N) || t.min_N > 0.0 || t.max_N < 0.0)
    {
      return Build::failure(ErrorCode::INVALID_BOUNDS, label + " 的推力范围必须有限且包含零");
    }

    // 单位推力列为 [d; r×d]，其中 r 从当前力矩参考点指向桨中心。
    const Eigen::Vector3d arm = t.position_frd_m - geometry.reference_frd_m;
    const Eigen::Vector3d axis = t.axis_frd.normalized();
    out.matrix_.col(i).head<3>() = axis;
    out.matrix_.col(i).tail<3>() = arm.cross(axis);
    out.lower_(i) = t.min_N;
    out.upper_(i) = t.max_N;
    if (t.min_N != t.max_N)
    {
      out.scaled_.col(i) = out.matrix_.col(i).cwiseQuotient(out.scale_);
    }
  }
  if (!out.matrix_.allFinite() || !out.scaled_.allFinite())
  {
    return Build::failure(ErrorCode::NUMERICAL_RANGE, "几何矩阵超出数值范围");
  }
  if (!std::isfinite(out.scaled_.squaredNorm()))
  {
    return Build::failure(ErrorCode::NUMERICAL_RANGE, "加权几何矩阵量级过大");
  }
  Decomposition svd;
  factor(svd, out.scaled_);
  out.rank_ = static_cast<int>(svd.rank());
  out.inverse_ = svd.solve(Eigen::Matrix<double, 6, 6>::Identity());
  if (out.rank_ == 0 || !out.inverse_.allFinite())
  {
    return Build::failure(ErrorCode::INVALID_ARGUMENT, "没有可用推进器或几何不可解");
  }
  return Build::success(out);
}

Result<Auv2Allocation> Auv2Allocator::allocate(const BodyWrench &request) const
{
  using Output = Result<Auv2Allocation>;
  const BodyWrench target = request.cwiseQuotient(scale_);
  if (!target.allFinite())
  {
    return Output::failure(ErrorCode::NON_FINITE, "目标力和力矩必须有限");
  }

  // 若下方容差计算溢出，比较梯度时会把任何残差都误认为合格。
  const double gradient_scale = scaled_.norm() * target.norm();
  if (!std::isfinite(gradient_scale))
  {
    return Output::failure(ErrorCode::NUMERICAL_RANGE, "请求超出可核对的数值范围");
  }
  const double tolerance = 1e-10 * std::max(1.0, gradient_scale);

  // 有界最小二乘：每次在自由桨上求最小二乘解，从可行的零推力开始，
  // 走到最先碰到的边界。梯度指向可行域内时重新释放该桨，不能只裁一次。
  enum class Bound
  {
    Free,
    Lower,
    Upper,
    Disabled
  };
  std::array<Bound, 8> active{};
  Auv2Forces f = Auv2Forces::Zero();
  for (std::size_t i = 0; i < active.size(); ++i)
  {
    if (lower_(i) == upper_(i))
    {
      active[i] = Bound::Disabled;
    }
  }

  for (int iteration = 1; iteration <= 128; ++iteration)
  {
    Auv2Forces trial;
    if (iteration == 1)
    {
      trial = inverse_ * target;
    }
    else
    {
      // 扣除已经固定在上下界的推力，只用余下列拟合剩余请求。
      Auv2Matrix free_matrix = scaled_;
      Auv2Forces fixed = Auv2Forces::Zero();
      for (std::size_t i = 0; i < active.size(); ++i)
      {
        if (active[i] != Bound::Free)
        {
          free_matrix.col(i).setZero();
          fixed(i) = f(i);
        }
      }
      Decomposition svd;
      factor(svd, free_matrix);
      trial = fixed + svd.solve(target - scaled_ * fixed);
    }
    if (!trial.allFinite())
    {
      return Output::failure(ErrorCode::NUMERICAL_RANGE, "推力求解溢出");
    }

    double step = 1.0;
    std::size_t hit = active.size();
    Bound side = Bound::Free;
    for (std::size_t i = 0; i < active.size(); ++i)
    {
      if (active[i] != Bound::Free)
      {
        trial(i) = f(i);
        continue;
      }
      const bool low = trial(i) < lower_(i);
      if (!low && trial(i) <= upper_(i))
      {
        continue;
      }
      const double edge = low ? lower_(i) : upper_(i);
      const double fraction = (edge - f(i)) / (trial(i) - f(i));
      if (fraction <= step)
      {
        hit = i;
        step = std::max(0.0, fraction);
        side = low ? Bound::Lower : Bound::Upper;
      }
    }
    f = (f + step * (trial - f)).cwiseMax(lower_).cwiseMin(upper_);
    if (hit < active.size())
    {
      active[hit] = side;
      f(hit) = side == Bound::Lower ? lower_(hit) : upper_(hit);
      continue;
    }

    // 目标函数为 1/2 ||scaled * f - target||²。下界处梯度应非负，上界处应非正。
    const Auv2Forces gradient = scaled_.transpose() * (scaled_ * f - target);
    if (!gradient.allFinite())
    {
      return Output::failure(ErrorCode::NUMERICAL_RANGE, "推力梯度超出数值范围");
    }
    std::size_t release = active.size();
    double worst = tolerance;
    for (std::size_t i = 0; i < active.size(); ++i)
    {
      const double violation = active[i] == Bound::Lower   ? -gradient(i)
                               : active[i] == Bound::Upper ? gradient(i)
                                                           : 0.0;
      if (violation > worst)
      {
        release = i;
        worst = violation;
      }
    }
    if (release < active.size())
    {
      active[release] = Bound::Free;
      continue;
    }

    Auv2Allocation result;
    result.rank = rank_;
    result.iterations = iteration;
    result.forces_N = f;
    result.achieved = matrix_ * f;
    result.residual = request - result.achieved;
    if (!result.residual.allFinite())
    {
      return Output::failure(ErrorCode::NUMERICAL_RANGE, "输出合力超出数值范围");
    }
    for (std::size_t i = 0; i < active.size(); ++i)
    {
      // 从最终的物理推力再检查一次可行方向上的偏导。禁用桨两个方向都不可行。
      if (f(i) < lower_(i) || f(i) > upper_(i) || (f(i) > lower_(i) && gradient(i) > tolerance) ||
          (f(i) < upper_(i) && gradient(i) < -tolerance))
      {
        return Output::failure(ErrorCode::NUMERICAL_RANGE, "最终推力或一阶最优条件不满足");
      }
      result.at_bound[i] = (f(i) - lower_(i) <= 1e-9 || upper_(i) - f(i) <= 1e-9);
    }
    return Output::success(result);
  }
  return Output::failure(ErrorCode::NUMERICAL_RANGE, "有界推力分配未收敛");
}
} // namespace rov_control_core
