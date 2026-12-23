#pragma once

#include "rov_control_core/result.h"
#include <Eigen/Core>
#include <array>

namespace rov_control_core
{
// 物理桨按 T1…T8 排列。FRD 内力在前、力矩在后，力矩相对选定参考点。
using BodyWrench = Eigen::Matrix<double, 6, 1>;
using Auv2Forces = Eigen::Matrix<double, 8, 1>;
using Auv2Matrix = Eigen::Matrix<double, 6, 8>;

struct Auv2Thruster
{
  Eigen::Vector3d position_frd_m = Eigen::Vector3d::Zero(); // 筒心 O 到桨中心
  Eigen::Vector3d axis_frd = Eigen::Vector3d::Zero();       // 正推产生的艇体受力方向
  double min_N = 0.0;
  double max_N = 0.0; // 失效桨的两个边界均置零
};

struct Auv2Geometry
{
  std::array<Auv2Thruster, 8> thrusters;
  Eigen::Vector3d reference_frd_m = Eigen::Vector3d::Zero(); // O 到参考点
  // 每轴的代表性误差。除以它后才能比较 N 和 N·m，数值越小该轴优先级越高。
  BodyWrench error_scale = BodyWrench::Ones();
};

struct Auv2Allocation
{
  Auv2Forces forces_N = Auv2Forces::Zero();
  BodyWrench achieved = BodyWrench::Zero();
  BodyWrench residual = BodyWrench::Zero(); // 请求减去实际可实现值，供后续积分抗饱和使用
  std::array<bool, 8> at_bound{};
  int rank = 0; // 除去失效桨后几何映射的秩，不能代替带限幅的可达性判断
  int iterations = 0;
};

// 只计算物理推力，不涉及电机槽位、PWM、转向补偿、通信或解锁。
class Auv2Allocator
{
public:
  static Result<Auv2Allocator> create(const Auv2Geometry &geometry);
  Result<Auv2Allocation> allocate(const BodyWrench &request) const;
  const Auv2Matrix &matrix() const
  {
    return matrix_;
  }
  int rank() const
  {
    return rank_;
  }

private:
  Auv2Allocator() = default;
  Auv2Matrix matrix_ = Auv2Matrix::Zero();
  Auv2Matrix scaled_ = Auv2Matrix::Zero();
  Eigen::Matrix<double, 8, 6> inverse_ = Eigen::Matrix<double, 8, 6>::Zero();
  BodyWrench scale_ = BodyWrench::Ones();
  Auv2Forces lower_ = Auv2Forces::Zero();
  Auv2Forces upper_ = Auv2Forces::Zero();
  int rank_ = 0;
};
} // namespace rov_control_core
