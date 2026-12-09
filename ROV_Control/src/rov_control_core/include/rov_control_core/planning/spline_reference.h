#pragma once

#include "rov_control_core/planning/line_path.h"
#include "rov_control_core/planning/timed_reference.h"
#include <array>

namespace rov_control_core
{
// 批次 A 的固定水平 S 弯。十个等时间隔的控制点产生七段三次 B 样条。
// 使用 map 坐标；首尾各三个重合点，静止进出。该工厂只用于无障碍曲线实验。
class SplineReference : public TimedReference
{
public:
  // offsetRatio 是横向控制点偏移 / 起终点距离；yawRateLimit 单位 rad/s。
  // 在凸活动盒内构形，并按运动限制选节点间隔。上层负责校验当前起步状态。
  static Result<SplineReference> create(const LinePath &line, const WorkspaceBounds &bounds,
                                        const MotionLimits &limits, double offsetRatio,
                                        double yawRateLimit);
  Result<ReferenceSample> sample(double time) const override;
  double duration() const override;

private:
  SplineReference() = default;
  struct SpanValue
  {
    Eigen::Vector3d position, first, second; // 位置及对无量纲段内参数 u 的导数
  };
  SpanValue evaluate(std::size_t span, double u) const;
  double arcLength(std::size_t span, double u) const;

  std::array<Eigen::Vector3d, 10> points_;
  std::array<double, 8> arc_m_{}; // 各段起点和最终点的累计弧长 [m]
  Eigen::Vector3d forward_;       // 静止起终点的航向取相邻运动段的极限
  double interval_s_ = 0.0;
};
} // namespace rov_control_core
