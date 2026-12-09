#pragma once

#include "rov_control_core/types.h"
#include <cstddef>
#include <vector>

namespace rov_control_core
{
// NMPC 与显示共用一个只读时间参考。时间单位为 s，相对于本次任务起点。
class TimedReference
{
public:
  virtual ~TimedReference() = default;
  virtual Result<ReferenceSample> sample(double time) const = 0;
  virtual double duration() const = 0;

  // 写入 count 个等间隔参考，越过终点时由具体轨迹定义保持方式。
  // 调用方预分配 out；任一时刻非法时保持原数组，避免提交不完整的控制窗口。
  Status sampleHorizon(double time, double timeStep, std::size_t count,
                       std::vector<ReferenceSample> &out) const;
};
} // namespace rov_control_core
