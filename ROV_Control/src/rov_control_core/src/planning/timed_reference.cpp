#include "rov_control_core/planning/timed_reference.h"
#include <cmath>

namespace rov_control_core
{
Status TimedReference::sampleHorizon(double time, double timeStep, std::size_t count,
                                     std::vector<ReferenceSample> &out) const
{
  // 1. 调用者提前设置数组 size，控制循环中不反复申请和释放内存。
  if (!std::isfinite(time) || !std::isfinite(timeStep) || timeStep <= 0.0 || count == 0)
  {
    return {ErrorCode::INVALID_SAMPLING, "未来采样需要有限起始时间、正间隔和非零点数"};
  }
  if (out.size() < count)
  {
    return {ErrorCode::BUFFER_TOO_SMALL, "请先为未来参考数组设置足够的 size"};
  }

  // 2. 第一遍只检查，不写 out，保证中途失败不会留下半段新、半段旧参考。
  // fma(i, dt, t) 计算 t+i*dt，并减少一次中间舍入。
  double previousTime = time;
  for (std::size_t i = 0; i < count; ++i)
  {
    double sampleTime = std::fma(static_cast<double>(i), timeStep, time);
    if (!std::isfinite(sampleTime) || (i > 0 && sampleTime <= previousTime))
    {
      // 绝对数值过大时，t+dt 可能仍等于 t；这种时序不能交给 MPC 使用。
      return {ErrorCode::INVALID_SAMPLING, "未来采样时间溢出或无法以当前精度递增"};
    }

    Result<ReferenceSample> sampleResult = sample(sampleTime);
    if (!sampleResult.ok())
    {
      return sampleResult.status();
    }
    previousTime = sampleTime;
  }

  // 3. 全部通过后再写入前 count 个元素，数组后面的元素保持原值。
  // 两遍计算的代价是重复计算轨迹参考，不需要额外的临时数组。
  for (std::size_t i = 0; i < count; ++i)
  {
    double sampleTime = std::fma(static_cast<double>(i), timeStep, time);
    Result<ReferenceSample> sampleResult = sample(sampleTime);
    out[i] = sampleResult.value();
  }

  return {};
}
} // namespace rov_control_core
