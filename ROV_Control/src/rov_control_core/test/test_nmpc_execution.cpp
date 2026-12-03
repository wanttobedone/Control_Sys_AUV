/** 执行层正式回归。用无阻尼单位质量解析解，检查时间错位而非重复实现积分器。 */
#include "rov_control_core/nmpc/execution_timing.h"
#include <gtest/gtest.h>

namespace rov_control_core
{
namespace
{
HippoDynamics unitModel()
{
  HippoModelParams p;
  p.mass_kg = 1;
  p.inertia_B_kgm2.setIdentity();
  p.gravity_mps2 = 9.81;
  p.buoyancy_force_N = 9.81; // 抵消重力，保持合法物理参数；水平解析解不变。
  return HippoDynamics::create(p).value();
}
AuvCtrlStateVector initial()
{
  AuvCtrlStateVector x = AuvCtrlStateVector::Zero();
  x[2] = -0.5;
  x[3] = 1;
  return x;
}
SubmissionContext submission()
{
  SubmissionContext c;
  c.task = c.result_task = 7;
  c.cycle = c.result_cycle = 3;
  c.apply_stamp_ns = c.check_stamp_ns = 4550000000;
  c.compute_ms = 38;
  c.planned = c.observed = initial();
  c.allocation = HippoAllocator(0.4).allocate(0.34, Eigen::Vector3d::Zero()).value();
  c.force_limit_N = HippoAllocator::forceFromThrottle(0.4);
  c.force_tolerance_N = 1e-6;
  return c;
}
} // namespace
TEST(NmpcExecution, SplitsAtActualInputChange)
{
  std::deque<AppliedInputSample> history{{0, {1, Eigen::Vector3d::Zero()}, "已发布估计"},
                                         {20000000, {3, Eigen::Vector3d::Zero()}, "已发布估计"}};
  const auto result =
      predictAtApplyTime(unitModel(), initial(), 0, history, 50000000, 0.07, 0.0125);
  ASSERT_TRUE(result.ok()) << result.status().message;
  // 前20ms a=1，后30ms a=3，末速度0.11m/s，位移0.0002+0.0006+0.00135m。
  EXPECT_NEAR(result.value().state[7], 0.11, 1e-12);
  EXPECT_NEAR(result.value().state[0], 0.00215, 1e-12);
}
TEST(NmpcExecution, RejectsMissingHistoryAndLongPrediction)
{
  auto model = unitModel();
  std::deque<AppliedInputSample> history{{1, {}, "零输入"}};
  EXPECT_FALSE(predictAtApplyTime(model, initial(), 0, history, 50000000, 0.07, 0.0125).ok());
  history.front().stamp_ns = 0;
  EXPECT_FALSE(predictAtApplyTime(model, initial(), 0, history, 80000000, 0.07, 0.0125).ok());
  history.push_back(history.front());
  EXPECT_FALSE(predictAtApplyTime(model, initial(), 0, history, 50000000, 0.07, 0.0125).ok());
}
TEST(NmpcExecution, DeadlineAndGenerationRejectWithoutPublishing)
{
  auto c = submission();
  ASSERT_TRUE(checkSubmission(c, {}).status.ok());
  c.compute_ms = 104;
  EXPECT_FALSE(checkSubmission(c, {}).status.ok());
  c.compute_ms = 38;
  ++c.task;
  EXPECT_FALSE(checkSubmission(c, {}).status.ok());
  c = submission();
  c.check_stamp_ns -= 1;
  EXPECT_FALSE(checkSubmission(c, {}).status.ok());
  c.check_stamp_ns = c.apply_stamp_ns + 6000000;
  EXPECT_FALSE(checkSubmission(c, {}).status.ok());
}
TEST(NmpcExecution, QuaternionSignIsEquivalentButMotionMismatchIsNot)
{
  auto c = submission();
  c.observed.segment<4>(3) *= -1;
  EXPECT_TRUE(checkSubmission(c, {}).status.ok());
  c.observed[0] += 0.02;
  EXPECT_FALSE(checkSubmission(c, {}).status.ok());
  c = submission();
  c.allocation.scale = 0.8;
  EXPECT_FALSE(checkSubmission(c, {}).status.ok());
  c = submission();
  c.observed[8] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(checkSubmission(c, {}).status.ok());
}
} // namespace rov_control_core
