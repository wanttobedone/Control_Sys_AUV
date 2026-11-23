/**
 * RK4 验证使用解析特例：恒推力线性阻尼、匀角速度旋转和分段恒加速度。
 * 检查实际姿态/速度误差，不把四元数规范化成功等同于积分准确。
 */
#include "rov_control_core/prediction/rk4_predictor.h"
#include "rov_control_core/tracking/hippo_allocator.h"
#include <cmath>
#include <gtest/gtest.h>
#include <limits>

namespace rov_control_core
{
namespace
{
HippoModelParams neutralParams()
{
  HippoModelParams p;
  p.mass_kg = 2.31;
  p.inertia_B_kgm2 = Eigen::Matrix3d::Identity();
  p.linear_damping_Ns_per_m.x() = 5.39;
  p.buoyancy_force_N = p.mass_kg * p.gravity_mps2;
  return p;
}
AuvCtrlStateVector startState()
{
  AuvCtrlStateVector x = AuvCtrlStateVector::Zero();
  x[2] = -0.5;
  x[3] = 1.0;
  x[7] = 0.1;
  return x;
}
double exactVelocity(double time)
{
  const double equilibrium = 0.6 / 5.39;
  return equilibrium + (0.1 - equilibrium) * std::exp(-5.39 * time / 2.31);
}
double exactPosition(double time)
{
  const double equilibrium = 0.6 / 5.39;
  return equilibrium * time +
         (0.1 - equilibrium) * (2.31 / 5.39) * (1.0 - std::exp(-5.39 * time / 2.31));
}
} // namespace

TEST(HippoPrediction, OneStepMatchesIndependentAnalyticSolution)
{
  const auto model = HippoDynamics::create(neutralParams());
  ASSERT_TRUE(model.ok());
  const auto predictor = Rk4Predictor::create(model.value(), {0.05, 1});
  ASSERT_TRUE(predictor.ok());
  ControlInput u;
  u.force_x_N = 0.6;
  const auto out = predictor.value().step(startState(), u);
  ASSERT_TRUE(out.ok()) << out.status().message;
  EXPECT_NEAR(out.value().state[7], exactVelocity(0.05), 3e-9);
  EXPECT_NEAR(out.value().state[0], exactPosition(0.05), 2e-9);
  EXPECT_EQ(out.value().model_evaluations, 4U);
  // 手算表中的加权结果进一步检查阶段顺序，尤其s3应从原起点出发。
  EXPECT_NEAR(out.value().state[7], 0.1012462339875274, 1e-14);
}

TEST(HippoPrediction, FixedHorizonErrorConvergesAtFourthOrder)
{
  const auto model = HippoDynamics::create(neutralParams());
  ASSERT_TRUE(model.ok());
  ControlInput u;
  u.force_x_N = 0.6;
  std::vector<double> errors;
  for (const std::size_t subdivisions : {1U, 2U, 4U})
  {
    const auto predictor = Rk4Predictor::create(model.value(), {0.1, subdivisions});
    ASSERT_TRUE(predictor.ok());
    const auto out = predictor.value().rollout(startState(), std::vector<ControlInput>(10, u));
    ASSERT_TRUE(out.ok()) << out.status().message;
    errors.push_back(std::abs(out.value().states.back()[7] - exactVelocity(1.0)));
    EXPECT_NEAR(out.value().states.back()[0], exactPosition(1.0), 5e-8);
  }
  // 固定总时长下全局误差四阶，步长减半比值接近16；此例误差高于舍入噪声。
  EXPECT_GT(errors[0] / errors[1], 14.0);
  EXPECT_LT(errors[0] / errors[1], 20.0);
  EXPECT_GT(errors[1] / errors[2], 14.0);
  EXPECT_LT(errors[1] / errors[2], 20.0);
}

TEST(HippoPrediction, ConstantAngularRateMatchesQuaternionAndSignEquivalence)
{
  auto p = neutralParams();
  p.linear_damping_Ns_per_m.setZero();
  const auto model = HippoDynamics::create(p);
  ASSERT_TRUE(model.ok());
  const auto predictor = Rk4Predictor::create(model.value(), {0.05, 4});
  ASSERT_TRUE(predictor.ok());
  auto x = startState();
  x[7] = 0.0;
  x[12] = 0.8;
  auto negative = x;
  negative.segment<4>(3) *= -1.0;
  const std::vector<ControlInput> inputs(40);
  const auto positiveResult = predictor.value().rollout(x, inputs);
  const auto negativeResult = predictor.value().rollout(negative, inputs);
  ASSERT_TRUE(positiveResult.ok());
  ASSERT_TRUE(negativeResult.ok());
  // 2s后转1.6rad，四元数为[cos(0.8),0,0,sin(0.8)]。
  Eigen::Vector4d expected(std::cos(0.8), 0.0, 0.0, std::sin(0.8));
  const Eigen::Vector4d q = positiveResult.value().states.back().segment<4>(3);
  EXPECT_LT((q - expected).norm(), 1e-10);
  EXPECT_NEAR(q.norm(), 1.0, 1e-14);
  EXPECT_LT((q + negativeResult.value().states.back().segment<4>(3)).norm(), 1e-13);
  EXPECT_EQ(positiveResult.value().model_evaluations, 640U);
}

TEST(HippoPrediction, TwoInputIntervalsHaveThreeStatesAndHoldWithinInterval)
{
  auto p = neutralParams();
  p.mass_kg = 2.0;
  p.buoyancy_force_N = p.mass_kg * p.gravity_mps2;
  p.linear_damping_Ns_per_m.setZero();
  const auto model = HippoDynamics::create(p);
  ASSERT_TRUE(model.ok());
  auto x = startState();
  x[7] = 0.0;
  std::vector<ControlInput> inputs(2);
  inputs[0].force_x_N = 2.0;
  for (const std::size_t substeps : {4U, 8U})
  {
    const auto predictor = Rk4Predictor::create(model.value(), {0.1, substeps});
    ASSERT_TRUE(predictor.ok());
    const auto out = predictor.value().rollout(x, inputs);
    ASSERT_TRUE(out.ok());
    ASSERT_EQ(out.value().states.size(), 3U);
    EXPECT_NEAR(out.value().states[1][7], 0.1, 1e-14);
    EXPECT_NEAR(out.value().states[1][0], 0.005, 1e-14);
    EXPECT_NEAR(out.value().states[2][7], 0.1, 1e-14);
    EXPECT_NEAR(out.value().states[2][0], 0.015, 1e-14);
    EXPECT_EQ(out.value().model_evaluations, 2 * substeps * 4);
  }
}

TEST(HippoPrediction, AllocationSaturationChangesInputButModelDoesNotClip)
{
  const auto model = HippoDynamics::create(neutralParams());
  ASSERT_TRUE(model.ok());
  const HippoAllocator allocator(0.4);
  ControlInput request;
  request.force_x_N = 100.0;
  const auto allocation = allocator.allocate(request.force_x_N, request.torque_B_Nm);
  ASSERT_TRUE(allocation.ok());
  ASSERT_LT(allocation.value().scale, 1.0);
  ControlInput estimate;
  estimate.force_x_N = allocation.value().achieved[0];
  estimate.torque_B_Nm = allocation.value().achieved.tail<3>();
  const auto raw = model.value().evaluate(startState(), request);
  const auto achieved = model.value().evaluate(startState(), estimate);
  ASSERT_TRUE(raw.ok());
  ASSERT_TRUE(achieved.ok());
  EXPECT_NEAR(raw.value().dx_dt[7], (100.0 - 0.539) / 2.31, 1e-12);
  EXPECT_LT(achieved.value().dx_dt[7], raw.value().dx_dt[7]);
}

TEST(HippoPrediction, RejectsBadSettingsInitialStatesAndEmptyInput)
{
  const auto model = HippoDynamics::create(neutralParams());
  ASSERT_TRUE(model.ok());
  EXPECT_FALSE(Rk4Predictor::create(model.value(), {0.0, 4}).ok());
  EXPECT_FALSE(Rk4Predictor::create(model.value(), {0.05, 0}).ok());
  EXPECT_FALSE(
      Rk4Predictor::create(model.value(), {0.05, std::numeric_limits<std::size_t>::max()}).ok());
  const auto predictor = Rk4Predictor::create(model.value());
  ASSERT_TRUE(predictor.ok());
  EXPECT_FALSE(predictor.value().rollout(startState(), {}).ok());
  auto x = startState();
  x[3] = 1.1;
  EXPECT_EQ(predictor.value().step(x, {}).status().code, ErrorCode::INVALID_QUATERNION);
  x[3] = 0.0;
  EXPECT_FALSE(predictor.value().step(x, {}).ok());
  x = startState();
  x[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(predictor.value().step(x, {}).ok());
}

TEST(HippoPrediction, DomainFailureNamesIntervalAndDoesNotChangePreviousResult)
{
  const auto model = HippoDynamics::create(neutralParams());
  ASSERT_TRUE(model.ok());
  const auto predictor = Rk4Predictor::create(model.value(), {0.1, 4});
  ASSERT_TRUE(predictor.ok());
  const auto valid = predictor.value().rollout(startState(), std::vector<ControlInput>(2));
  ASSERT_TRUE(valid.ok());
  auto rising = startState();
  rising[9] = 3.0; // 第1段仍在水下，第2段穿过浮心高度上界
  const auto failure = predictor.value().rollout(rising, std::vector<ControlInput>(2));
  EXPECT_FALSE(failure.ok());
  EXPECT_EQ(failure.status().code, ErrorCode::OUTSIDE_MODEL_DOMAIN);
  EXPECT_NE(failure.status().message.find("预测区间1"), std::string::npos);
  EXPECT_EQ(valid.value().states.size(), 3U);
}

TEST(HippoPrediction, DetectsFinalStateCrossingAndOverflow)
{
  auto p = neutralParams();
  p.linear_damping_Ns_per_m.setZero();
  // 恒正浮力造成向上加速度。单子步终态同样必须检查适用域。
  p.buoyancy_force_N += p.mass_kg;
  const auto model = HippoDynamics::create(p);
  ASSERT_TRUE(model.ok());
  const auto predictor = Rk4Predictor::create(model.value(), {1.0, 1});
  ASSERT_TRUE(predictor.ok());
  EXPECT_EQ(predictor.value().step(startState(), {}).status().code,
            ErrorCode::OUTSIDE_MODEL_DOMAIN);
  auto x = startState();
  x[10] = 1e308;
  x[11] = 1e308;
  EXPECT_FALSE(predictor.value().step(x, {}).ok());
}
} // namespace rov_control_core
