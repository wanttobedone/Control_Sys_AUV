#include "rov_control_core/io/auv2_yaml.h"
#include <algorithm>
#include <gtest/gtest.h>
#include <limits>
#include <random>

namespace rov_control_core
{
namespace
{
Auv2Geometry drawing()
{
  return readAuv2Geometry(YAML::LoadFile(AUV2_DRAWING));
}

TEST(Auv2, DrawingAndNullspace)
{
  const auto model = Auv2Allocator::create(drawing());
  ASSERT_TRUE(model.ok());
  const auto &b = model.value().matrix();
  EXPECT_EQ(model.value().rank(), 6);
  // 手算 T1 的三个力矩，核对 FRD 叉乘次序和 mm→m。
  const double u = std::sqrt(0.5);
  BodyWrench t1;
  t1 << u, -u, 0, .0515 * u, .0515 * u, -(.403031 + .058282) * u;
  EXPECT_TRUE(b.col(0).isApprox(t1, 1e-10));
  EXPECT_NEAR(b(3, 4), -.036, 1e-12);
  EXPECT_NEAR(b(4, 4), .2775, 1e-12);
  EXPECT_TRUE((b.col(0) + b.col(1) - b.col(2) - b.col(3)).isZero(1e-12));
  EXPECT_TRUE((b.col(4) - b.col(5) - b.col(6) + b.col(7)).isZero(1e-12));
}

TEST(Auv2, VerticalAndMovingReference)
{
  auto geo = drawing();
  BodyWrench goal = BodyWrench::Zero();
  goal(2) = -2.0;
  auto r = Auv2Allocator::create(geo).value().allocate(goal);
  ASSERT_TRUE(r.ok());
  Auv2Forces expected;
  expected << 0, 0, 0, 0, 0.5, 0.5, 0.5, 0.5;
  EXPECT_TRUE(r.value().forces_N.isApprox(expected, 1e-10));
  // 参考点向前移 10 cm，原纯上浮力 2 N 现在产生 -0.2 N·m 俯仰力矩。
  geo.reference_frd_m.x() = .1;
  auto shifted = Auv2Allocator::create(geo);
  ASSERT_TRUE(shifted.ok());
  EXPECT_NEAR((shifted.value().matrix() * expected)(4), -.2, 1e-12);
}

TEST(Auv2, ReachablePositiveNegativeAndCoupled)
{
  const auto a = Auv2Allocator::create(drawing()).value();
  for (int i = 0; i < 6; ++i)
  {
    for (double sign : {-1.0, 1.0})
    {
      auto r = a.allocate(sign * 0.05 * BodyWrench::Unit(i));
      ASSERT_TRUE(r.ok());
      EXPECT_LT(r.value().residual.norm(), 1e-10);
    }
  }
  // 大量可达组合中有些最小范数无约束解越界，必须在零空间中重新分配。
  std::mt19937 rng(741);
  std::uniform_real_distribution<double> draw(-1.0, 1.0);
  int constrained = 0;
  for (int i = 0; i < 350; ++i)
  {
    Auv2Forces input;
    for (int j = 0; j < 8; ++j)
    {
      input(j) = draw(rng);
    }
    const auto result = a.allocate(a.matrix() * input);
    ASSERT_TRUE(result.ok());
    EXPECT_LT(result.value().residual.norm(), 1e-9);
    EXPECT_LE(result.value().forces_N.cwiseAbs().maxCoeff(), 1.0);
    constrained += result.value().iterations > 1;
  }
  EXPECT_GT(constrained, 0);
}

TEST(Auv2, FailureRankAndUnachievableLoad)
{
  auto g = drawing();
  for (std::size_t i = 4; i < 8; ++i)
  {
    g.thrusters[i].min_N = -0.3;
    g.thrusters[i].max_N = 0.9;
  }
  BodyWrench dive = 3.0 * BodyWrench::Unit(2);
  const auto a = Auv2Allocator::create(g).value();
  const auto answer = a.allocate(dive).value();
  // 下潜使用反推，四路只能提供 4×0.3 N，残差 1.8 N。
  EXPECT_NEAR(answer.residual(2), 1.8, 1e-10);
  for (std::size_t i = 4; i < 8; ++i)
  {
    EXPECT_TRUE(answer.at_bound[i]);
    EXPECT_NEAR(answer.forces_N(i), -.3, 1e-10);
    g.thrusters[i].min_N = 0.0;
    g.thrusters[i].max_N = 0.0;
    auto degraded = Auv2Allocator::create(g);
    ASSERT_TRUE(degraded.ok());
    auto r = degraded.value().allocate(dive);
    ASSERT_TRUE(r.ok());
    EXPECT_DOUBLE_EQ(r.value().forces_N(i), 0.0);
    if (i == 7)
    {
      EXPECT_EQ(r.value().rank, 3);
      EXPECT_NEAR(r.value().residual(2), 3.0, 1e-10);
    }
  }
}

TEST(Auv2, WeightedKktForAsymmetricSaturation)
{
  // 直接从目标函数算每根桨沿正、负方向的可行导数，不调用求解器内部函数。
  std::mt19937 rng(118);
  std::uniform_real_distribution<double> draw(-5.0, 5.0);
  auto base = drawing();
  for (int failure = -1; failure < 8; ++failure)
  {
    auto g = base;
    for (int i = 0; i < 8; ++i)
    {
      g.thrusters[i].min_N = (failure == i || i == 2) ? 0.0 : -0.8;
      g.thrusters[i].max_N = (failure == i || i == 6) ? 0.0 : 1.3;
    }
    const auto a = Auv2Allocator::create(g).value();
    for (int k = 0; k < 100; ++k)
    {
      BodyWrench w;
      for (int j = 0; j < 6; ++j)
      {
        w(j) = draw(rng) * g.error_scale(j);
      }
      auto answer = a.allocate(w);
      ASSERT_TRUE(answer.ok()) << failure << " case " << k;
      const auto &f = answer.value().forces_N;
      const BodyWrench gradient_w = (a.matrix() * f - w).array() / g.error_scale.array().square();
      for (int i = 0; i < 8; ++i)
      {
        const double slope = a.matrix().col(i).dot(gradient_w);
        const auto &t = g.thrusters[i];
        EXPECT_GE(f(i), t.min_N);
        EXPECT_LE(f(i), t.max_N);
        if (f(i) > t.min_N + 1e-8)
        {
          EXPECT_LE(slope, 1e-7);
        }
        if (f(i) < t.max_N - 1e-8)
        {
          EXPECT_GE(slope, -1e-7);
        }
      }
    }
  }
}

TEST(Auv2, AllSingleAndDoubleFailures)
{
  // 每组四列只有一个零空间方向且各分量非零。单组删一列仍张成原三维子空间，
  // 删同一组两列只剩两维，水平和垂直各删一列则仍有六维。
  int single = 0;
  int same = 0;
  int split = 0;
  const auto base = drawing();
  for (int i = 0; i < 8; ++i)
  {
    for (int j = i; j < 8; ++j)
    {
      auto g = base;
      for (int id : {i, j})
      {
        g.thrusters[id].min_N = 0.0;
        g.thrusters[id].max_N = 0.0;
      }
      if (i == j)
      {
        ++single;
      }
      else if (i / 4 == j / 4)
      {
        ++same;
      }
      else
      {
        ++split;
      }
      const auto a = Auv2Allocator::create(g);
      ASSERT_TRUE(a.ok());
      EXPECT_EQ(a.value().rank(), (i != j && i / 4 == j / 4) ? 5 : 6);
      Auv2Forces witness;
      witness << .98, -.67, .49, -.2, .51, .65, -.81, .23;
      witness[i] = witness[j] = 0.0;
      const BodyWrench reachable = a.value().matrix() * witness;
      for (double multiplier : {1.0, 8.0})
      {
        const auto r = a.value().allocate(multiplier * reachable);
        ASSERT_TRUE(r.ok()) << i << " " << j;
        EXPECT_DOUBLE_EQ(r.value().forces_N[i], 0.0);
        EXPECT_DOUBLE_EQ(r.value().forces_N[j], 0.0);
        if (multiplier == 1.0)
        {
          EXPECT_LT(r.value().residual.norm(), 1e-9);
        }
      }
    }
  }
  EXPECT_EQ(single, 8);
  EXPECT_EQ(same, 12);
  EXPECT_EQ(split, 16);
}

TEST(Auv2, PermutationScalingAndAxisPriority)
{
  const auto g = drawing();
  BodyWrench goal;
  goal << 1.0, 2.0, 3.0, .5, .6, .7;
  const auto baseline = Auv2Allocator::create(g).value().allocate(goal).value();
  ASSERT_GT(baseline.residual.norm(), 0.1);
  auto changed = g;
  std::reverse(changed.thrusters.begin(), changed.thrusters.end());
  const auto permuted = Auv2Allocator::create(changed).value().allocate(goal).value();
  EXPECT_TRUE(permuted.achieved.isApprox(baseline.achieved, 1e-9));
  for (auto &t : changed.thrusters)
  {
    t.min_N *= 3.0;
    t.max_N *= 3.0;
  }
  const auto bigger = Auv2Allocator::create(changed).value().allocate(3.0 * goal).value();
  EXPECT_TRUE(bigger.achieved.isApprox(3.0 * baseline.achieved, 1e-9));
  // 增大单轴权重，最优目标下该轴的绝对残差不应增加。逐桨解可以不唯一。
  for (int axis = 0; axis < 6; ++axis)
  {
    changed = g;
    changed.error_scale(axis) *= .1;
    const auto r = Auv2Allocator::create(changed).value().allocate(goal).value();
    EXPECT_LE(std::abs(r.residual(axis)), std::abs(baseline.residual(axis)) + 1e-9);
  }
}

TEST(Auv2, InvalidConfigurationAndCommand)
{
  auto g = drawing();
  const auto a = Auv2Allocator::create(g).value();
  EXPECT_FALSE(a.allocate(BodyWrench::Constant(std::numeric_limits<double>::quiet_NaN())).ok());
  EXPECT_FALSE(a.allocate(BodyWrench::Constant(1e170)).ok());
  EXPECT_TRUE(a.allocate(BodyWrench::Zero()).value().forces_N.isZero());
  for (auto &t : g.thrusters)
  {
    t.min_N = t.max_N = 0.0;
  }
  EXPECT_FALSE(Auv2Allocator::create(g).ok());
  g = drawing();
  g.thrusters[0].axis_frd.setZero();
  EXPECT_FALSE(Auv2Allocator::create(g).ok());
  g = drawing();
  g.thrusters[1].min_N = 0.1;
  EXPECT_FALSE(Auv2Allocator::create(g).ok());
  g = drawing();
  g.error_scale(4) = 0;
  EXPECT_FALSE(Auv2Allocator::create(g).ok());
  auto yaml = YAML::LoadFile(AUV2_DRAWING);
  yaml["thrusters"][1][0] = "T1";
  EXPECT_THROW(readAuv2Geometry(yaml), std::invalid_argument);
}
} // namespace
} // namespace rov_control_core
