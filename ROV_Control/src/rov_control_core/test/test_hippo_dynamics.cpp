/**
 * 连续模型的独立核对：坐标/打包顺序、手算力矩、旋转坐标耦合及错误边界。
 * 预期数字来自设计文档 §7.2 和下方逐分量计算，不调用被测函数生成答案。
 */
#include "rov_control_core/prediction/hippo_dynamics.h"
#include <cmath>
#include <gtest/gtest.h>
#include <limits>

namespace rov_control_core
{
namespace
{
HippoModelParams baseParams()
{
  HippoModelParams p;
  p.mass_kg = 2.31;
  p.inertia_B_kgm2.diagonal() << 0.0024, 0.010717, 0.010717;
  p.linear_damping_Ns_per_m << 5.39, 17.36, 17.36;
  p.angular_damping_Nms_per_rad << 0.00174, 0.007, 0.007;
  p.added_mass_linear_kg << 1.11, 2.8, 2.8;
  p.added_mass_angular_kgm2 << 0.00451, 0.0163, 0.0163;
  p.buoyancy_force_N = 22.887711;
  p.buoyancy_center_B_m.z() = 0.01;
  return p;
}
AuvCtrlStateVector initialState()
{
  AuvCtrlStateVector x = AuvCtrlStateVector::Zero();
  x[prediction_index::POSITION + 2] = -0.5;
  x[prediction_index::QUATERNION] = 1.0;
  return x;
}
} // namespace

TEST(HippoDynamics, PacksWorldVelocityAndExplicitWxyz)
{
  RobotState state;
  state.stamp_ns = 123456;
  state.p_W << 2.0, 3.0, -0.5;
  state.q_WB = Eigen::AngleAxisd(std::acos(-1.0) / 2.0, Eigen::Vector3d::UnitZ());
  state.v_W << 0.0, 0.1, 0.0;
  state.omega_B << 0.01, 0.02, 0.03;
  const auto result = packState(state);
  ASSERT_TRUE(result.ok()) << result.status().message;
  EXPECT_NEAR(result.value()[7], 0.1, 1e-14);
  EXPECT_NEAR(result.value()[8], 0.0, 1e-14);
  EXPECT_NEAR(result.value()[3], std::sqrt(0.5), 1e-14);
  EXPECT_NEAR(result.value()[6], std::sqrt(0.5), 1e-14);
  EXPECT_DOUBLE_EQ(result.value()[0], 2.0);
  EXPECT_DOUBLE_EQ(result.value()[12], 0.03);
}

TEST(HippoDynamics, CompleteInstantaneousWorkedExample)
{
  const auto model = HippoDynamics::create(baseParams());
  ASSERT_TRUE(model.ok());
  auto x = initialState();
  const double halfYaw = std::acos(-1.0) / 12.0;
  x[3] = std::cos(halfYaw);
  x[6] = std::sin(halfYaw);
  x[7] = 0.1;
  x[12] = 0.2;
  ControlInput input;
  input.force_x_N = 0.6;
  input.torque_B_Nm.z() = 0.002;
  const auto result = model.value().evaluate(x, input);
  ASSERT_TRUE(result.ok());
  // Fh=(-0.539,0.0222,0)，净向上力=0.226611；机体系导数还要减去(0,0.02,0)。
  AuvCtrlStateVector expected;
  expected << 0.08660254037844387, 0.05, 0.0, -0.025881904510252074, 0.0, 0.0, 0.09659258262890684,
      0.061 / 2.31, 0.0222 / 2.31 - 0.02, 0.0981, 0.0, 0.0, 0.0006 / 0.010717;
  EXPECT_LT((result.value().dx_dt - expected).cwiseAbs().maxCoeff(), 1e-12);
  EXPECT_NEAR(result.value().submergence_margin_m, 0.39, 1e-14);
}

TEST(HippoDynamics, NonzeroCouplingsMatchIndependentScalarExpansion)
{
  // 人工参数用来激活所有叉乘项：不是Hippo已标定参数。
  auto p = baseParams();
  p.mass_kg = 2.0;
  p.inertia_B_kgm2.diagonal() << 0.8, 0.9, 1.1;
  p.linear_damping_Ns_per_m << 4.0, 5.0, 6.0;
  p.angular_damping_Nms_per_rad << 0.1, 0.2, 0.3;
  p.added_mass_linear_kg << 1.0, 2.0, 3.0;
  p.added_mass_angular_kgm2 << 0.2, 0.3, 0.4;
  p.buoyancy_force_N = p.mass_kg * p.gravity_mps2;
  p.buoyancy_center_B_m.setZero();
  const auto model = HippoDynamics::create(p);
  ASSERT_TRUE(model.ok());
  auto x = initialState();
  x.segment<3>(7) << 0.2, -0.3, 0.4;
  x.segment<3>(10) << 0.5, -0.6, 0.7;
  ControlInput u;
  u.force_x_N = 0.9;
  u.torque_B_Nm << 0.01, 0.02, 0.03;
  const auto out = model.value().evaluate(x, u);
  ASSERT_TRUE(out.ok());
  // 例如 Fh_x=-4*0.2+3*0.4*(-0.6)-2*(-0.3)*0.7=-1.10N。
  EXPECT_TRUE(
      out.value().hydrodynamic_force_B_N.isApprox(Eigen::Vector3d(-1.1, 1.04, -2.58), 1e-12));
  EXPECT_TRUE(
      out.value().hydrodynamic_torque_B_Nm.isApprox(Eigen::Vector3d(-0.212, -0.11, -0.30), 1e-12));
  EXPECT_TRUE(out.value().dx_dt.segment<3>(7).isApprox(Eigen::Vector3d(-0.07, 0.58, -1.26), 1e-12));
  EXPECT_TRUE(out.value().dx_dt.segment<3>(10).isApprox(
      Eigen::Vector3d(-0.1475, 0.015 / 0.9, -0.24 / 1.1), 1e-12));
}

TEST(HippoDynamics, PositiveRollHasNegativeRestoringMoment)
{
  const auto model = HippoDynamics::create(baseParams());
  ASSERT_TRUE(model.ok());
  auto x = initialState();
  const double roll = 5.0 * std::acos(-1.0) / 180.0;
  x[3] = std::cos(roll / 2.0);
  x[4] = std::sin(roll / 2.0);
  const auto out = model.value().evaluate(x, {});
  ASSERT_TRUE(out.ok());
  EXPECT_NEAR(out.value().buoyancy_torque_B_Nm.x(), -0.01 * 22.887711 * std::sin(roll), 1e-13);
  EXPECT_LT(out.value().dx_dt[10], 0.0);
}

TEST(HippoDynamics, DampingOpposesNegativeVelocity)
{
  const auto model = HippoDynamics::create(baseParams());
  ASSERT_TRUE(model.ok());
  auto x = initialState();
  x[7] = -0.1;
  const auto out = model.value().evaluate(x, {});
  ASSERT_TRUE(out.ok());
  EXPECT_NEAR(out.value().hydrodynamic_force_B_N.x(), 0.539, 1e-14);
}

TEST(HippoDynamics, SupportsSymmetricPositiveDefiniteOffDiagonalInertia)
{
  auto p = baseParams();
  p.inertia_B_kgm2 << 2.0, 0.5, 0.0, 0.5, 1.0, 0.0, 0.0, 0.0, 3.0;
  const auto model = HippoDynamics::create(p);
  ASSERT_TRUE(model.ok());
  ControlInput u;
  u.torque_B_Nm << 2.5, 1.5, 3.0; // I*[1,1,1]，因此零角速时角加速度应为[1,1,1]
  const auto out = model.value().evaluate(initialState(), u);
  ASSERT_TRUE(out.ok());
  EXPECT_TRUE(out.value().dx_dt.tail<3>().isApprox(Eigen::Vector3d::Ones(), 1e-13));
}

TEST(HippoDynamics, RejectsInvalidPhysicalParameters)
{
  auto p = baseParams();
  p.mass_kg = 0.0;
  EXPECT_FALSE(HippoDynamics::create(p).ok());
  p = baseParams();
  p.inertia_B_kgm2(0, 1) = 0.1;
  EXPECT_FALSE(HippoDynamics::create(p).ok());
  p = baseParams();
  p.inertia_B_kgm2(1, 1) = -1.0;
  EXPECT_FALSE(HippoDynamics::create(p).ok());
  p = baseParams();
  p.linear_damping_Ns_per_m.x() = -0.1;
  EXPECT_FALSE(HippoDynamics::create(p).ok());
  p = baseParams();
  p.added_mass_angular_kgm2.y() = -0.1;
  EXPECT_FALSE(HippoDynamics::create(p).ok());
  p = baseParams();
  p.buoyancy_force_N = std::numeric_limits<double>::infinity();
  EXPECT_EQ(HippoDynamics::create(p).status().code, ErrorCode::NON_FINITE);
}

TEST(HippoDynamics, RejectsInvalidQuaternionAndNonFiniteStateOrInput)
{
  RobotState state;
  state.q_WB.coeffs().setZero();
  EXPECT_FALSE(packState(state).ok());
  state.q_WB = Eigen::Quaterniond(2.0, 0.0, 0.0, 0.0);
  EXPECT_FALSE(packState(state).ok());
  QuaternionSettings settings;
  settings.norm_tolerance = 1.0;
  EXPECT_FALSE(HippoDynamics::create(baseParams(), settings).ok());
  const auto model = HippoDynamics::create(baseParams());
  ASSERT_TRUE(model.ok());
  auto x = initialState();
  x[7] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(model.value().evaluate(x, {}).status().code, ErrorCode::NON_FINITE);
  ControlInput input;
  input.force_x_N = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(model.value().evaluate(initialState(), input).ok());
}

TEST(HippoDynamics, IntermediateQuaternionAndOutsideDomainAreExplicitExtensions)
{
  const auto model = HippoDynamics::create(baseParams());
  ASSERT_TRUE(model.ok());
  auto x = initialState();
  x[3] = 1.1; // 中间点允许非单位q；R仍是正确的单位旋转
  x[2] = 0.0; // evaluate给出数学延拓和负余量，拒收由预测器负责
  x[7] = 0.1;
  x[12] = 0.2;
  const auto out = model.value().evaluate(x, {});
  ASSERT_TRUE(out.ok());
  EXPECT_NEAR(out.value().dx_dt[0], 0.1, 1e-14);
  EXPECT_NEAR(out.value().dx_dt[6], 0.11, 1e-14); // qdot保留原临时q，而不是单位化副本
  EXPECT_LT(out.value().submergence_margin_m, 0.0);
}
} // namespace rov_control_core
