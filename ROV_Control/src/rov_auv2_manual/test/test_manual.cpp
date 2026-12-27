#include "rov_auv2_manual/manual.h"

#include <gtest/gtest.h>

namespace rov_auv2::manual
{
namespace
{
using Eight = std::array<int, 8>;

TEST(Mix, DiagramDirections)
{
  // 参考筒心 O 的 FRD 力矩行。右舷为奇数，左舷为偶数。
  EXPECT_EQ(mix({0, 1000, 0, 0}), (Eight{1000, 1000, 1000, 1000, 0, 0, 0, 0}));
  EXPECT_EQ(mix({1000, 0, 0, 0}), (Eight{-1000, 1000, -1000, 1000, 0, 0, 0, 0}));
  EXPECT_EQ(mix({0, 0, 0, 1000}), (Eight{0, 0, 0, 0, -1000, -1000, 1000, 1000}));
  EXPECT_EQ(mix({0, 0, 1000, 0}), (Eight{0, 0, 0, 0, -1000, 1000, -1000, 1000}));
  EXPECT_EQ(mix({0, -1000, 0, 0}), (Eight{-1000, -1000, -1000, -1000, 0, 0, 0, 0}));
}

TEST(Mix, LinearTriggersRespectTravelAndVerticalSaturation)
{
  // 每个扳机独立归一化，5% 行程也应响应。两边都压住时不可判定回中。
  for (int rt = 0; rt <= 1000; rt += 50)
  {
    const auto up = mix({0, 0, 0, 0, 0, rt});
    const auto down = mix({0, 0, 0, 0, rt, 0});
    for (std::size_t i = 4; i < 8; ++i)
    {
      EXPECT_EQ(up[i], rt);
      EXPECT_EQ(down[i], -rt);
    }
  }
  EXPECT_EQ(mix({0, 0, 0, 0, 300, 700}), (Eight{0, 0, 0, 0, 400, 400, 400, 400}));
  EXPECT_FALSE(neutralAxes({0, 0, 0, 0, 500, 500}));
  // 垂直组原始请求为 (0,2,0,2)，等比缩放后水平组仍保留半行程。
  EXPECT_EQ(mix({0, 550, 1000, 0, 0, 1000}), (Eight{500, 500, 500, 500, 0, 1000, 0, 1000}));
  EXPECT_EQ(mix({0, 1000, 0, 0, -1, 1000}), Eight{});
}

TEST(Protocol, SixInputsCannotUpgradeEchoOrReuseAnOldOperator)
{
  EXPECT_TRUE(decode("AUV2/1 1 pad steer 0 0 0 0 1 800", 1));
  EXPECT_FALSE(decode("AUV2/1 1 pad both 0 0 0 0 0 0", 1));
  EXPECT_FALSE(decode("AUV2/3 1 pad steer 0 0 0 0 0 0 0", 1));
  const auto control = Protocol::Operator;
  EXPECT_TRUE(decode("AUV2/3 1 pad both 0 0 0 0 0 0 0", 1, control));
  EXPECT_FALSE(decode("AUV2/2 1 pad hold 0 0 0 0", 1, control));
  EXPECT_FALSE(decode("AUV2/3 1 pad steer 0 0 0 0", 1, control));
  EXPECT_FALSE(decode("AUV2/3 1 pad steer 0 0 0 0 -1 1000 0", 1, control));
  EXPECT_FALSE(decode("AUV2/3 1 sim both 0 0 0 0 0 0 0", 1, control));
}

TEST(Protocol, OnlyPowerFramesCarryALimitRequest)
{
  const auto control = Protocol::Operator;
  const std::string frame = "AUV2/3 1 pad steer 0 500 0 0 0 0";
  for (const int percent : {0, 1, 45, 100})
  {
    const auto input = decode(frame + " " + std::to_string(percent), 1, control);
    ASSERT_TRUE(input);
    EXPECT_EQ(input->limit_percent, percent);
    EXPECT_EQ(input->axes[1], 500);
  }
  // 旧版地面站不带这一项。负数、超过 100、小数和多余字段都不是有效请求。
  for (const char *tail : {"", " -1", " 101", " 4.5", " 45 0"})
  {
    EXPECT_FALSE(decode(frame + tail, 1, control)) << tail;
  }
  // 17882 的普通回显不收限幅。
  EXPECT_FALSE(decode("AUV2/1 1 pad steer 0 500 0 0 0 0 45", 1));
}

TEST(Mix, ScaleEachBankIndependentlyAndKeepZero)
{
  EXPECT_EQ(mix({-100, 99, 100, -99}), Eight{});
  // 水平组峰值达到 2，垂直组仍保留 100% 俯仰。
  EXPECT_EQ(mix({1000, 1000, 0, -1000}), (Eight{0, 1000, 0, 1000, 1000, 1000, -1000, -1000}));
  // 垂直组斜推时也不能降低水平组前进幅度。
  EXPECT_EQ(mix({0, 1000, 1000, -1000}), (Eight{1000, 1000, 1000, 1000, 0, 1000, -1000, 0}));
  // 水平输入 1 和 0.5 的混合幅度为 0.5 和 1.5，饱和后仍保持 1 比 3。
  EXPECT_EQ(mix({550, 1000, 0, 0}), (Eight{333, 1000, 333, 1000, 0, 0, 0, 0}));
  EXPECT_EQ(mix({0, 550, 0, 0})[0], 500);
  EXPECT_EQ(mix({0, 1001, 0, 0}), Eight{});
}

TEST(Protocol, RejectWrongEndpointSourceSequenceAndMagnitude)
{
  const auto good = decode("AUV2/1 15 sim hold -1000 3 0 700", 15);
  ASSERT_TRUE(good);
  EXPECT_EQ(good->axes[3], 700);
  for (auto bad : {"UG/1 15 pad hold 0 0 0 0", "AUV2/1 14 pad hold 0 0 0 0",
                   "AUV2/1 15 sim hold 0 0 0 0 0", "AUV2/1 15 auto hold 0 0 0 0",
                   "AUV2/1 15 sim hold 0 0 0 0\n", "AUV2/1 15 sim hold 0 0 1001 0",
                   "AUV2/1 15 pad hold 1.0 2 3 4", "AUV2/1 15 pad hold 1 2 nan 4",
                   "AUV2/1 15 pad hold 1 2 4", "AUV2/1 15 pad unknown 1 2 3 4"})
  {
    EXPECT_FALSE(decode(bad, 15)) << bad;
  }
}

TEST(Gate, RequireNeutralBeforeAndDuringEnable)
{
  ManualGate gate;
  const Input center{Source::Pad, Action::Idle, {}};
  const Input hold{Source::Pad, Action::Hold, {}};
  const Input surge{Source::Pad, Action::Hold, {0, 800, 0, 0}};
  EXPECT_EQ(gate.update(surge, 0).values, Eight{});
  EXPECT_EQ(gate.update(center, 50).state, State::Ready);
  EXPECT_EQ(gate.update(surge, 100).state, State::WaitNeutral);
  EXPECT_EQ(gate.update(hold, 150).state, State::WaitNeutral);
  EXPECT_EQ(gate.update(center, 200).state, State::Ready);
  EXPECT_EQ(gate.update(hold, 250).state, State::Active);
  EXPECT_GT(gate.update(surge, 300).values[0], 0);
  EXPECT_EQ(gate.update({Source::Pad, Action::Idle, surge.axes}, 350).values, Eight{});
  EXPECT_EQ(gate.update(surge, 400).state, State::WaitNeutral);
}

TEST(Gate, DisconnectAndStop)
{
  ManualGate gate;
  const Input center{Source::Pad, Action::Idle, {}};
  const Input hold{Source::Pad, Action::Hold, {}};
  gate.update(center, 0);
  gate.update(hold, 50);
  EXPECT_EQ(gate.update({Source::Pad, Action::Lost, {}}, 100).state, State::Lost);
  EXPECT_EQ(gate.update(hold, 150).state, State::WaitNeutral);
  EXPECT_EQ(gate.update(center, 200).state, State::Ready);
  EXPECT_EQ(gate.update({Source::Pad, Action::Stop, {}}, 250).state, State::Stopped);
  EXPECT_EQ(gate.update(center, 300).state, State::Stopped);
}

TEST(Gate, TimeoutRollbackAndSourceChange)
{
  ManualGate gate;
  const Input center{Source::Sim, Action::Idle, {}};
  gate.update(center, 0);
  gate.update({Source::Sim, Action::Hold, {}}, 50);
  gate.update({Source::Sim, Action::Hold, {500, 0, 0, 0}}, 100);
  EXPECT_EQ(gate.checkTime(249).state, State::Active);
  EXPECT_EQ(gate.checkTime(250).state, State::Timeout);
  EXPECT_EQ(gate.update(center, 251).values, Eight{});
  ManualGate second;
  second.update(center, 100);
  EXPECT_EQ(second.update(center, 99).state, State::Timeout);
  ManualGate third;
  third.update(center, 200);
  EXPECT_EQ(third.update({Source::Pad, Action::Idle, {}}, 250).state, State::Invalid);
}
} // namespace
} // namespace rov_auv2::manual
