#include "rov_auv2_output/output_gate.h"
#include <cmath>
#include <gtest/gtest.h>

namespace rov_auv2::output
{
namespace
{
using manual::Action;
using manual::Input;
using manual::Source;
using manual::State;

Mapping example()
{
  return {{1, 2, 3, 4, 5, 6, 7, 8}, {1, 1, 1, 1, 1, 1, 1, 1}, {.2, .2, .2, .2, .2, .2, .2, .2}};
}

const Input center{Source::Pad, Action::Idle};
const Input hold{Source::Pad, Action::Hold};
const Input forward{Source::Pad, Action::Hold, {0, 1000, 0, 0}};

void expectZero(const Motors &m)
{
  for (std::size_t i = 0; i < 12; ++i)
  {
    if (i < 8)
    {
      EXPECT_FLOAT_EQ(m[i], 0.f);
    }
    else
    {
      EXPECT_TRUE(std::isnan(m[i]));
    }
  }
}

void prime(OutputGate &gate)
{
  // 软件时钟每 20 ms 一次。预送时哪怕已经推杆，每个心跳也必须伴随八路中立。
  for (TimeMs now = 0; now < 1200; now += 20)
  {
    if (now % 200 == 0)
    {
      gate.onStatus({false, false, false, now * 1000 + 1, 0}, now);
    }
    gate.update(now == 0 ? center : (now == 20 ? hold : forward), now);
    const auto d = gate.tick(now);
    ASSERT_TRUE(d.heartbeat);
    ASSERT_TRUE(d.motors);
    ASSERT_FALSE(d.enabled);
    expectZero(d.control);
  }
}

void prepare(OutputGate &gate)
{
  prime(gate);
  gate.onStatus({true, true, false, 1200001, 0, 1150000, 1140000}, 1200);
  gate.update(forward, 1200);
  ASSERT_FALSE(gate.tick(1200).enabled);
  gate.update(center, 1220);
  gate.update(hold, 1240);
  EXPECT_TRUE(gate.tick(1240).enabled);
  gate.update(forward, 1260);
  ASSERT_FLOAT_EQ(gate.tick(1260).control[0], .2f);
}

TEST(Output, RejectBadMappingAndUnknownInputs)
{
  auto m = example();
  m.motor[7] = 1;
  EXPECT_THROW(validateConfig(m), std::invalid_argument);
  m = example();
  m.sign[0] = 0;
  EXPECT_THROW(validateConfig(m), std::invalid_argument);
  for (const double value : {0., -1., 1.01, std::numeric_limits<double>::quiet_NaN()})
  {
    m = example();
    m.limit[7] = value;
    EXPECT_THROW(validateConfig(m), std::invalid_argument);
  }
  m = example();
  std::swap(m.motor[0], m.motor[7]);
  m.sign[0] = -1;
  const auto v = toMotors(m, {500, 0, 0, 0, 0, 0, 0, 1000});
  EXPECT_FLOAT_EQ(v[7], -.1f);
  EXPECT_FLOAT_EQ(v[0], .2f);
  EXPECT_FALSE(manual::decode("AUV2/2 1 sim hold 0 0 0 0", 1, manual::Protocol::Operator));
  EXPECT_FALSE(manual::decode("AUV2/1 1 pad hold 0 0 0 0", 1, manual::Protocol::Operator));
  EXPECT_FALSE(manual::decode("AUV2/2 1 pad hold 0 0 0 0", 1));
}

TEST(Output, ManualReleaseAndStop)
{
  OutputGate gate(example(), 750);
  prepare(gate);
  gate.update(center, 1280);
  auto d = gate.tick(1280);
  EXPECT_TRUE(d.motors);
  EXPECT_FALSE(d.enabled);
  expectZero(d.control);
  gate.update(forward, 1300);
  EXPECT_FALSE(gate.tick(1300).enabled);
  gate.update({Source::Pad, Action::Stop}, 1320);
  EXPECT_TRUE(gate.tick(1320).terminal);
  expectZero(gate.tick(1320).control);
  EXPECT_FALSE(gate.tick(1320).heartbeat);
  // 即使超过了五个周期，调度恢复时仍需实际发送五帧。光调用 tick() 不能抵数。
  for (TimeMs t = 1620; t < 1720; t += 20)
  {
    const auto tail = gate.tick(t);
    EXPECT_TRUE(tail.motors);
    EXPECT_FALSE(tail.heartbeat);
    expectZero(tail.control);
    EXPECT_EQ(gate.noteNeutralPublished(), t == 1700);
  }
  EXPECT_FALSE(gate.tick(1720).motors);
}

TEST(Output, LostInputStaleHeartbeatAndNoAutomaticRecovery)
{
  for (const bool stall_output : {false, true})
  {
    OutputGate gate(example(), 750);
    prepare(gate);
    if (stall_output)
    {
      gate.update(forward, 1340);
      gate.update(forward, 1410);
    }
    else
    {
      ASSERT_TRUE(gate.tick(1409).enabled); // 149 ms，尚未到期
    }
    const auto d = gate.tick(1410);
    EXPECT_TRUE(d.terminal);
    EXPECT_EQ(d.reason, stall_output ? "output_timeout" : "input_timeout");
    EXPECT_FALSE(d.heartbeat);
    EXPECT_TRUE(d.motors);
    expectZero(d.control);
    gate.onStatus({true, true, false, 1420001, 0}, 1420);
    gate.update(center, 1420);
    gate.update(hold, 1430);
    gate.update(forward, 1440);
    EXPECT_FALSE(gate.tick(1440).enabled);
  }
}

TEST(Output, StatusTimeoutIsNotExtendedByDuplicates)
{
  OutputGate gate(example(), 750);
  prepare(gate);
  for (TimeMs t = 1300; t < 1950; t += 50)
  {
    gate.onStatus({true, true, false, 1200001, 0, 1150000, 1140000}, t);
    gate.update(forward, t);
    ASSERT_TRUE(gate.tick(t).enabled);
  }
  // 即使恰在超时边界到达一条新报告，也不能把已经过期的会话延长。
  gate.onStatus({true, true, false, 1950001, 0}, 1950);
  auto d = gate.tick(1950);
  EXPECT_TRUE(d.terminal);
  EXPECT_EQ(d.reason, "status_timeout");
  expectZero(d.control);
}

TEST(Output, FailClosedOnWrongModeArmingAndFailsafe)
{
  for (const auto &s : {Status{false, true}, Status{true, false}, Status{true, true, true}})
  {
    OutputGate gate(example(), 750);
    prepare(gate);
    auto status = s;
    status.stamp_us = 1280001;
    gate.onStatus(status, 1280);
    const auto d = gate.tick(1280);
    EXPECT_TRUE(d.terminal);
    EXPECT_FALSE(d.heartbeat);
    EXPECT_FALSE(d.motors);
    expectZero(d.control);
  }
  OutputGate gate(example(), 750);
  gate.onStatus({true, true, false, 1, 0}, 0);
  gate.update(center, 0);
  EXPECT_FALSE(gate.tick(0).heartbeat);
  gate.onStatus({false, false, false, 20000, 0}, 20);
  gate.update(center, 20);
  EXPECT_TRUE(gate.tick(20).heartbeat);
  gate.onStatus({true, true, false, 40000, 0}, 40);
  EXPECT_TRUE(gate.tick(40).terminal);
  EXPECT_FALSE(gate.tick(40).motors);
}

TEST(Output, ConflictingReportsDoNotKeepOldOwnership)
{
  OutputGate gate(example(), 750);
  prepare(gate);
  gate.onStatus({false, false, false, 1200001, 80}, 1280);
  const auto d = gate.tick(1280);
  EXPECT_TRUE(d.terminal);
  EXPECT_FALSE(d.heartbeat);
  EXPECT_FALSE(d.motors);
  EXPECT_EQ(d.reason, "conflicting_status");
  expectZero(d.control);
}

TEST(Output, RequireBothFlightEpochsBeforeTakingControl)
{
  for (const auto &s : {Status{true, true, false, 1200001, 0, 0, 1140000},
                        Status{true, true, false, 1200001, 0, 1150000, 0}})
  {
    OutputGate gate(example(), 750);
    prime(gate);
    gate.onStatus(s, 1200);
    const auto d = gate.tick(1200);
    EXPECT_TRUE(d.terminal);
    EXPECT_EQ(d.reason, "missing_flight_epoch");
    EXPECT_FALSE(d.heartbeat || d.enabled);
    expectZero(d.control);
  }
}

TEST(Output, ReArmOrModeRoundTripCannotInheritHeldStick)
{
  // 即使中间那份上锁或退出 Offboard 的状态未能送达，也能从切换时刻识别。
  for (const bool rearm : {false, true})
  {
    for (const bool duplicate_stamp : {false, true})
    {
      OutputGate gate(example(), 750);
      prepare(gate);
      Status s{true, true, false, duplicate_stamp ? 1200001 : 1280001, 0, 1150000, 1140000};
      if (rearm)
      {
        s.armed_us += 10000;
      }
      else
      {
        s.mode_us += 10000;
      }
      gate.onStatus(s, 1280);
      for (TimeMs t = 1280; t < 1580; t += 20)
      {
        gate.update(forward, t);
        const auto d = gate.tick(t);
        EXPECT_TRUE(d.terminal);
        EXPECT_FALSE(d.heartbeat || d.enabled);
        EXPECT_EQ(d.reason, "flight_epoch_changed");
        EXPECT_EQ(d.motors, t < 1380);
        expectZero(d.control);
        if (d.motors)
        {
          gate.noteNeutralPublished();
        }
      }
    }
  }
}

TEST(Output, ExplainWhyPrestreamCannotStart)
{
  OutputGate gate(example(), 750);
  gate.update(center, 0);
  EXPECT_EQ(gate.reason(), "need_fresh_status");
  gate.onStatus({true, false, false, 10000, 0}, 10);
  gate.update(center, 10);
  EXPECT_EQ(gate.reason(), "need_disarmed");
  gate.onStatus({false, false, true, 20000, 0}, 20);
  gate.update(center, 20);
  EXPECT_EQ(gate.reason(), "flight_failsafe");
  gate.onStatus({false, false, false, 30000, 0}, 30);
  gate.update(forward, 30);
  EXPECT_EQ(gate.reason(), "release_and_center");
  EXPECT_FALSE(gate.tick(30).heartbeat);
}

TEST(Output, LostAndSimAreTerminal)
{
  for (const auto &input : {Input{Source::Sim, Action::Idle}, Input{Source::Pad, Action::Lost}})
  {
    OutputGate gate(example(), 750);
    prepare(gate);
    gate.update(input, 1280);
    const auto d = gate.tick(1280);
    EXPECT_TRUE(d.terminal);
    EXPECT_FALSE(d.enabled);
    expectZero(d.control);
  }
}
} // namespace
} // namespace rov_auv2::output
