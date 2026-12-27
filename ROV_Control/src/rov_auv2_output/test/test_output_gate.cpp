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
  return {{1, 2, 3, 4, 5, 6, 7, 8}, {1, 1, 1, 1, 1, 1, 1, 1}};
}

const Input center{Source::Pad, Action::Steer};
const Input hold{Source::Pad, Action::ArmHold};
const Input forward{Source::Pad, Action::Steer, {0, 1000, 0, 0}};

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
  // 预送后，双肩键计时满两秒，先收到模式再解锁。解锁前的推杆不能延续到驾驶。
  prime(gate);
  gate.update(center, 1200);
  for (TimeMs t = 1220; t <= 3220; t += 20)
  {
    gate.onStatus({false, false, false, t * 1000 + 1, 0}, t);
    gate.update(hold, t);
    const auto d = gate.tick(t);
    ASSERT_EQ(d.request, t == 3220 ? Request::Offboard : Request::None);
    expectZero(d.control);
  }
  gate.onAck(Request::Offboard, true, 3230);
  gate.onStatus({false, true, false, 3240001, 0, 0, 3140000}, 3240);
  ASSERT_EQ(gate.tick(3240).request, Request::Arm);
  gate.onAck(Request::Arm, true, 3250);
  gate.onStatus({true, true, false, 3260001, 0, 3210000, 3140000}, 3260);
  gate.update(forward, 3260);
  ASSERT_FALSE(gate.tick(3260).enabled);
  gate.update(center, 3280);
  EXPECT_FALSE(gate.tick(3280).enabled);
  gate.update(forward, 3320);
  ASSERT_FLOAT_EQ(gate.tick(3320).control[0], .2f);
}

TEST(Output, RejectBadMappingAndUnknownInputs)
{
  auto m = example();
  m.motor[7] = 1;
  EXPECT_THROW(validateConfig(m), std::invalid_argument);
  m = example();
  m.sign[0] = 0;
  EXPECT_THROW(validateConfig(m), std::invalid_argument);
  for (const int percent : {-1, 0, 101})
  {
    EXPECT_THROW(OutputGate(example(), percent, 750), std::invalid_argument);
  }
  m = example();
  std::swap(m.motor[0], m.motor[7]);
  m.sign[0] = -1;
  const auto v = toMotors(m, {500, 0, 0, 0, 0, 0, 0, 1000}, 20);
  EXPECT_FLOAT_EQ(v[7], -.1f);
  EXPECT_FLOAT_EQ(v[0], .2f);
  EXPECT_FALSE(manual::decode("AUV2/2 1 sim hold 0 0 0 0", 1, manual::Protocol::Operator));
  EXPECT_FALSE(manual::decode("AUV2/1 1 pad hold 0 0 0 0", 1, manual::Protocol::Operator));
  EXPECT_FALSE(manual::decode("AUV2/2 1 pad hold 0 0 0 0", 1));
}

TEST(Output, FreeDriveAfterReleaseAndStop)
{
  OutputGate gate(example(), 20, 750);
  prepare(gate);
  gate.update(center, 3340);
  auto d = gate.tick(3340);
  EXPECT_TRUE(d.motors);
  EXPECT_FALSE(d.enabled);
  expectZero(d.control);
  gate.update(forward, 3360);
  EXPECT_TRUE(gate.tick(3360).enabled);
  gate.update({Source::Pad, Action::Stop}, 3380);
  EXPECT_TRUE(gate.tick(3380).terminal);
  expectZero(gate.tick(3380).control);
  EXPECT_FALSE(gate.tick(3380).heartbeat);
  // 即使超过五个周期，调度恢复时仍需实际发送五帧。光调用 tick() 不能抵数。
  for (TimeMs t = 3680; t < 3780; t += 20)
  {
    const auto tail = gate.tick(t);
    EXPECT_TRUE(tail.motors);
    EXPECT_FALSE(tail.heartbeat);
    expectZero(tail.control);
    EXPECT_EQ(gate.noteNeutralPublished(), t == 3760);
  }
  EXPECT_FALSE(gate.tick(3780).motors);
}

TEST(Output, LockWithXAndDriveAgainOnSameSession)
{
  OutputGate gate(example(), 20, 750);
  prepare(gate);
  gate.update({Source::Pad, Action::Disarm}, 3340);
  const auto x = gate.tick(3340);
  ASSERT_EQ(x.request, Request::Disarm);
  EXPECT_TRUE(x.heartbeat);
  EXPECT_FALSE(x.terminal || x.enabled);
  expectZero(x.control);
  gate.update(forward, 3360);
  EXPECT_EQ(gate.tick(3360).request, Request::None);
  gate.onStatus({false, true, false, 3380001, 0, 0, 3140000}, 3380);
  EXPECT_EQ(gate.pending(), Request::Disarm);
  gate.onAck(Request::Disarm, true, 3381);
  ASSERT_EQ(gate.pending(), Request::None);
  // 按住 X 超过原来的输入超时，仍须保留本次连接。随后一直按着双肩键也不能解锁。
  for (TimeMs t = 3400; t <= 6000; t += 20)
  {
    gate.onStatus({false, true, false, t * 1000 + 1, 0, 0, 3140000}, t);
    gate.update(t <= 3700 ? Input{Source::Pad, Action::Disarm} : hold, t);
    auto d = gate.tick(t);
    ASSERT_FALSE(d.terminal || d.enabled);
    ASSERT_EQ(d.request, Request::None);
    expectZero(d.control);
  }
  gate.update(center, 6020);
  for (TimeMs t = 6040; t <= 8040; t += 20)
  {
    gate.onStatus({false, true, false, t * 1000 + 1, 0, 0, 3140000}, t);
    gate.update(hold, t);
    ASSERT_EQ(gate.tick(t).request, t == 8040 ? Request::Arm : Request::None);
  }
  gate.onStatus({true, true, false, 8060001, 0, 8050000, 3140000}, 8060);
  gate.update(center, 8060);
  EXPECT_FALSE(gate.tick(8060).enabled);
  gate.onAck(Request::Arm, true, 8061);
  gate.update(forward, 8080);
  expectZero(gate.tick(8080).control);
  gate.update(center, 8100);
  gate.update({Source::Pad, Action::Steer, {0, 0, 0, 0, 0, 500}}, 8120);
  ASSERT_FLOAT_EQ(gate.tick(8120).control[6], .1f);
  gate.update({Source::Pad, Action::Stop}, 8140);
  const auto exit = gate.tick(8140);
  EXPECT_TRUE(exit.terminal);
  EXPECT_EQ(exit.request, Request::Disarm);
  expectZero(exit.control);
  EXPECT_FALSE(gate.resetSession(8141));
  gate.onAck(Request::Disarm, true, 8150);
  gate.onStatus({false, true, false, 8160001, 0}, 8160);
  EXPECT_TRUE(gate.resetSession(8160));
  gate.update(forward, 8180);
  EXPECT_FALSE(gate.tick(8180).heartbeat);
}

TEST(Output, LimitChangesOnlyAfterUnlockAndLastsForThisConnection)
{
  const auto asking = [](Input input, int percent)
  {
    input.limit_percent = percent;
    return input;
  };
  OutputGate gate(example(), 20, 750);
  // 上锁、双肩计时和等待解锁回执期间，每帧都要求 90%，全部作废。
  for (TimeMs t = 0; t <= 2050; t += 50)
  {
    gate.onStatus({false, true, false, t * 1000 + 1, 0, 0, 1}, t);
    gate.update(asking(t == 0 ? center : hold, 90), t);
    ASSERT_EQ(gate.tick(t).request, t == 2050 ? Request::Arm : Request::None);
  }
  gate.onStatus({true, true, false, 2070001, 0, 2060000, 1}, 2070);
  gate.update(asking(center, 90), 2080); // 飞控已报告解锁，但这次请求的回执还没到
  EXPECT_EQ(gate.limitPercent(), 20);
  gate.onAck(Request::Arm, true, 2090);
  gate.update(center, 2100);
  gate.update(forward, 2120);
  ASSERT_FLOAT_EQ(gate.tick(2120).control[0], .2f);

  // 解锁后推着杆改，下一拍八路都按新值输出。请求只随一帧到达，之后一直保持。
  const Input surge_and_rise{Source::Pad, Action::Steer, {0, 1000, 0, 0, 0, 500}};
  gate.update(asking(surge_and_rise, 45), 2140);
  for (TimeMs t = 2140; t <= 2180; t += 20)
  {
    const auto d = gate.tick(t);
    EXPECT_TRUE(d.enabled);
    EXPECT_EQ(d.limit_percent, 45);
    for (std::size_t i = 0; i < 8; ++i)
    {
      EXPECT_FLOAT_EQ(d.control[i], i < 4 ? .45f : .225f);
    }
    gate.update(surge_and_rise, t + 10);
  }

  // X 和限幅请求同一帧到达时先上锁。等待上锁期间和上锁之后也不能改，数值保持 45%。
  gate.update(asking({Source::Pad, Action::Disarm}, 80), 2200);
  ASSERT_EQ(gate.tick(2200).request, Request::Disarm);
  gate.update(asking(center, 80), 2220);
  gate.onAck(Request::Disarm, true, 2230);
  gate.onStatus({false, true, false, 2240001, 0, 0, 1}, 2240);
  gate.update(asking(center, 80), 2260);
  EXPECT_EQ(gate.lockState(2260), "disarmed");
  EXPECT_EQ(gate.limitPercent(), 45);

  // 同一次连接里再次解锁，沿用 45%。
  for (TimeMs t = 2280; t <= 4280; t += 20)
  {
    gate.onStatus({false, true, false, t * 1000 + 1, 0, 0, 1}, t);
    gate.update(hold, t);
    ASSERT_EQ(gate.tick(t).request, t == 4280 ? Request::Arm : Request::None);
  }
  gate.onStatus({true, true, false, 4300001, 0, 4290000, 1}, 4300);
  gate.onAck(Request::Arm, true, 4310);
  gate.update(center, 4320);
  gate.update(forward, 4340);
  EXPECT_FLOAT_EQ(gate.tick(4340).control[0], .45f);

  // 退出动力后重新连接，回到默认值。
  gate.update({Source::Pad, Action::Stop}, 4360);
  ASSERT_EQ(gate.tick(4360).request, Request::Disarm);
  gate.onAck(Request::Disarm, true, 4370);
  gate.onStatus({false, true, false, 4380001, 0, 0, 1}, 4380);
  ASSERT_TRUE(gate.resetSession(4380));
  EXPECT_EQ(gate.limitPercent(), 20);

  // 飞控由别处解锁时，这次连接没有接管，也不能改。
  OutputGate external(example(), 20, 750);
  external.onStatus({true, false, false, 1000, 0, 1, 1}, 1);
  external.update(asking(center, 90), 10);
  EXPECT_EQ(external.reason(), "need_disarmed");
  EXPECT_EQ(external.limitPercent(), 20);
}

TEST(Output, BothButtonsNeedContinuousSamplesAndReleasedTriggers)
{
  for (const auto &interruption : {center, Input{Source::Pad, Action::Shoulder},
                                   Input{Source::Pad, Action::ArmHold, {0, 0, 0, 0, 500, 500}},
                                   Input{Source::Pad, Action::ArmHold, {0, 101, 0, 0}}})
  {
    OutputGate gate(example(), 20, 750);
    for (TimeMs t = 0; t <= 2150; t += 50)
    {
      gate.onStatus({false, false, false, t * 1000 + 1, 0}, t);
      gate.update(t == 0 ? center : t == 2000 ? interruption : hold, t);
      EXPECT_EQ(gate.tick(t).request, Request::None);
    }
    EXPECT_LT(gate.heldMs(2150), 200u);
  }
}

TEST(Output, LateArmAfterXNeverEnablesAndRejectionDoesNotRetry)
{
  for (const bool cancel : {false, true})
  {
    OutputGate gate(example(), 20, 750);
    for (TimeMs t = 0; t <= 2050; t += 50)
    {
      gate.onStatus({false, true, false, t * 1000 + 1, 0, 0, 1}, t);
      gate.update(t == 0 ? center : hold, t);
      ASSERT_EQ(gate.tick(t).request, t == 2050 ? Request::Arm : Request::None);
    }
    if (cancel)
    {
      gate.update({Source::Pad, Action::Disarm}, 2070);
      EXPECT_EQ(gate.tick(2070).request, Request::Disarm);
      gate.onAck(Request::Arm, true, 2080);
      gate.onStatus({true, true, false, 2090001, 0, 2060000, 1}, 2090);
      EXPECT_EQ(gate.pending(), Request::Disarm);
    }
    else
    {
      gate.onAck(Request::Arm, false, 2070);
      EXPECT_TRUE(gate.tick(2070).terminal);
      EXPECT_EQ(gate.reason(), "arm_rejected");
    }
    gate.update(center, 2100);
    gate.update(forward, 2120);
    const auto d = gate.tick(2120);
    EXPECT_FALSE(d.enabled);
    EXPECT_NE(d.request, Request::Arm);
    expectZero(d.control);
  }
}

TEST(Output, LateAckCannotConfirmAnotherFlightEpoch)
{
  // 先收到解锁状态，ACK 被延迟。在此期间飞控上锁、再次解锁或重新进入
  // Offboard 时，即使旧 ACK 随后到达也不能成为新一轮的驾驶许可。
  for (const auto &next : {Status{true, true, false, 2090001, 0, 2080000, 1},
                           Status{true, true, false, 2090001, 0, 2060000, 2080000},
                           Status{false, true, false, 2090001, 0, 0, 1}})
  {
    OutputGate gate(example(), 20, 750);
    for (TimeMs t = 0; t <= 2050; t += 50)
    {
      gate.onStatus({false, true, false, t * 1000 + 1, 0, 0, 1}, t);
      gate.update(t == 0 ? center : hold, t);
      ASSERT_EQ(gate.tick(t).request, t == 2050 ? Request::Arm : Request::None);
    }
    gate.onStatus({true, true, false, 2070001, 0, 2060000, 1}, 2070);
    gate.onStatus(next, 2090);
    gate.onAck(Request::Arm, true, 2095);
    gate.update(center, 2100);
    const auto stop = gate.tick(2100);
    EXPECT_TRUE(stop.terminal);
    EXPECT_FALSE(stop.heartbeat);
    if (next.armed)
    {
      EXPECT_EQ(stop.request, Request::Disarm);
    }
    gate.update(forward, 2120);
    const auto d = gate.tick(2120);
    EXPECT_FALSE(d.enabled);
    expectZero(d.control);
  }
}

TEST(Output, LostInputStaleHeartbeatAndNoAutomaticRecovery)
{
  for (const bool stall_output : {false, true})
  {
    OutputGate gate(example(), 20, 750);
    prepare(gate);
    if (stall_output)
    {
      gate.update(forward, 3400);
      gate.update(forward, 3470);
    }
    else
    {
      ASSERT_TRUE(gate.tick(3469).enabled); // 149 ms，尚未到期
    }
    const auto d = gate.tick(3470);
    EXPECT_TRUE(d.terminal);
    EXPECT_EQ(d.reason, stall_output ? "output_timeout" : "input_timeout");
    EXPECT_FALSE(d.heartbeat);
    EXPECT_TRUE(d.motors);
    expectZero(d.control);
    gate.onStatus({true, true, false, 3480001, 0}, 3480);
    gate.update(center, 3480);
    gate.update(hold, 3490);
    gate.update(forward, 3500);
    EXPECT_FALSE(gate.tick(3500).enabled);
  }
}

TEST(Output, StatusTimeoutIsNotExtendedByDuplicates)
{
  OutputGate gate(example(), 20, 750);
  prepare(gate);
  for (TimeMs t = 3360; t < 4010; t += 50)
  {
    gate.onStatus({true, true, false, 3260001, 0, 3210000, 3140000}, t);
    gate.update(forward, t);
    ASSERT_TRUE(gate.tick(t).enabled);
  }
  // 即使恰在超时边界到达一条新报告，也不能把已经过期的会话延长。
  gate.onStatus({true, true, false, 4010001, 0}, 4010);
  auto d = gate.tick(4010);
  EXPECT_TRUE(d.terminal);
  EXPECT_EQ(d.reason, "status_timeout");
  expectZero(d.control);
}

TEST(Output, FailClosedOnWrongModeArmingAndFailsafe)
{
  for (const auto &s : {Status{false, true}, Status{true, false}, Status{true, true, true}})
  {
    OutputGate gate(example(), 20, 750);
    prepare(gate);
    auto status = s;
    status.stamp_us = 3340001;
    gate.onStatus(status, 3340);
    const auto d = gate.tick(3340);
    EXPECT_TRUE(d.terminal);
    EXPECT_FALSE(d.heartbeat);
    EXPECT_FALSE(d.motors);
    // 飞控自行上锁由新状态证明。掉出 Offboard 或进入保护时，仍应尝试普通上锁。
    EXPECT_EQ(d.request, s.armed ? Request::Disarm : Request::None);
    EXPECT_EQ(d.reason, s.armed ? "flight_state_lost" : "flight_disarmed");
    expectZero(d.control);
  }
  OutputGate gate(example(), 20, 750);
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
  OutputGate gate(example(), 20, 750);
  prepare(gate);
  gate.onStatus({false, false, false, 3260001, 80}, 3340);
  const auto d = gate.tick(3340);
  EXPECT_TRUE(d.terminal);
  EXPECT_FALSE(d.heartbeat);
  EXPECT_FALSE(d.motors);
  EXPECT_EQ(d.reason, "conflicting_status");
  EXPECT_EQ(d.request, Request::Disarm);
  expectZero(d.control);
}

TEST(Output, RequireBothFlightEpochsBeforeTakingControl)
{
  for (const auto &s : {Status{true, true, false, 1200001, 0, 0, 1140000},
                        Status{true, true, false, 1200001, 0, 1150000, 0}})
  {
    OutputGate gate(example(), 20, 750);
    prime(gate);
    gate.onStatus(s, 1200);
    const auto d = gate.tick(1200);
    EXPECT_TRUE(d.terminal);
    EXPECT_EQ(d.reason, "missing_flight_epoch");
    EXPECT_FALSE(d.heartbeat || d.enabled);
  }
}

TEST(Output, ReArmOrModeRoundTripCannotInheritHeldStick)
{
  // 即使中间那份上锁或退出 Offboard 的状态未能送达，也能从切换时刻识别。
  for (const bool rearm : {false, true})
  {
    for (const bool duplicate_stamp : {false, true})
    {
      OutputGate gate(example(), 20, 750);
      prepare(gate);
      Status s{true, true, false, duplicate_stamp ? 3260001 : 3340001, 0, 3210000, 3140000};
      if (rearm)
      {
        s.armed_us += 10000;
      }
      else
      {
        s.mode_us += 10000;
      }
      gate.onStatus(s, 3340);
      for (TimeMs t = 3340; t < 3640; t += 20)
      {
        gate.update(forward, t);
        const auto d = gate.tick(t);
        EXPECT_TRUE(d.terminal);
        EXPECT_FALSE(d.heartbeat || d.enabled);
        EXPECT_EQ(d.reason, "flight_epoch_changed");
        EXPECT_EQ(d.request, t == 3340 ? Request::Disarm : Request::None);
        EXPECT_EQ(d.motors, t < 3440);
        expectZero(d.control);
        if (d.motors)
        {
          gate.noteNeutralPublished();
        }
      }
    }
  }
}

TEST(Output, LockRequiresReportAfterPressAndHeldXDoesNotRestartIt)
{
  OutputGate gate(example(), 20, 750);
  gate.onStatus({false, false, false, 1000, 0}, 1);
  const Input x{Source::Pad, Action::Disarm};
  gate.update(x, 20);
  EXPECT_EQ(gate.tick(20).request, Request::Disarm);
  gate.onAck(Request::Disarm, true, 25);
  gate.onStatus({false, false, false, 14000, 16}, 30); // 按键之前采样，按键之后才到
  gate.update(x, 40);
  EXPECT_EQ(gate.reason(), "disarming");
  gate.onStatus({false, false, false, 55000, 0}, 55);
  for (TimeMs t = 60; t <= 300; t += 20)
  {
    gate.update(x, t);
    EXPECT_EQ(gate.reason(), "disarmed");
    EXPECT_EQ(gate.tick(t).request, Request::None);
  }
  gate.update(center, 320);
  gate.update(x, 340);
  EXPECT_EQ(gate.tick(340).request, Request::Disarm);
  EXPECT_EQ(gate.reason(), "disarming");
}

TEST(Output, ExternalArmIsNeverTakenOverButXAndExitCanLock)
{
  for (const auto action : {Action::Disarm, Action::Stop})
  {
    OutputGate gate(example(), 20, 750);
    gate.onStatus({true, false, false, 1000, 0, 1, 1}, 1);
    // 待命时任意外部解锁不该触发电机、模式或命令。
    EXPECT_EQ(gate.tick(1).request, Request::None);
    ASSERT_TRUE(gate.resetSession(2));
    gate.update(center, 10);
    gate.update(hold, 40);
    EXPECT_FALSE(gate.tick(40).heartbeat);
    EXPECT_EQ(gate.reason(), "need_disarmed");
    gate.update({Source::Pad, action}, 50);
    const auto d = gate.tick(50);
    EXPECT_EQ(d.request, Request::Disarm);
    EXPECT_FALSE(d.enabled || d.heartbeat || d.motors);
    EXPECT_EQ(d.terminal, action == Action::Stop);
    gate.onAck(Request::Disarm, true, 60);
    gate.onStatus({false, false, false, 70000, 0}, 70);
    EXPECT_EQ(gate.pending(), Request::None);
    EXPECT_EQ(gate.lockState(70), "disarmed");
  }
}

TEST(Output, ExternalArmDisconnectDoesNotRequireFirstStickSample)
{
  // 已接管的会话既可能丢掉第一帧，也可能在运行中失去输入。两者均只请求普通上锁，
  // 不发送 Offboard 心跳或电机帧。未接管时仅收到外部解锁状态不产生请求。
  for (const auto action : {Action::Lost, Action::Steer})
  {
    OutputGate gate(example(), 20, 750);
    gate.onStatus({true, false, false, 1000, 0, 1, 1}, 1);
    EXPECT_EQ(gate.tick(1).request, Request::None);
    ASSERT_TRUE(gate.resetSession(2));
    gate.update({Source::Pad, action}, 10);
    const auto d = gate.tick(action == Action::Lost ? 10 : 160);
    EXPECT_TRUE(d.terminal);
    EXPECT_EQ(d.request, Request::Disarm);
    EXPECT_FALSE(d.enabled || d.heartbeat || d.motors);
  }
}

TEST(Output, DisarmRetriesUntilIndependentLockEvidenceEvenAfterDisconnect)
{
  for (const auto action : {Action::Disarm, Action::Stop})
  {
    for (const bool reject : {false, true})
    {
      OutputGate gate(example(), 20, 750);
      prepare(gate);
      gate.update({Source::Pad, action}, 3340);
      ASSERT_EQ(gate.tick(3340).request, Request::Disarm);
      if (reject)
      {
        gate.onAck(Request::Disarm, false, 3345);
      }
      // 第一次回执丢失或明确被拒。即使有人推杆，也只能在第 500 ms 重发上锁。
      for (TimeMs t = 3360; t <= 3900; t += 20)
      {
        if (t == 3660)
        {
          gate.onStatus({true, true, false, t * 1000, 0, 3210000, 3140000}, t);
        }
        if (action == Action::Disarm)
        {
          gate.update(forward, t);
        }
        const auto d = gate.tick(t);
        EXPECT_EQ(d.request, t == 3840 ? Request::Disarm : Request::None);
        EXPECT_EQ(d.retry, t == 3840);
        EXPECT_FALSE(d.enabled);
        expectZero(d.control);
        if (d.motors)
        {
          gate.noteNeutralPublished();
        }
      }
      // 一份排队的旧上锁报告，源时刻只晚 490 ms，不能代替缺失的 ACK。
      gate.onStatus({false, false, false, 3830000, 80}, 3910);
      ASSERT_EQ(gate.pending(), Request::Disarm);
      gate.onStatus({false, false, false, 3920000, 0}, 3920);
      EXPECT_EQ(gate.pending(), Request::None);
      if (action == Action::Stop)
      {
        ASSERT_TRUE(gate.resetSession(3940));
      }
      else
      {
        EXPECT_EQ(gate.reason(), "disarmed");
      }
      gate.update(forward, 3940);
      EXPECT_FALSE(gate.tick(3940).enabled);
    }
  }
}

TEST(Output, UnconfirmedStopEndsRetriesAndRequiresFreshPermission)
{
  OutputGate gate(example(), 20, 750);
  prepare(gate);
  gate.stop("duplicate_output", 3340);
  for (TimeMs t = 3340; t <= 5500; t += 20)
  {
    const auto d = gate.tick(t);
    EXPECT_TRUE(d.terminal);
    EXPECT_FALSE(d.enabled || d.heartbeat);
    EXPECT_EQ(d.request, (t < 5340 && (t - 3340) % 500 == 0) ? Request::Disarm : Request::None);
    if (d.motors)
    {
      gate.noteNeutralPublished();
    }
  }
  ASSERT_TRUE(gate.resetSession(5520));
  gate.update(center, 5520);
  EXPECT_FALSE(gate.tick(5520).heartbeat);
  gate.update({Source::Pad, Action::Disarm}, 5540);
  EXPECT_EQ(gate.tick(5540).request, Request::Disarm);
}

TEST(Output, FailsafeWhileLockingMustAlsoWithdrawHeartbeat)
{
  OutputGate gate(example(), 20, 750);
  prepare(gate);
  gate.update({Source::Pad, Action::Disarm}, 3340);
  ASSERT_EQ(gate.tick(3340).request, Request::Disarm);
  gate.onAck(Request::Disarm, true, 3350);
  gate.onStatus({false, false, true, 3360000, 0}, 3360);
  const auto d = gate.tick(3360);
  EXPECT_TRUE(d.terminal);
  EXPECT_FALSE(d.motors || d.heartbeat);
  EXPECT_EQ(gate.pending(), Request::None);
}

TEST(Output, DryRunNeverWaitsForAnAckOrRequestsArm)
{
  OutputGate gate(example(), 20, 750, true);
  for (TimeMs t = 0; t <= 2050; t += 50)
  {
    gate.onStatus({false, false, false, t * 1000 + 1, 0}, t);
    gate.update(t ? hold : center, t);
    const auto d = gate.tick(t);
    EXPECT_EQ(d.request, Request::None);
    EXPECT_FALSE(d.enabled);
  }
  EXPECT_EQ(gate.reason(), "dry_run");
}

TEST(Output, ExplainWhyPrestreamCannotStart)
{
  OutputGate gate(example(), 20, 750);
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
    OutputGate gate(example(), 20, 750);
    prepare(gate);
    gate.update(input, 3340);
    const auto d = gate.tick(3340);
    EXPECT_TRUE(d.terminal);
    EXPECT_FALSE(d.enabled);
    expectZero(d.control);
  }
}
} // namespace
} // namespace rov_auv2::output
