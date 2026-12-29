#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

#include "fixture.hpp"

using namespace Synergetic;

static void Near(float a, float b) { assert(std::abs(a - b) < 1e-5f); }

static void Off(const Output& out)
{
  assert(out.state != State::ACTIVE);
  assert(out.yaw_torque == 0 && out.pit_torque == 0 && out.big_torque == 0);
}

static void Pending(const Output& out)
{
  Off(out);
  assert(out.state == State::ENABLING && out.fault == Fault::NONE);
}

static Output Activate(Controller& c, const Sample& s, Mode mode = Mode::FOLLOW)
{
  Pending(c.Step(mode, Ready(s.now - 1000)));
  const auto out = c.Step(mode, s);
  assert(out.state == State::ACTIVE);
  return out;
}

static void ExpectFault(Sample bad, Fault expected)
{
  Controller c(Calibration());
  Activate(c, Ready(bad.now - 1000));
  const auto out = c.Step(Mode::FOLLOW, bad);
  Off(out);
  assert(out.state == State::FAULT && out.fault == expected);
  assert(c.Step(Mode::FOLLOW, Ready()).fault == expected);
  Off(c.Step(Mode::RELAX, Ready()));
  auto next = Ready(202000);
  next.yaw = -1.8f;
  const auto resumed = Activate(c, next);
  Near(resumed.yaw_target, next.yaw);
  Near(resumed.yaw_torque, 0);
}

static void Safety()
{
  auto p = Calibration();
  auto s = Ready();
  assert(Controller({}).Step(Mode::FOLLOW, s).fault == Fault::CONFIG);
  p.calibrated = false;
  assert(Controller(p).Step(Mode::FOLLOW, s).fault == Fault::CONFIG);
  p = Calibration();
  p.big_ratio = 0;
  assert(Controller(p).Step(Mode::FOLLOW, s).fault == Fault::CONFIG);
  p = Calibration();
  p.pid_big_omega.out_limit = 0;
  assert(Controller(p).Step(Mode::FOLLOW, s).fault == Fault::CONFIG);
  p = Calibration();
  assert(Controller(p).Step(Mode::CONTINUOUS, s).fault == Fault::CONTINUOUS_BLOCKED);
  p.allow_continuous = true;
  Controller continuous(p);
  Activate(continuous, s, Mode::CONTINUOUS);
  p.big_unlimited = false;
  p.big_min = -3.2f;
  p.big_max = 3.2f;
  assert(Controller(p).Step(Mode::CONTINUOUS, s).fault == Fault::CONTINUOUS_BLOCKED);
  s.big_position = 3.3f;
  assert(Controller(p).Step(Mode::FOLLOW, s).fault == Fault::TRAVEL);
  for (auto stamp : {&Sample::head_euler_stamp, &Sample::head_gyro_stamp,
                     &Sample::big_euler_stamp, &Sample::big_gyro_stamp})
  {
    s = Ready();
    s.*stamp -= 50001;
    ExpectFault(s, Fault::IMU);
  }
  for (auto stamp : {&Sample::small_stamp, &Sample::pit_stamp, &Sample::big_stamp})
  {
    s = Ready();
    s.*stamp = 0;
    ExpectFault(s, Fault::MOTOR);
    s.*stamp = s.now - 50001;
    ExpectFault(s, Fault::MOTOR);
    s.*stamp = s.now + 1;
    ExpectFault(s, Fault::MOTOR);
  }
  s = Ready();
  s.command_stamp -= 100001;
  ExpectFault(s, Fault::COMMAND);
  s = Ready();
  s.manual_online = false;
  ExpectFault(s, Fault::COMMAND);
  s = Ready();
  s.period = 11000;
  ExpectFault(s, Fault::TIMING);
  s = Ready();
  s.big_rate = std::numeric_limits<float>::quiet_NaN();
  ExpectFault(s, Fault::IMU);
  s = Ready();
  s.small_temp = 76;
  ExpectFault(s, Fault::TEMPERATURE);
  s = Ready();
  s.pit_state = 8;
  ExpectFault(s, Fault::MOTOR);
  s = Ready();
  s.big_state = 0;
  ExpectFault(s, Fault::MOTOR);
  s = Ready();
  s.small_position = -0.56f;
  ExpectFault(s, Fault::TRAVEL);
}

static void TimingBoundaries()
{
  Controller c(Calibration());
  Activate(c, Ready());

  // 各数据源恰好达到允许的最大年龄。 / Each sample is exactly at its age limit.
  auto s = Ready(210000);
  s.period = 10000;
  s.command_stamp -= 100000;
  s.head_gyro_stamp -= 50000;
  s.big_stamp -= 50000;
  assert(c.Step(Mode::FOLLOW, s).state == State::ACTIVE);

  s = Ready();
  s.command_stamp = 0;
  ExpectFault(s, Fault::COMMAND);
  s.command_stamp = s.now + 1;
  ExpectFault(s, Fault::COMMAND);
  s = Ready();
  s.big_gyro_stamp = s.now + 1;
  ExpectFault(s, Fault::IMU);

  // 多项异常同时出现时，周期故障优先。 / Timing takes priority over input faults.
  s.period = 10001;
  s.manual_online = false;
  ExpectFault(s, Fault::TIMING);
}

// 用 STM32 的回绕上界检查使能和反馈时效。
// Exercise arming and freshness with the STM32 clock's wrap range.
static void ClockWrap()
{
  struct TestClock : LibXR::Timebase
  {
    using Timebase::ConfigureWrapRange;
    using Timebase::GetConfiguredWrapRangeUs;
  };
  constexpr uint64_t WRAP = (uint64_t{1} << 32) * 1000;
  const auto original = TestClock::GetConfiguredWrapRangeUs();
  TestClock::ConfigureWrapRange(WRAP - 1, UINT32_MAX);
  assert(Fresh(500, WRAP - 500, 1000));
  assert(!Fresh(500, WRAP - 501, 1000));
  assert(!Fresh(500, 501, 50000));
  assert(!Fresh(500, 0, 50000));
  assert(!Fresh(500, UINT64_MAX, 50000));

  auto p = Calibration();
  p.big_period = 4;
  Controller c(p);
  Pending(c.Step(Mode::FOLLOW, Ready(WRAP - 1500)));
  auto s = Ready(500);
  s.command_stamp = WRAP - 2000;
  s.pit_stamp = WRAP - 1500;
  Pending(c.Step(Mode::FOLLOW, s));
  s = Ready(1500);
  s.pit_stamp = WRAP - 500;
  assert(c.Step(Mode::FOLLOW, s).state == State::ACTIVE);

  // 使能后跨回绕收到的第一帧也算新反馈。
  // The first post-wrap frame also counts as a new frame for arming.
  Controller crossing(p);
  Pending(crossing.Step(Mode::FOLLOW, Ready(WRAP - 500)));
  assert(crossing.Step(Mode::FOLLOW, Ready(500)).state == State::ACTIVE);

  Controller timeout(p);
  Pending(timeout.Step(Mode::FOLLOW, Ready(WRAP - 50000)));
  assert(timeout.Step(Mode::FOLLOW, Ready(50000)).fault == Fault::ENABLE_TIMEOUT);
  TestClock::ConfigureWrapRange(original, UINT32_MAX);
}

static void FeedbackGap()
{
  auto p = Calibration();
  p.big_period = 4;
  for (uint64_t gap : {50000U, 51000U})
  {
    Controller c(p);
    Activate(c, Ready());
    for (uint64_t t = 1000; t < gap; t += 1000)
    {
      auto cached = Ready(200000 + t);
      cached.big_stamp = 200000;
      assert(c.Step(Mode::FOLLOW, cached).state == State::ACTIVE);
    }
    auto s = Ready(200000 + gap);
    s.big_position = 0.8f;
    const auto out = c.Step(Mode::FOLLOW, s);
    if (gap == 50000)
    {
      assert(out.state == State::ACTIVE);
      Near(out.big, 0.2f);
    }
    else
    {
      Off(out);
      assert(out.fault == Fault::DATUM_LOST);
      Near(out.big, 0);
      Off(c.Step(Mode::RELAX, Ready(252000)));
      assert(c.Step(Mode::FOLLOW, Ready(253000)).fault == Fault::DATUM_LOST);
    }
  }

  // 放松期间也检查丢圈，连续位置反馈则可以重新定位。
  // Track gaps in RELAX too. A continuous encoder supplies an absolute position.
  for (float period : {0.0f, 4.0f})
  {
    p.big_period = period;
    Controller c(p);
    Off(c.Step(Mode::RELAX, Ready()));
    Off(c.Step(Mode::RELAX, Ready(251000)));
    const auto out = c.Step(Mode::FOLLOW, Ready(252000));
    if (period == 0)
      Pending(out);
    else
      assert(out.fault == Fault::DATUM_LOST);
  }
}

static void DerivedOverflow()
{
  Controller c(Calibration());
  auto s = Ready();
  s.yaw_stick = 1;
  assert(Activate(c, s).yaw_torque > 0);
  s = Ready(201000);
  s.gyro_z = std::numeric_limits<float>::max();
  s.pitch = 1.5f;
  const auto out = c.Step(Mode::FOLLOW, s);
  Off(out);
  assert(out.fault == Fault::OUTPUT);
  assert(c.Step(Mode::FOLLOW, Ready(202000)).fault == Fault::OUTPUT);
  Off(c.Step(Mode::RELAX, Ready(203000)));
  Near(Activate(c, Ready(205000)).yaw_torque, 0);

  Controller pitch(Calibration());
  s = Ready();
  s.pitch = std::numeric_limits<float>::max();
  Activate(pitch, s);
  s = Ready(201000);
  s.pitch = -std::numeric_limits<float>::max();
  assert(pitch.Step(Mode::FOLLOW, s).fault == Fault::OUTPUT);
}

static void HalfTurnDirection()
{
  for (bool cycle : {false, true})
  {
    for (float sign : {-1.0f, 1.0f})
    {
      auto p = Calibration();
      p.small_min = -1.9f;
      p.small_max = 1.9f;
      p.pid_yaw_angle.cycle = cycle;
      Controller c(p);
      Activate(c, Ready());
      auto s = Ready(201000);
      s.small_position = -sign * 1.899f;
      s.yaw = -sign * static_cast<float>(LibXR::PI);
      const auto out = c.Step(Mode::FOLLOW, s);
      assert(out.state == State::ACTIVE && sign * out.yaw_torque > 0);
    }
  }
}

static void Arming()
{
  // 第 100 个间隔结束时已等待 99900 µs。 / Last pending tick at 99,900 µs.
  for (uint64_t elapsed : {99999U, 100000U, 100899U})
  {
    Controller c(Calibration());
    for (uint64_t i = 0; i <= 100; ++i)
    {
      auto s = Ready(200000 + 999 * i);
      s.period = 999;
      s.big_state = 0;
      Pending(c.Step(Mode::FOLLOW, s));
    }
    auto ready = Ready(200000 + elapsed);
    ready.period = elapsed - 99900;
    ready.yaw_stick = 1;
    const auto out = c.Step(Mode::FOLLOW, ready);
    if (elapsed < 100000)
      assert(out.state == State::ACTIVE && out.yaw_torque > 0);
    else
    {
      Off(out);
      assert(out.state == State::FAULT && out.fault == Fault::ENABLE_TIMEOUT);
      assert(c.Step(Mode::FOLLOW, Ready(302000)).fault == Fault::ENABLE_TIMEOUT);
      Off(c.Step(Mode::RELAX, Ready(303000)));
      Activate(c, Ready(305000));
    }
  }

  Controller c(Calibration());
  auto s = Ready();
  s.big_state = s.pit_state = 0;
  Pending(c.Step(Mode::FOLLOW, s));
  s = Ready(300000);
  s.pit_state = 0;
  assert(c.Step(Mode::FOLLOW, s).fault == Fault::ENABLE_TIMEOUT);
}

static void Rearming()
{
  for (auto stamp : {&Sample::pit_stamp, &Sample::big_stamp, &Sample::small_stamp})
  {
    Controller c(Calibration());
    Activate(c, Ready());
    Off(c.Step(Mode::RELAX, Ready(201000)));

    auto cached = Ready(202000);
    cached.yaw_stick = 1;
    cached.pit_stamp = cached.big_stamp = cached.small_stamp = 200000;
    Pending(c.Step(Mode::FOLLOW, cached));
    auto partial = Ready(203000);
    partial.*stamp = 200000;
    Pending(c.Step(Mode::FOLLOW, partial));
    partial = Ready(204000);
    partial.*stamp = cached.now;
    Pending(c.Step(Mode::FOLLOW, partial));

    // 失能回包迟到时仍在使能中。 / A delayed disable reply must not trip MOTOR.
    auto disabled = Ready(205000);
    disabled.pit_state = disabled.big_state = 0;
    Pending(c.Step(Mode::FOLLOW, disabled));
    disabled = Ready(206000);
    disabled.big_state = 0;
    Pending(c.Step(Mode::FOLLOW, disabled));
    auto ready = Ready(207000);
    ready.pit_stamp = 206000;
    ready.yaw_stick = 1;
    const auto out = c.Step(Mode::FOLLOW, ready);
    assert(out.state == State::ACTIVE && out.yaw_torque > 0);
  }
}

static void Tracking()
{
  auto p = Calibration();
  auto s = Ready();
  s.big_position = 1.2f;
  s.small_position = 0.2f;
  Controller c(p);
  auto out = Activate(c, s);
  Near(out.big, 0.3f);
  Near(out.big_rate_target, 0.8f);
  Near(out.big_torque, 0.5f);
  Near(out.yaw_torque, 0);
  s.small_position = -0.4f;
  out = c.Step(Mode::FOLLOW, s);
  Near(out.big_rate_target, -1);
  Near(out.big_torque, -0.5f);
  p.follow_sign = -1;
  Controller reverse(p);
  Near(Activate(reverse, s).big_rate_target, 1);
  s.small_position = p.deadband;
  s.big_rate = 0.1f;
  out = reverse.Step(Mode::FOLLOW, s);
  Near(out.big_rate_target, 0);
  Near(out.big_torque, -0.14f);

  p = Calibration();
  p.big_period = static_cast<float>(LibXR::TWO_PI);
  p.big_zero = 3.1f;
  Controller geared(p);
  s = Ready();
  s.big_position = 3.12f;
  Near(geared.Step(Mode::RELAX, s).big, 0.005f);
  s = Ready(201000);
  s.big_position = -3.12f;
  Near(geared.Step(Mode::FOLLOW, s).big, (p.big_period - 6.22f) / 4);
  s.big_ok = false;
  Off(geared.Step(Mode::RELAX, s));
  s.big_ok = true;
  assert(geared.Step(Mode::FOLLOW, s).fault == Fault::DATUM_LOST);
}

static void WrapBoundaries()
{
  const float pi = static_cast<float>(LibXR::PI);
  for (float sign : {-1.0f, 1.0f})
  {
    // 恰好半圈时保留方向。 / Preserve the direction of an exact half turn.
    assert(Wrap(sign * pi) == sign * pi);
    auto p = Calibration();
    p.big_period = 4.0f;
    Controller c(p);
    auto s = Ready();
    s.big_position = sign * 2.0f;
    Near(c.Step(Mode::RELAX, s).big, sign * 0.5f);
    s = Ready(201000);
    s.big_position = -sign * 1.0f;
    Near(c.Step(Mode::FOLLOW, s).big, sign * 0.75f);
  }

  // 行程检查用累积角，不能用发布给底盘的单圈角。
  // Check travel with the accumulated angle, even after the reported angle wraps.
  auto p = Calibration();
  p.big_period = 4.0f;
  p.big_ratio = 1.0f;
  p.big_unlimited = false;
  p.big_limits_unwrapped = true;
  p.big_min = -5.0f;
  p.big_max = 4.0f;
  Controller c(p);
  auto s = Ready();
  s.big_position = 1.5f;
  Near(Activate(c, s).big, 1.5f);
  s = Ready(201000);
  s.big_position = -1.0f;
  Near(c.Step(Mode::FOLLOW, s).big, 3.0f);
  const auto out = c.Step(Mode::FOLLOW, Ready(202000));
  Near(out.big, Wrap(4.0f));
  Off(out);
  assert(out.fault == Fault::TRAVEL);
}

static void AbsoluteStops()
{
  auto p = Calibration();
  p.small_zero = 3.2581754f;
  p.small_min = 2.8881754f;
  p.small_max = 3.7681754f;
  p.pit_zero = 5.718816f;
  p.pit_min = 5.687f;
  p.pit_max = 6.066f;
  p.big_zero = 1.4283972f;
  p.big_ratio = 1;
  p.big_period = static_cast<float>(LibXR::TWO_PI);
  p.big_unlimited = false;
  auto s = Ready();
  s.small_position = p.small_zero;
  s.pit_position = p.pit_zero;
  s.big_position = p.big_zero;
  // The sentry's pending platform calibration must block even a manual enable.
  assert(Controller(p).Step(Mode::FOLLOW, s).fault == Fault::CONFIG);
  p.big_min = 0.0f;  // Zero itself is a valid absolute reading at one stop.
  p.big_max = -2.8f;
  const Kinematics k(p);
  Near(k.SmallMin(), -0.37f);
  Near(k.SmallMax(), 0.51f);
  Near(k.PitMin(), -0.031816f);
  Near(k.PitMax(), 0.347184f);
  Near(k.BigMin(), -p.big_zero);
  Near(k.BigMax(), p.big_period - 2.8f - p.big_zero);
  Controller c(p);
  Pending(c.Step(Mode::FOLLOW, s));
  s.small_position = p.small_max + 0.06f;
  assert(c.Step(Mode::FOLLOW, s).fault == Fault::TRAVEL);

  for (auto bad : {&SynergeticControlParam::small_min, &SynergeticControlParam::small_max,
                   &SynergeticControlParam::big_min, &SynergeticControlParam::big_max,
                   &SynergeticControlParam::pit_min, &SynergeticControlParam::pit_max})
  {
    auto invalid = p;
    invalid.*bad = std::numeric_limits<float>::quiet_NaN();
    assert(Controller(invalid).Step(Mode::FOLLOW, s).fault == Fault::CONFIG);
  }
  p.big_unlimited = true;
  assert(Controller(p).Step(Mode::FOLLOW, s).fault == Fault::CONFIG);
  p.big_unlimited = false;
  std::swap(p.big_min, p.big_max);
  assert(Controller(p).Step(Mode::FOLLOW, s).fault == Fault::CONFIG);

  // Signed encoder seam, asymmetric stops and a non-unit gear ratio.
  p = Calibration();
  p.big_unlimited = false;
  p.big_period = 4;
  p.big_zero = 1.75f;
  p.big_min = 0.75f;
  p.big_max = -1.75f;
  Near(Kinematics(p).BigMin(), -0.25f);
  Near(Kinematics(p).BigMax(), 0.125f);
  for (float end : {p.big_min, p.big_max})
  {
    Controller bounded(p);
    auto start = Ready(199000);
    start.big_position = p.big_zero;
    Pending(bounded.Step(Mode::FOLLOW, start));
    s = Ready();
    s.big_position = end == p.big_min ? 0.76f : -1.76f;
    assert(bounded.Step(Mode::FOLLOW, s).state == State::ACTIVE);
    s = Ready(201000);
    s.big_position = end;
    auto out = bounded.Step(Mode::FOLLOW, s);
    Off(out);
    assert(out.fault == Fault::TRAVEL);
  }
}

static void Limits(float angle_i)
{
  for (float sign : {-1.0f, 1.0f})
  {
    auto p = Calibration();
    // Both single-turn axes straddle the encoder seam at 0 / 2π.
    p.small_zero = 0.1f;
    p.small_min = static_cast<float>(LibXR::TWO_PI) - 0.4f;
    p.small_max = 0.7f;
    p.pit_zero = 0.1f;
    p.pit_min = static_cast<float>(LibXR::TWO_PI) - 0.1f;
    p.pit_max = 0.5f;
    p.pid_yaw_angle.i = p.pid_pit_angle.i = angle_i;
    p.pid_yaw_angle.i_limit = p.pid_pit_angle.i_limit = 0.5f;
    Controller c(p);
    Pending(c.Step(Mode::FOLLOW, Ready(199000)));
    auto s = Ready();
    s.yaw = sign * 3.14f;
    s.yaw_stick = s.pit_stick = sign;
    s.small_position = (sign > 0 ? p.small_max : p.small_min) - sign * 0.01f;
    s.pit_position = (sign > 0 ? p.pit_min : p.pit_max) + sign * 0.02f;
    Output out{};
    for (int i = 0; i < 100; ++i) out = c.Step(Mode::FOLLOW, s);
    Near(Wrap(out.yaw_target - s.yaw), sign * 0.01f);
    Near(out.pit_target, sign * 0.02f);
    s.small_position = sign > 0 ? p.small_max : p.small_min;
    s.pit_position = sign > 0 ? p.pit_min : p.pit_max;
    out = c.Step(Mode::FOLLOW, s);
    Near(out.yaw_torque, 0);
    Near(out.pit_torque, 0);
    s.yaw_stick = s.pit_stick = -sign;
    out = c.Step(Mode::FOLLOW, s);
    assert(sign * out.yaw_torque < 0 && sign * out.pit_torque > 0);
  }
}

static void InertialHold()
{
  // 平台向头部靠拢，头部保持世界方向。 / Platform catches up with a fixed head.
  Controller c(Calibration());
  Pending(c.Step(Mode::FOLLOW, Ready(199000)));
  for (int i = 0; i <= 20; ++i)
  {
    auto s = Ready(200000 + 1000 * i);
    s.yaw = 0.20f;
    s.big_yaw = i * 0.01f;
    s.big_position = s.big_yaw * 4;
    s.small_position = s.yaw - s.big_yaw;
    const auto out = c.Step(Mode::FOLLOW, s);
    assert(out.state == State::ACTIVE);
    Near(out.big, s.big_yaw);
    Near(out.yaw_target, s.yaw);
    Near(out.yaw_torque, 0);
    Near(out.big_rate_target, s.small_position > 0.03f ? 4 * s.small_position : 0);
  }

  // 头部航向穿过 ±π 后仍应沿短路径返回。 / Shortest path across the yaw seam.
  auto s = Ready();
  s.yaw = 3.14f;
  Controller crossing(Calibration());
  Activate(crossing, s);
  s.yaw = -3.14f;
  auto out = crossing.Step(Mode::FOLLOW, s);
  assert(out.yaw_torque < 0 && out.yaw_torque > -0.1f);
  s = Ready();
  s.big_temp = 91;
  ExpectFault(s, Fault::TEMPERATURE);
  s = Ready();
  s.small_state = 0;
  ExpectFault(s, Fault::MOTOR);
}

int main()
{
  Safety();
  TimingBoundaries();
  ClockWrap();
  FeedbackGap();
  DerivedOverflow();
  HalfTurnDirection();
  Arming();
  Rearming();
  Tracking();
  WrapBoundaries();
  AbsoluteStops();
  Limits(0);
  Limits(15);
  InertialHold();
  std::puts(
      "SynergeticGimbal: safety, timing, arming, tracking, wrap, limits and hold passed");
}
