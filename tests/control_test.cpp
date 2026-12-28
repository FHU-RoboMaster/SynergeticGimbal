#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

#include "../SynergeticGimbal.hpp"

using namespace Synergetic;

static SynergeticControlParam Calibration()
{
  SynergeticControlParam p;
  p.calibrated = true;
  p.small_min = -0.5f;
  p.small_max = 0.6f;
  p.pit_min = -0.2f;
  p.pit_max = 0.4f;
  p.big_ratio = 4;
  p.pid_pit_angle = {1, 8, 0, 0, 0, 10, false};
  p.pid_yaw_angle = {1, 12, 0, 0, 0, 10, true};
  p.pid_yaw_omega = p.pid_pit_omega = {1, 1, 1, 0, 0.5f, 2, false};
  p.pid_big_follow = {1, 4, 0, 0, 0, 1, false};
  p.pid_big_omega = {1, 1.4f, 0, 0, 0, 0.5f, false};
  return p;
}

static Sample Ready(uint64_t now = 200000)
{
  Sample s{};
  s.now = s.head_gyro_stamp = s.head_euler_stamp = s.big_gyro_stamp = s.big_euler_stamp =
      s.command_stamp = s.small_stamp = s.pit_stamp = s.big_stamp = now;
  s.period = 1000;
  s.small_state = s.big_state = s.pit_state = 1;
  s.manual_online = s.small_ok = s.pit_ok = s.big_ok = true;
  return s;
}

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
  p.big_travel = 0.8f;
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
  s.big_position = -3.12f;
  Near(geared.Step(Mode::FOLLOW, s).big, (p.big_period - 6.22f) / 4);
  s.big_ok = false;
  Off(geared.Step(Mode::RELAX, s));
  s.big_ok = true;
  assert(geared.Step(Mode::FOLLOW, s).fault == Fault::DATUM_LOST);
}

static void Limits(float angle_i)
{
  for (float sign : {-1.0f, 1.0f})
  {
    auto p = Calibration();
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
  Arming();
  Rearming();
  Tracking();
  Limits(0);
  Limits(15);
  InertialHold();
  std::puts("SynergeticGimbal: safety, arming, tracking, limits and hold passed");
}
