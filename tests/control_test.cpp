#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

#include "../SynergeticControl.hpp"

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
      s.command_stamp = s.small_stamp = now;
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

static void ExpectFault(Sample bad, Fault expected)
{
  Controller c(Calibration());
  assert(c.Step(Mode::FOLLOW, Ready()).state == State::ACTIVE);
  const auto out = c.Step(Mode::FOLLOW, bad);
  Off(out);
  assert(out.state == State::FAULT && out.fault == expected);
  assert(c.Step(Mode::FOLLOW, Ready()).fault == expected);
  Off(c.Step(Mode::RELAX, Ready()));
  auto next = Ready();
  next.yaw = -1.8f;
  const auto resumed = c.Step(Mode::FOLLOW, next);
  assert(resumed.state == State::ACTIVE);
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
  assert(Controller(p).Step(Mode::CONTINUOUS, s).state == State::ACTIVE);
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
  s = Ready();
  s.small_stamp = 0;
  ExpectFault(s, Fault::MOTOR);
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
  Controller c(Calibration());
  auto s = Ready();
  s.big_state = s.pit_state = 0;
  const auto out = c.Step(Mode::FOLLOW, s);
  Off(out);
  assert(out.state == State::ENABLING);
  s.pit_state = 1;
  Off(c.Step(Mode::FOLLOW, s));
  s.big_state = 1;
  assert(c.Step(Mode::FOLLOW, s).state == State::ACTIVE);
  Off(c.Step(Mode::RELAX, s));
  s.pit_state = 0;
  Off(c.Step(Mode::FOLLOW, s));
  s = Ready(300000);
  s.pit_state = 0;
  assert(c.Step(Mode::FOLLOW, s).fault == Fault::ENABLE_TIMEOUT);
}

static void Tracking()
{
  auto p = Calibration();
  auto s = Ready();
  s.big_position = 1.2f;
  s.small_position = 0.2f;
  auto out = Controller(p).Step(Mode::FOLLOW, s);
  Near(out.big, 0.3f);
  Near(out.big_rate_target, 0.8f);
  Near(out.big_torque, 0.5f);
  Near(out.yaw_torque, 0);
  s.small_position = -0.4f;
  out = Controller(p).Step(Mode::FOLLOW, s);
  Near(out.big_rate_target, -1);
  Near(out.big_torque, -0.5f);
  p.follow_sign = -1;
  Near(Controller(p).Step(Mode::FOLLOW, s).big_rate_target, 1);
  s.small_position = p.deadband;
  s.big_rate = 0.1f;
  out = Controller(p).Step(Mode::FOLLOW, s);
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

static void Limits()
{
  for (float sign : {-1.0f, 1.0f})
  {
    const auto p = Calibration();
    Controller c(p);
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
  crossing.Step(Mode::FOLLOW, s);
  s.yaw = -3.14f;
  auto out = crossing.Step(Mode::FOLLOW, s);
  assert(out.yaw_torque < 0 && out.yaw_torque > -0.1f);
  s = Ready();
  s.small_stamp -= 50001;
  ExpectFault(s, Fault::MOTOR);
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
  Tracking();
  Limits();
  InertialHold();
  std::puts("SynergeticGimbal: safety, arming, tracking, limits and hold passed");
}
