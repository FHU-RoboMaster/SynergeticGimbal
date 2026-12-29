#pragma once

#include "../SynergeticGimbal.hpp"

inline SynergeticControlParam Calibration()
{
  SynergeticControlParam p;
  p.calibrated = true;
  p.small_min = -0.5f;
  p.small_max = 0.6f;
  p.pit_min = -0.2f;
  p.pit_max = 0.4f;
  p.big_ratio = 4;
  p.big_unlimited = true;
  p.pid_pit_angle = {1, 8, 0, 0, 0, 10, false};
  p.pid_yaw_angle = {1, 12, 0, 0, 0, 10, true};
  p.pid_yaw_omega = p.pid_pit_omega = {1, 1, 1, 0, 0.5f, 2, false};
  p.pid_big_follow = {1, 4, 0, 0, 0, 1, false};
  p.pid_big_omega = {1, 1.4f, 0, 0, 0, 0.5f, false};
  return p;
}

inline Synergetic::Sample Ready(uint64_t now = 200000)
{
  Synergetic::Sample s{};
  s.now = s.head_gyro_stamp = s.head_euler_stamp = s.big_gyro_stamp = s.big_euler_stamp =
      s.command_stamp = s.small_stamp = s.pit_stamp = s.big_stamp = now;
  s.period = 1000;
  s.small_state = s.big_state = s.pit_state = 1;
  s.manual_online = s.small_ok = s.pit_ok = s.big_ok = true;
  return s;
}
