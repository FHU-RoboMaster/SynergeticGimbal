#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "pid.hpp"

/// @brief 三轴关节与控制参数。 / Joint calibration and control settings.
struct SynergeticControlParam
{
  bool calibrated = false;        ///< 标定确认 / Explicit calibration approval
  bool allow_continuous = false;  ///< 允许连续旋转 / Permit continuous rotation
  float small_zero = 0;           ///< 小轴对中编码器角 / Small encoder center (rad)
  float small_min = 0;            ///< 小轴负向软限位 / Lower small travel (rad)
  float small_max = 0;            ///< 小轴正向软限位 / Upper small travel (rad)
  float big_zero = 0;             ///< 大轴电机零点 / Big motor datum (rad)
  float big_ratio = 0;            ///< 电机角对关节角之比 / Motor radians per joint radian
  float big_period =
      0;  ///< 反馈回绕周期，零表示连续位置 / Feedback period, 0 for continuous
  float big_travel =
      0;  ///< 大轴相对行程，零仅用于无限位 / Symmetric travel, 0 for continuous
  float follow_sign = 1;   ///< 随动方向 / Follow polarity (+1 or -1)
  float deadband = 0.03f;  ///< 随动死区 / Center deadband (rad)
  float pit_zero = 0;      ///< 俯仰中位 / Pitch datum (rad)
  float pit_min = 0;       ///< 俯仰编码器下界 / Lower pitch encoder angle (rad)
  float pit_max = 0;       ///< 俯仰编码器上界 / Upper pitch encoder angle (rad)
  float pit_sign = -1;     ///< 电机角到俯仰正方向 / Encoder to pitch polarity
  float yaw_rate = 1;      ///< 满杆偏航速度 / Full-stick yaw (rad/s)
  float pit_rate = 1;      ///< 满杆俯仰速度 / Full-stick pitch (rad/s)
  LibXR::PID<float>::Param pid_yaw_angle{};   ///< 头部角度 / Head angle to rate
  LibXR::PID<float>::Param pid_yaw_omega{};   ///< 头部速度 / Head rate to torque
  LibXR::PID<float>::Param pid_pit_angle{};   ///< 俯仰角度 / Pitch angle to rate
  LibXR::PID<float>::Param pid_pit_omega{};   ///< 俯仰速度 / Pitch rate to torque
  LibXR::PID<float>::Param pid_big_follow{};  ///< 偏角到大轴速度 / Offset to big rate
  LibXR::PID<float>::Param pid_big_omega{};   ///< 大轴速度 / Big rate to torque
};

namespace Synergetic
{
/// @brief 输入请求。 / Requested operating mode.
enum class Mode : uint32_t
{
  RELAX,      ///< 三轴放松 / Release all axes
  FOLLOW,     ///< 大轴随动 / Follow head offset
  CONTINUOUS  ///< 要求大轴允许连续转动 / Require unrestricted platform rotation
};

/// @brief 控制状态。 / Control state.
enum class State : uint8_t
{
  RELAX,
  ENABLING,
  ACTIVE,
  FAULT
};

/// @brief 锁存的停机原因。 / Latched shutdown reason.
enum class Fault : uint8_t
{
  NONE,
  CONFIG,
  CONTINUOUS_BLOCKED,
  COMMAND,
  IMU,
  MOTOR,
  TEMPERATURE,
  TIMING,
  DATUM_LOST,
  TRAVEL,
  ENABLE_TIMEOUT,
  OUTPUT
};

/// @brief 单拍采样，角度为 rad，时间为 us。 / Single sample in radians and microseconds.
struct Sample
{
  uint64_t now{}, period{}, command_stamp{}, head_euler_stamp{}, head_gyro_stamp{},
      big_euler_stamp{}, big_gyro_stamp{}, small_stamp{};
  float yaw{}, pitch{}, gyro_z{}, gyro_y{}, big_yaw{}, big_rate{};
  float small_position{}, big_position{}, pit_position{};
  float small_temp{}, big_temp{}, pit_temp{};
  float yaw_stick{}, pit_stick{};
  bool manual_online{}, small_ok{}, pit_ok{}, big_ok{};
  uint8_t small_state{}, pit_state{}, big_state{};
};

/// @brief 本拍输出及诊断。 / Output and diagnostics for one tick.
struct Output
{
  State state = State::RELAX;
  Fault fault = Fault::NONE;
  float raw_small{}, raw_big{}, raw_pit{};  ///< 标定读数 / Motor angles for calibration
  float small{}, big{}, pit{};              ///< 关节相对角 / Relative joint angles (rad)
  float yaw_target{}, pit_target{};         ///< 惯性目标 / Inertial targets (rad)
  float big_rate_target{};  ///< 平台速度目标 / Platform rate target (rad/s)
  float yaw_torque{}, pit_torque{}, big_torque{};  ///< 电机请求 / Torque requests (N m)
};

inline float Wrap(float angle)
{
  return std::remainder(angle, static_cast<float>(LibXR::TWO_PI));
}

inline bool Fresh(uint64_t now, uint64_t stamp, uint64_t limit)
{
  return stamp != 0 && stamp <= now && now - stamp <= limit;
}

/// @brief 由云台线程独占的三轴控制器。 / Three axes owned by one control task.
class Controller
{
 public:
  /// @param p 标定参数，按值保存 / Calibration copied on construction
  explicit Controller(const SynergeticControlParam& p)
      : p_(p),
        yaw_angle_(p.pid_yaw_angle),
        yaw_rate_(p.pid_yaw_omega),
        pit_angle_(p.pid_pit_angle),
        pit_rate_(p.pid_pit_omega),
        follow_(p.pid_big_follow),
        big_rate_(p.pid_big_omega),
        valid_(Configured(p))
  {
  }

  /// @brief 一拍的控制和联锁。 / Evaluate control and interlocks for one sample.
  /// @param mode 期望模式 / Requested mode
  /// @param s 时间对齐的反馈 / Feedback for this tick
  /// @return 仅 ACTIVE 可输出力矩 / Only ACTIVE permits torque
  Output Step(Mode mode, const Sample& s)
  {
    Output out{};
    out.raw_small = s.small_position;
    out.raw_big = s.big_position;
    out.raw_pit = s.pit_position;
    out.small = Wrap(s.small_position - p_.small_zero);
    out.pit = Wrap(s.pit_position - p_.pit_zero);
    if (valid_) TrackPosition(s);
    out.big = Wrap(big_joint_);
    if (mode == Mode::RELAX)
    {
      Reset();
      fault_ = Fault::NONE;
      return out;
    }
    if (fault_ == Fault::NONE) fault_ = Check(mode, s, out);
    if (fault_ != Fault::NONE) return Stop(out, fault_);

    if (s.pit_state == 0 || s.big_state == 0)
    {
      if (active_) return Stop(out, Fault::MOTOR);
      if (!enabling_) enable_start_ = s.now;
      enabling_ = true;
      if (s.now - enable_start_ >= 100000) return Stop(out, Fault::ENABLE_TIMEOUT);
      out.state = State::ENABLING;
      return out;
    }
    if (!active_)
    {
      active_ = true;
      enabling_ = false;
      yaw_target_ = s.yaw;
      pit_target_ = s.pitch;
    }
    const float dt = static_cast<float>(s.period) * 1e-6f;
    const float yaw_step = std::clamp(s.yaw_stick, -1.0f, 1.0f) * p_.yaw_rate * dt;
    const float pit_step = std::clamp(s.pit_stick, -1.0f, 1.0f) * p_.pit_rate * dt;
    const float yaw_error =
        std::clamp(Wrap(yaw_target_ + yaw_step - s.yaw), p_.small_min - out.small,
                   p_.small_max - out.small);
    yaw_target_ = Wrap(s.yaw + yaw_error);
    const float low = Wrap(p_.pit_min - p_.pit_zero);
    const float high = Wrap(p_.pit_max - p_.pit_zero);
    const float pit_demand = out.pit + (pit_target_ + pit_step - s.pitch) * p_.pit_sign;
    const float pit_error = (std::clamp(pit_demand, low, high) - out.pit) * p_.pit_sign;
    pit_target_ = s.pitch + pit_error;
    out.yaw_target = yaw_target_;
    out.pit_target = pit_target_;

    const float yaw_feedback = s.gyro_z / std::max(std::cos(s.pitch), 0.2f);
    const float yaw_sp = yaw_angle_.Calculate(yaw_error, 0.0f, yaw_feedback, dt);
    const float pit_sp = pit_angle_.Calculate(pit_error, 0.0f, s.gyro_y, dt);
    out.yaw_torque = yaw_rate_.Calculate(yaw_sp, yaw_feedback, dt);
    out.pit_torque = p_.pit_sign * pit_rate_.Calculate(pit_sp, s.gyro_y, dt);

    // 死区内大轴仍闭环保持零惯性角速度。 / Brake in the inertial frame inside the band.
    if (std::abs(out.small) > p_.deadband)
      out.big_rate_target = follow_.Calculate(0, -p_.follow_sign * out.small, dt);
    else
      follow_.Reset();
    out.big_torque = big_rate_.Calculate(out.big_rate_target, s.big_rate, dt);
    if (!std::isfinite(yaw_sp) || !std::isfinite(pit_sp) ||
        !std::isfinite(out.big_rate_target) || !std::isfinite(out.yaw_torque) ||
        !std::isfinite(out.pit_torque) || !std::isfinite(out.big_torque))
      return Stop(out, Fault::OUTPUT);

    // 禁止积分推向限位外。 / Block outward integral at travel stops.
    GuardTravel(out.small, p_.small_min, p_.small_max, out.yaw_torque, yaw_rate_);
    GuardTravel(out.pit, low, high, out.pit_torque, pit_rate_);
    out.state = State::ACTIVE;
    return out;
  }

 private:
  static bool ValidPid(const LibXR::PID<float>::Param& v)
  {
    return std::isfinite(v.k) && v.k > 0 && std::isfinite(v.p) && v.p > 0 &&
           std::isfinite(v.i) && v.i >= 0 && std::isfinite(v.d) && v.d >= 0 &&
           std::isfinite(v.i_limit) && v.i_limit >= 0 && std::isfinite(v.out_limit) &&
           v.out_limit > LibXR::PID_SIGMA;
  }

  static bool Configured(const SynergeticControlParam& p)
  {
    const float low = Wrap(p.pit_min - p.pit_zero);
    const float high = Wrap(p.pit_max - p.pit_zero);
    return p.calibrated && std::isfinite(p.big_zero) && std::isfinite(p.small_zero) &&
           std::isfinite(p.big_ratio) && p.big_ratio > 0 && std::isfinite(p.big_period) &&
           p.big_period >= 0 && std::isfinite(p.big_travel) && p.big_travel >= 0 &&
           std::abs(p.pit_sign) == 1 && std::abs(p.follow_sign) == 1 && p.deadband >= 0 &&
           p.small_min < -p.deadband && p.small_max > p.deadband &&
           p.small_min > -LibXR::PI && p.small_max < LibXR::PI && low < 0 && high > 0 &&
           high - low < LibXR::PI && p.yaw_rate > 0 &&
           p.yaw_rate <= p.pid_big_follow.out_limit && p.pit_rate > 0 &&
           p.pit_rate <= p.pid_pit_angle.out_limit && ValidPid(p.pid_yaw_angle) &&
           ValidPid(p.pid_yaw_omega) && ValidPid(p.pid_pit_angle) &&
           ValidPid(p.pid_pit_omega) && ValidPid(p.pid_big_follow) &&
           ValidPid(p.pid_big_omega) && !p.pid_big_follow.cycle &&
           !p.pid_big_omega.cycle && !p.pid_pit_omega.cycle && !p.pid_yaw_omega.cycle &&
           p.pid_yaw_omega.out_limit <= 0.741f * 3.0f;
  }

  void TrackPosition(const Sample& s)
  {
    // 只在上电时选取最近零点的圈。掉线后无法推断丢失的圈数。
    // Choose the nearest turn at boot. A gap can hide entire revolutions.
    if (!s.big_ok || !std::isfinite(s.big_position) || s.period > 50000)
    {
      if (have_position_ && p_.big_period > 0) datum_lost_ = true;
      return;
    }
    if (p_.big_period == 0)
      big_joint_ = (s.big_position - p_.big_zero) / p_.big_ratio;
    else
    {
      const float previous = have_position_ ? last_position_ : p_.big_zero;
      big_joint_ +=
          std::remainder(s.big_position - previous, p_.big_period) / p_.big_ratio;
      if (p_.big_travel == 0) big_joint_ = Wrap(big_joint_);
    }
    last_position_ = s.big_position;
    have_position_ = true;
  }

  Fault Check(Mode mode, const Sample& s, const Output& out) const
  {
    if (!valid_) return Fault::CONFIG;
    if (mode == Mode::CONTINUOUS && (!p_.allow_continuous || p_.big_travel > 0))
      return Fault::CONTINUOUS_BLOCKED;
    if (!s.period || s.period > 10000) return Fault::TIMING;
    if (!s.manual_online || !Fresh(s.now, s.command_stamp, 100000) ||
        !std::isfinite(s.yaw_stick) || !std::isfinite(s.pit_stick))
      return Fault::COMMAND;
    if (!Fresh(s.now, s.head_gyro_stamp, 50000) ||
        !Fresh(s.now, s.head_euler_stamp, 50000) ||
        !Fresh(s.now, s.big_gyro_stamp, 50000) ||
        !Fresh(s.now, s.big_euler_stamp, 50000) || !std::isfinite(s.yaw) ||
        !std::isfinite(s.pitch) || !std::isfinite(s.gyro_z) || !std::isfinite(s.gyro_y) ||
        !std::isfinite(s.big_yaw) || !std::isfinite(s.big_rate))
      return Fault::IMU;
    if (!s.big_ok || !s.pit_ok || !s.small_ok || !Fresh(s.now, s.small_stamp, 50000) ||
        s.small_state != 1 || s.pit_state > 1 || s.big_state > 1 ||
        !std::isfinite(out.small) || !std::isfinite(out.pit) ||
        !std::isfinite(s.big_position) || !std::isfinite(out.big))
      return Fault::MOTOR;
    if (!std::isfinite(s.big_temp) || !std::isfinite(s.small_temp) ||
        !std::isfinite(s.pit_temp) || s.small_temp > 75 || s.big_temp > 90 ||
        s.pit_temp > 90)
      return Fault::TEMPERATURE;
    if (datum_lost_ || !have_position_) return Fault::DATUM_LOST;
    if ((p_.big_travel > 0 && std::abs(big_joint_) >= p_.big_travel) ||
        out.small < p_.small_min - 0.05f || out.small > p_.small_max + 0.05f ||
        out.pit < Wrap(p_.pit_min - p_.pit_zero) - 0.05f ||
        out.pit > Wrap(p_.pit_max - p_.pit_zero) + 0.05f)
      return Fault::TRAVEL;
    return Fault::NONE;
  }

  static void GuardTravel(float angle, float lo, float hi, float& torque,
                          LibXR::PID<float>& rate)
  {
    if ((angle <= lo && torque < 0) || (angle >= hi && torque > 0))
    {
      torque = 0;
      rate.SetIntegralError(0);
    }
  }

  void Reset()
  {
    if (active_)
    {
      yaw_angle_.Reset();
      yaw_rate_.Reset();
      pit_angle_.Reset();
      pit_rate_.Reset();
      follow_.Reset();
      big_rate_.Reset();
    }
    active_ = enabling_ = false;
  }

  Output Stop(Output out, Fault reason)
  {
    Reset();
    fault_ = reason;
    out.state = State::FAULT;
    out.fault = reason;
    out.yaw_torque = out.pit_torque = out.big_torque = 0;
    return out;
  }

  const SynergeticControlParam p_;
  LibXR::PID<float> yaw_angle_, yaw_rate_, pit_angle_, pit_rate_, follow_, big_rate_;
  const bool valid_;
  bool active_{}, enabling_{}, have_position_{}, datum_lost_{};
  Fault fault_ = Fault::NONE;
  uint64_t enable_start_{};
  float yaw_target_{}, pit_target_{}, big_joint_{}, last_position_{};
};
}  // namespace Synergetic
