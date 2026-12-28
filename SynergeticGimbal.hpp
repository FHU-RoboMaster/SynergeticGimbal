#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 单板双偏航与俯仰随动控制 / Single-board dual-yaw and pitch controller
depends:
- id: QDU-Robomaster/CMD
  ref: same-or-dev
- id: QDU-Robomaster/Motor
  ref: same-or-dev
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>

#include "CMD.hpp"
#include "Motor.hpp"
#include "event.hpp"
#include "message.hpp"
#include "pid.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"

/**
 * @brief 三轴关节标定、行程限制和串级 PID 参数。
 *        Joint calibration, travel limits and cascaded PID settings for all three axes.
 */
struct SynergeticControlParam
{
  bool calibrated = false;  ///< 已确认三轴标定
  ///< All three axes have been calibrated
  bool allow_continuous = false;  ///< 允许大轴连续旋转
  ///< Allow continuous rotation of the platform
  float small_zero = 0;  ///< 小轴对中时的编码器角 (rad)
  ///< Small yaw encoder angle at center (rad)
  float small_min = 0;  ///< 小轴相对中位的下限 (rad)
  ///< Lower small yaw limit relative to center (rad)
  float small_max = 0;  ///< 小轴相对中位的上限 (rad)
  ///< Upper small yaw limit relative to center (rad)
  float big_zero = 0;  ///< 大轴关节零位对应的电机角 (rad)
  ///< Motor angle at the platform joint zero (rad)
  float big_ratio = 0;  ///< 大轴电机转角与关节转角之比
  ///< Motor rotation per unit of platform rotation
  float big_period = 0;  ///< 大轴电机反馈的回绕周期 (rad)，连续位置填 0
  ///< Platform motor feedback period (rad), 0 for continuous position
  float big_travel = 0;  ///< 大轴单侧行程 (rad)，无限位填 0
  ///< Platform travel from zero in either direction (rad), 0 for unlimited travel
  float follow_sign = 1;  ///< 大轴随动方向，取 +1 或 -1
  ///< Platform follow direction, +1 or -1
  float deadband = 0.03f;  ///< 小轴偏角的随动死区半宽 (rad)
  ///< Half-width of the follow deadband about the small yaw center (rad)
  float pit_zero = 0;  ///< 俯仰中位的编码器角 (rad)
  ///< Pitch encoder angle at center (rad)
  float pit_min = 0;  ///< 俯仰下限的编码器角 (rad)
  ///< Pitch encoder angle at the lower stop (rad)
  float pit_max = 0;  ///< 俯仰上限的编码器角 (rad)
  ///< Pitch encoder angle at the upper stop (rad)
  float pit_sign = -1;  ///< 俯仰编码器与 IMU 同向取 +1，反向取 -1
  ///< +1 if the encoder and IMU pitch directions agree, -1 otherwise
  float yaw_rate = 1;  ///< 满杆偏航角速度 (rad/s)
  ///< Yaw rate at full stick deflection (rad/s)
  float pit_rate = 1;  ///< 满杆俯仰角速度 (rad/s)
  ///< Pitch rate at full stick deflection (rad/s)
  LibXR::PID<float>::Param pid_yaw_angle{};  ///< 头部偏航角度环 PID
  ///< Head yaw angle-loop PID
  LibXR::PID<float>::Param pid_yaw_omega{};  ///< 小轴角速度环 PID
  ///< Small yaw rate-loop PID
  LibXR::PID<float>::Param pid_pit_angle{};  ///< 头部俯仰角度环 PID
  ///< Head pitch angle-loop PID
  LibXR::PID<float>::Param pid_pit_omega{};  ///< 俯仰角速度环 PID
  ///< Pitch rate-loop PID
  LibXR::PID<float>::Param pid_big_follow{};  ///< 大轴随动环 PID，由小轴偏角给定转速
  ///< Platform follow PID that converts small yaw offset to a rate target
  LibXR::PID<float>::Param pid_big_omega{};  ///< 大轴角速度环 PID
  ///< Platform rate-loop PID
};

/**
 * @brief 双偏航与俯仰控制算法及其输入输出。
 *        Dual-yaw and pitch control algorithms, inputs and outputs.
 */
namespace Synergetic
{
/**
 * @brief 通过云台事件请求的工作模式。
 *        Operating modes requested through gimbal events.
 */
enum class Mode : uint32_t
{
  RELAX,  ///< 三轴放松
  ///< Release all axes
  FOLLOW,  ///< 小轴稳向，大轴跟随小轴偏角
  ///< Stabilize the head and drive the platform to center the small yaw axis
  CONTINUOUS  ///< 按随动方式控制，要求大轴允许连续旋转
  ///< Follow the head only if continuous platform rotation is permitted
};

/**
 * @brief 控制器在本拍结束时的状态。
 *        Controller state at the end of a control tick.
 */
enum class State : uint8_t
{
  RELAX,  ///< 三轴放松，复位闭环
  ///< Motors released, control loops reset
  ENABLING,  ///< 等待本轮使能后的三轴反馈，力矩请求为零
  ///< Await new feedback from all three motors with zero torque requests
  ACTIVE,  ///< 三轴闭环，允许输出力矩
  ///< All three axes are under closed-loop control and may request torque
  FAULT  ///< 锁存停机，需请求 RELAX 清除故障码
  ///< Stop and latch the fault code until RELAX is requested
};

/**
 * @brief 控制器锁存的停机原因。
 *        Shutdown reason latched by the controller.
 *
 * @note 排除故障后请求 RELAX。大轴丢圈时，须在已知零位重启。
 *       Request RELAX after correcting the fault. If the platform loses its turn count,
 *       restart at a known zero position.
 */
enum class Fault : uint8_t
{
  NONE,  ///< 无故障
  ///< No fault
  CONFIG,  ///< 未标定或参数无效
  ///< Uncalibrated or invalid settings
  CONTINUOUS_BLOCKED,  ///< 大轴禁止连续旋转
  ///< Continuous travel forbidden
  COMMAND,  ///< 非手动、离线或命令无效
  ///< Manual input missing or invalid
  IMU,  ///< 姿态或角速度无效或过期
  ///< Invalid or stale IMU data
  MOTOR,  ///< 电机反馈异常或运行中失能
  ///< Bad feedback or lost enable
  TEMPERATURE,  ///< 温度无效或过高
  ///< Invalid or excessive temperature
  TIMING,  ///< 控制周期为零或超过 10 ms
  ///< Zero period or over 10 ms
  DATUM_LOST,  ///< 大轴圈数不可信
  ///< Platform turn count unknown
  TRAVEL,  ///< 关节触发行程保护
  ///< Joint travel protection tripped
  ENABLE_TIMEOUT,  ///< 使能等待达到 100 ms
  ///< Arming reached the 100 ms deadline
  OUTPUT  ///< 角速度目标或力矩请求为非有限值
  ///< Non-finite rate target or torque request
};

/**
 * @brief 一个控制周期内采集的命令、惯性测量值与电机反馈。
 *        Commands, inertial measurements and motor feedback for one control tick.
 *
 * @note 所有时间戳共用微秒时基，数据源时间戳为 0 表示尚未收到数据。
 *       All timestamps use the same microsecond clock. A source timestamp of zero means
 *       no sample has arrived.
 */
struct Sample
{
  uint64_t now{};  ///< 采样结束时间 (µs)
  ///< End of sampling (µs)
  uint64_t period{};  ///< 相邻采样间隔 (µs)
  ///< Tick interval (µs)
  uint64_t command_stamp{};  ///< 手动命令的发布时间
  ///< Manual command publication time
  uint64_t head_euler_stamp{};  ///< 头部欧拉角的发布时间
  ///< Head Euler angle publication time
  uint64_t head_gyro_stamp{};  ///< 头部角速度的发布时间
  ///< Head angular velocity publication time
  uint64_t big_euler_stamp{};  ///< 平台欧拉角的发布时间
  ///< Platform Euler angle publication time
  uint64_t big_gyro_stamp{};  ///< 平台角速度的发布时间
  ///< Platform angular velocity publication time
  uint64_t small_stamp{};  ///< 小轴反馈帧的接收时间
  ///< Small yaw feedback reception time
  uint64_t pit_stamp{};  ///< 俯仰反馈帧的接收时间
  ///< Pitch feedback reception time
  uint64_t big_stamp{};  ///< 大轴反馈帧的接收时间
  ///< Platform motor feedback reception time
  float yaw{};  ///< 头部惯性偏航角 (rad)
  ///< Head inertial yaw (rad)
  float pitch{};  ///< 头部惯性俯仰角 (rad)
  ///< Head inertial pitch (rad)
  float gyro_z{};  ///< 头部 Z 轴角速度 (rad/s)
  ///< Head Z rate (rad/s)
  float gyro_y{};  ///< 头部 Y 轴角速度 (rad/s)
  ///< Head Y rate (rad/s)
  float big_yaw{};  ///< 平台惯性偏航角 (rad)，用于有效性检查
  ///< Platform inertial yaw used for validation (rad)
  float big_rate{};  ///< 平台 Z 轴角速度 (rad/s)
  ///< Platform Z rate (rad/s)
  float small_position{};  ///< 小轴单圈角 (rad)
  ///< Small yaw encoder angle (rad)
  float big_position{};  ///< 大轴电机位置 (rad)
  ///< Platform motor position (rad)
  float pit_position{};  ///< 俯仰单圈角 (rad)
  ///< Pitch encoder angle (rad)
  float small_temp{};  ///< 小轴温度 (°C)
  ///< Small yaw temperature (°C)
  float big_temp{};  ///< 大轴温度 (°C)
  ///< Platform motor temperature (°C)
  float pit_temp{};  ///< 俯仰温度 (°C)
  ///< Pitch motor temperature (°C)
  float yaw_stick{};  ///< 偏航杆量，按 [-1, 1] 限幅
  ///< Yaw stick input, clamped to [-1, 1]
  float pit_stick{};  ///< 俯仰杆量，按 [-1, 1] 限幅
  ///< Pitch stick input, clamped to [-1, 1]
  bool manual_online{};  ///< 命令源在线且处于手动模式
  ///< Command source online in operator control mode
  bool small_ok{};  ///< 小轴驱动更新成功
  ///< Small yaw Update returned OK
  bool pit_ok{};  ///< 俯仰驱动更新成功
  ///< Pitch Update returned OK
  bool big_ok{};  ///< 大轴驱动更新成功
  ///< Platform Update returned OK
  uint8_t small_state{};  ///< 小轴状态，1 表示正常
  ///< Small yaw motor state, 1 when ready
  uint8_t pit_state{};  ///< 俯仰电机状态，0 失能，1 使能，其他值表示故障
  ///< Pitch motor state, 0 disabled, 1 enabled, other values indicate a fault
  uint8_t big_state{};  ///< 大轴电机状态，0 失能，1 使能，其他值表示故障
  ///< Platform motor state, 0 disabled, 1 enabled, other values indicate a fault
};

/**
 * @brief 本拍的关节读数、控制目标、力矩请求和诊断信息。
 *        Joint readings, targets, torque requests and diagnostics for one tick.
 */
struct Output
{
  State state = State::RELAX;  ///< 本拍控制状态
  ///< Control state for this tick
  Fault fault = Fault::NONE;  ///< 锁存停机原因
  ///< Latched shutdown reason
  float raw_small{};  ///< 小轴编码器原始角度 (rad)
  ///< Raw small yaw encoder angle (rad)
  float raw_big{};  ///< 大轴电机原始位置 (rad)
  ///< Raw platform motor position (rad)
  float raw_pit{};  ///< 俯仰编码器原始角度 (rad)
  ///< Raw pitch encoder angle (rad)
  float small{};  ///< 小轴相对中位偏角 (rad)
  ///< Small yaw offset (rad)
  float big{};  ///< 大轴关节单圈角 (rad)
  ///< Wrapped platform joint angle (rad)
  float pit{};  ///< 俯仰相对中位偏角 (rad)
  ///< Pitch encoder offset (rad)
  float yaw_target{};  ///< 头部惯性偏航目标 (rad)
  ///< Inertial yaw target (rad)
  float pit_target{};  ///< 头部惯性俯仰目标 (rad)
  ///< Inertial pitch target (rad)
  float big_rate_target{};  ///< 平台角速度目标 (rad/s)
  ///< Platform rate target (rad/s)
  float yaw_torque{};  ///< 小轴力矩请求 (N·m)
  ///< Small yaw torque request (N·m)
  float pit_torque{};  ///< 俯仰力矩请求 (N·m)
  ///< Pitch torque request (N·m)
  float big_torque{};  ///< 大轴力矩请求 (N·m)
  ///< Platform torque request (N·m)
};

/**
 * @brief 将角度折算到以零为中心的单圈范围。
 *        Wrap an angle to one revolution centered on zero.
 *
 * @param angle 待折算的角度 (rad)。
 *              Input angle (rad).
 *
 * @return 与输入等价的有符号角度，范围为 [-π, π] (rad)。
 *         Equivalent signed angle in [-π, π] (rad).
 */
inline float Wrap(float angle)
{
  return std::remainder(angle, static_cast<float>(LibXR::TWO_PI));
}

/**
 * @brief 检查数据源时间戳是否有效且未超时。
 *        Check the validity and age of a source timestamp.
 *
 * @param now 本拍采样结束时间 (µs)。
 *            End of sampling for this tick (µs).
 * @param stamp 数据源时间戳 (µs)。
 *              Source timestamp (µs).
 * @param limit 允许的最大数据年龄 (µs)。
 *              Maximum sample age (µs).
 *
 * @return 时间戳非零、不晚于 now 且数据年龄不超过 limit 时返回 true。
 *         True if the timestamp is nonzero, no later than now and at most limit
 *         microseconds old.
 */
inline bool Fresh(uint64_t now, uint64_t stamp, uint64_t limit)
{
  return stamp != 0 && stamp <= now && now - stamp <= limit;
}

/**
 * @brief 小轴稳向、大轴随动和俯仰控制器。
 *        Controller for head stabilization, platform following and pitch.
 *
 * @note 同一实例由一个控制线程独占，按采样顺序调用 Step()。
 *       A single control thread owns each instance and calls Step() in sample order.
 */
class Controller
{
 public:
  /**
   * @brief 保存标定参数，初始化六个 PID 并检查配置。
   *        Copy the calibration, initialize the six PID loops and validate the settings.
   *
   * @param p 三轴控制参数，构造后由控制器持有副本。
   *          Three-axis control settings copied into the controller.
   */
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

  /**
   * @brief 根据请求模式和本拍反馈更新控制状态，计算三轴力矩。
   *        Update the control state and compute torque requests for all three axes.
   *
   * @details 三轴均须在本轮使能开始后回报运行状态。等待达到 100 ms 即超时。
   *          After RELAX, each motor must report that it is running in a new frame
   *          received after arming began. At 100 ms the timeout takes priority over
   *          readiness.
   *
   * @param mode 请求的工作模式，RELAX 清除锁存的故障码并保留大轴位置跟踪状态。
   *             Requested mode. RELAX clears the fault code and preserves platform
   *             tracking state.
   * @param s 本拍采样，包含各数据源的原始时间戳。
   *          Inputs for this tick with their original source timestamps.
   *
   * @return 本拍的控制结果。仅 ACTIVE 状态允许非零力矩请求。
   *         Control output for this tick. Only ACTIVE permits nonzero torque requests.
   */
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
    if (enabling_ && s.now - enable_start_ >= ENABLE_TIMEOUT_US)
      return Stop(out, Fault::ENABLE_TIMEOUT);
    if (fault_ == Fault::NONE) fault_ = Check(mode, s, out);
    if (fault_ != Fault::NONE) return Stop(out, fault_);

    const bool dm_ready = s.pit_state == 1 && s.big_state == 1;
    if (active_ && !dm_ready) return Stop(out, Fault::MOTOR);
    if (!active_)
    {
      if (!enabling_)
      {
        enabling_ = true;
        enable_start_ = s.now;
      }
      // Update() 成功时也可能读到缓存，三轴都须收到本轮使能后的新帧。
      // A successful Update() may return cached data. Require a new frame on each axis.
      if (!dm_ready || s.pit_stamp <= enable_start_ || s.big_stamp <= enable_start_ ||
          s.small_stamp <= enable_start_)
      {
        out.state = State::ENABLING;
        return out;
      }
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

    // 死区内大轴仍闭环保持零惯性角速度。
    // Inside the deadband the platform rate loop still targets zero inertial rate.
    if (std::abs(out.small) > p_.deadband)
      out.big_rate_target = follow_.Calculate(0, -p_.follow_sign * out.small, dt);
    else
      follow_.Reset();
    out.big_torque = big_rate_.Calculate(out.big_rate_target, s.big_rate, dt);
    if (!std::isfinite(yaw_sp) || !std::isfinite(pit_sp) ||
        !std::isfinite(out.big_rate_target) || !std::isfinite(out.yaw_torque) ||
        !std::isfinite(out.pit_torque) || !std::isfinite(out.big_torque))
      return Stop(out, Fault::OUTPUT);

    GuardTravel(out.small, p_.small_min, p_.small_max, out.yaw_torque, yaw_angle_,
                yaw_rate_);
    GuardTravel(out.pit, low, high, out.pit_torque, pit_angle_, pit_rate_);
    out.state = State::ACTIVE;
    return out;
  }

 private:
  static constexpr uint64_t ENABLE_TIMEOUT_US = 100000;
  static constexpr uint64_t MOTOR_MAX_AGE_US = 50000;

  /**
   * @brief 检查单个 PID 的增益和限幅。
   *        Validate the gains and limits of one PID loop.
   *
   * @param v 待检查的 PID 参数。
   *          PID settings to check.
   *
   * @return 各参数有限且满足增益与限幅要求时返回 true。
   *         True if the gains and limits are finite and within the permitted ranges.
   */
  static bool ValidPid(const LibXR::PID<float>::Param& v)
  {
    return std::isfinite(v.k) && v.k > 0 && std::isfinite(v.p) && v.p > 0 &&
           std::isfinite(v.i) && v.i >= 0 && std::isfinite(v.d) && v.d >= 0 &&
           std::isfinite(v.i_limit) && v.i_limit >= 0 && std::isfinite(v.out_limit) &&
           v.out_limit > LibXR::PID_SIGMA;
  }

  /**
   * @brief 检查三轴标定、行程、方向、满杆转速与 PID 配置。
   *        Validate calibration, travel, direction, full-stick rates and PID settings.
   *
   * @param p 待检查的三轴控制参数。
   *          Three-axis control settings to check.
   *
   * @return 标定已确认且各项配置满足闭环要求时返回 true。
   *         True if calibration is confirmed and the settings permit closed-loop control.
   */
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

  /**
   * @brief 按传动比将大轴电机位置换算为关节角，回绕反馈按相邻帧的最短角差累加。
   *        Convert motor position to platform angle using the gear ratio. For wrapping
   *        feedback, accumulate the shortest displacement between samples.
   *
   * @note 回绕反馈中断后，RELAX 也无法恢复丢失的圈数。
   *       After a gap in wrapping feedback, RELAX cannot recover the lost turn count.
   *
   * @param s 本拍的大轴位置、反馈状态与采样时间。
   *          Platform position, feedback status and sample timing for this tick.
   */
  void TrackPosition(const Sample& s)
  {
    // 只在上电时选取最近零点的圈。掉线后无法推断丢失的圈数。
    // Choose the nearest turn at boot. A gap can hide entire revolutions.
    if (!s.big_ok || !Fresh(s.now, s.big_stamp, MOTOR_MAX_AGE_US) ||
        !std::isfinite(s.big_position) || s.period > MOTOR_MAX_AGE_US)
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

  /**
   * @brief 检查运行条件，按检查顺序报告首个故障。
   *        Check the operating conditions and report the first fault encountered.
   *
   * @param mode 请求的随动或连续旋转模式。
   *             Requested follow or continuous mode.
   * @param s 本拍的命令、传感器数据及采样时间。
   *          Commands, sensor readings and timing for this tick.
   * @param out 已换算关节角的本拍输出。
   *            Output containing the joint angles computed for this tick.
   *
   * @return 首个故障码，全部通过时返回 Fault::NONE。
   *         First fault code, or Fault::NONE if all checks pass.
   */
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
    if (!s.big_ok || !s.pit_ok || !s.small_ok ||
        !Fresh(s.now, s.small_stamp, MOTOR_MAX_AGE_US) ||
        !Fresh(s.now, s.pit_stamp, MOTOR_MAX_AGE_US) ||
        !Fresh(s.now, s.big_stamp, MOTOR_MAX_AGE_US) || s.small_state != 1 ||
        s.pit_state > 1 || s.big_state > 1 || !std::isfinite(out.small) ||
        !std::isfinite(out.pit) || !std::isfinite(s.big_position) ||
        !std::isfinite(out.big))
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

  /**
   * @brief 到达软限位且力矩指向限位外时，将力矩和两级 PID 的积分清零。
   *        At a travel limit, block outward torque and clear both PID integrators.
   *
   * @param angle 相对中位的关节角 (rad)。
   *              Joint angle relative to center (rad).
   * @param lo 关节角下限 (rad)。
   *           Lower joint limit (rad).
   * @param hi 关节角上限 (rad)。
   *           Upper joint limit (rad).
   * @param torque 该轴的力矩请求 (N·m)，触发保护时原地清零。
   *               Torque request (N·m), set to zero in place when blocked.
   * @param position 该轴的角度环 PID。
   *                 Angle-loop PID for this axis.
   * @param rate 该轴的角速度环 PID。
   *             Rate-loop PID for this axis.
   */
  static void GuardTravel(float angle, float lo, float hi, float& torque,
                          LibXR::PID<float>& position, LibXR::PID<float>& rate)
  {
    if ((angle <= lo && torque < 0) || (angle >= hi && torque > 0))
    {
      torque = 0;
      position.SetIntegralError(0);
      rate.SetIntegralError(0);
    }
  }

  /**
   * @brief 退出使能或闭环状态，从闭环退出时复位六个 PID。
   *        Leave arming or active control and reset all six PIDs when leaving active
   *        control.
   */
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

  /**
   * @brief 退出控制并锁存停机原因，清零三轴力矩请求。
   *        Stop control, latch the fault and clear all three torque requests.
   *
   * @param out 本拍已计算的读数和目标值。
   *            Readings and targets computed so far this tick.
   * @param reason 触发停机的故障码。
   *               Fault code that triggered the stop.
   *
   * @return 状态为 State::FAULT 且三轴力矩为零的本拍输出。
   *         Output in State::FAULT with zero torque on all three axes.
   */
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

/**
 * @brief 双偏航云台的控制参数与输入、输出 Topic 名称。
 *        Control settings and input and output Topic names for the dual-yaw gimbal.
 */
struct SynergeticGimbalParam
{
  SynergeticControlParam control{};  ///< 三轴标定、限位与 PID 参数
  ///< Calibration, travel limits and PID settings for all three axes
  const char* command_topic = "gimbal_cmd";  ///< 订阅的手动云台命令 Topic
  ///< Subscribed manual gimbal command Topic
  const char* head_euler_topic = "dmimu_euler";  ///< 订阅的头部欧拉角 Topic
  ///< Subscribed head Euler angle Topic
  const char* head_gyro_topic = "dmimu_gyro";  ///< 订阅的头部角速度 Topic
  ///< Subscribed head angular velocity Topic
  const char* big_euler_topic = "dmimu2_euler";  ///< 订阅的平台欧拉角 Topic
  ///< Subscribed platform Euler angle Topic
  const char* big_gyro_topic = "dmimu2_gyro";  ///< 订阅的平台角速度 Topic
  ///< Subscribed platform angular velocity Topic
  const char* yaw_topic = "yawmotor_angle";  ///< 发布大轴关节角的 Topic
  ///< Topic for the platform joint angle
  const char* pitch_topic = "pitchmotor_angle";  ///< 发布平台固定俯仰角 0 的 Topic
  ///< Topic for the fixed platform pitch of zero
  const char* status_topic = "synergetic_status";  ///< 每拍发布三轴状态和控制输出的 Topic
  ///< Topic for the state and outputs of all three axes on each tick
};

/**
 * @brief 双偏航云台模块，由一个控制线程独占小轴、大轴和俯仰电机。
 *        Dual-yaw gimbal module with one control thread owning the small yaw, platform
 *        and pitch motors.
 *
 * @note 构造前须创建五个输入 Topic。模块、CMD 和三台电机须在控制线程运行期间保持有效。
 *       Create all five input Topics before construction. The module, CMD and all three
 *       motors must remain valid for the lifetime of the control thread.
 */
class SynergeticGimbal
{
 public:
  /// 云台配置参数
  /// Gimbal configuration parameters
  using Param = SynergeticGimbalParam;

  /// 模式请求事件 ID
  /// Event IDs for mode requests
  using Mode = Synergetic::Mode;

  /**
   * @brief 云台就绪状态变化时发出的事件。
   *        Events emitted when gimbal readiness changes.
   */
  enum class Signal : uint32_t
  {
    INACTIVE = 0x100,  ///< 退出闭环
    ///< Closed-loop control ended
    FOLLOW_READY,  ///< 随动模式已进入闭环
    ///< Follow mode is active
    CONTINUOUS_READY  ///< 连续旋转模式已进入闭环
    ///< Continuous mode is active
  };

  /**
   * @brief 订阅命令与两路 IMU 数据，创建输出 Topic，注册事件并启动控制线程。
   *        Subscribe to commands and both IMUs, create output Topics, register events and
   *        start the control thread.
   *
   * @param cmd 提供手动命令、控制模式和遥控器上下线事件的 CMD 实例。
   *            CMD instance providing manual input, control mode and link events.
   * @param motor_pit 俯仰电机，使用 DM 使能状态码。
   *                  Pitch motor reporting DM enable states.
   * @param motor_small_yaw 小轴 GM6020 电机。
   *                        GM6020 motor on the small yaw axis.
   * @param motor_big_yaw 大轴电机，使用 DM 使能状态码。
   *                      Platform motor reporting DM enable states.
   * @param param 控制参数与 Topic 名称，默认值见 Param。
   *              Control settings and Topic names, with defaults defined in Param.
   * @param thread_name 控制线程名，默认为 "Synergetic"。
   *                    Control thread name, defaulting to "Synergetic".
   * @param task_stack_depth 控制线程栈大小（字节），默认 4096。
   *                         Control thread stack size in bytes, default 4096.
   * @param thread_priority 控制线程优先级，默认为 HIGH。
   *                        Control thread priority, default HIGH.
   */
  SynergeticGimbal(
      CMD& cmd, Motor& motor_pit, Motor& motor_small_yaw, Motor& motor_big_yaw,
      const Param& param = {}, const char* thread_name = "Synergetic",
      uint32_t task_stack_depth = 4096,
      LibXR::Thread::Priority thread_priority = LibXR::Thread::Priority::HIGH)
      : cmd_(cmd),
        pit_(motor_pit),
        small_(motor_small_yaw),
        big_(motor_big_yaw),
        control_(param.control),
        commands_(param.command_topic),
        head_angles_(param.head_euler_topic),
        head_rates_(param.head_gyro_topic),
        big_angles_(param.big_euler_topic),
        big_rates_(param.big_gyro_topic),
        yaw_topic_(LibXR::Topic::CreateTopic<float>(param.yaw_topic)),
        pitch_topic_(LibXR::Topic::CreateTopic<float>(param.pitch_topic)),
        status_topic_(LibXR::Topic::CreateTopic<Synergetic::Output>(param.status_topic))
  {
    auto request = LibXR::Callback<uint32_t>::Create(
        [](bool, SynergeticGimbal* self, uint32_t id)
        { self->requested_.store(static_cast<Mode>(id)); }, this);
    auto stop = LibXR::Callback<uint32_t>::Create(
        [](bool, SynergeticGimbal* self, uint32_t)
        {
          self->requested_.store(Mode::RELAX);
          self->stop_.store(true);
        },
        this);
    event_.Register(uint32_t(Mode::RELAX), stop);
    event_.Register(uint32_t(Mode::FOLLOW), request);
    event_.Register(uint32_t(Mode::CONTINUOUS), request);
    cmd_.GetEvent().Register(CMD::CMD_EVENT_START_CTRL, stop);
    cmd_.GetEvent().Register(CMD::CMD_EVENT_LOST_CTRL, stop);
    task_.Create(this, Run, thread_name, task_stack_depth, thread_priority);
  }

  /**
   * @brief 获取云台模式请求与就绪通知共用的事件对象。
   *        Get the event object shared by mode requests and readiness notifications.
   *
   * @details 激活 Mode 事件提交请求。控制线程仅在就绪状态变化时触发 Signal 事件。
   *          Activate a Mode event ID to request a mode. The control thread emits a
   *          Signal event only when readiness changes.
   *
   * @return 本实例持有的事件对象引用。
   *         Reference to the event object owned by this instance.
   */
  LibXR::Event& GetEvent() { return event_; }

 private:
  /**
   * @brief 缓存一个输入 Topic 的数据及其发布时间。
   *        Cache a sample and its publication timestamp from one input Topic.
   *
   * @tparam T Topic 的消息类型。
   *           Message type of the Topic.
   */
  template <class T>
  class Input
  {
   public:
    /**
     * @brief 订阅指定 Topic 并开始等待第一帧数据。
     *        Subscribe to the specified Topic and start waiting for the first sample.
     *
     * @param name 已创建的输入 Topic 名称。
     *             Name of an existing input Topic.
     */
    explicit Input(const char* name) : sub_(name) { sub_.StartWaiting(); }

    /**
     * @brief 非阻塞地读取一帧并等待下一帧。无新数据时保留原值和时间戳。
     *        Read one sample without blocking and wait for the next publication. Keep the
     *        cached value and timestamp if no sample is ready.
     */
    void Poll()
    {
      if (!sub_.Available()) return;
      stamp = sub_.GetTimestamp();
      value = sub_.GetData();
      sub_.StartWaiting();
    }

    T value{};  ///< 最近一次收到的数据
    ///< Most recently received sample
    uint64_t stamp{};  ///< 数据发布时间 (µs)，首次接收前为 0
                       ///< Publication time (µs), zero until the first sample arrives

   private:
    LibXR::Topic::ASyncSubscriber<T> sub_;
  };

  /**
   * @brief 轮询命令和两路 IMU，更新三台电机反馈并记录采样间隔。
   *        Poll the command and both IMUs, update all three motors and measure the sample
   *        interval.
   *
   * @return 本拍的输入快照，电机时间戳取自驱动收到反馈帧的时刻。
   *         Inputs for this tick with motor timestamps taken at frame reception.
   */
  Synergetic::Sample Read()
  {
    Synergetic::Sample s{};
    commands_.Poll();
    head_angles_.Poll();
    head_rates_.Poll();
    big_angles_.Poll();
    big_rates_.Poll();
    s.command_stamp = commands_.stamp;
    s.head_euler_stamp = head_angles_.stamp;
    s.head_gyro_stamp = head_rates_.stamp;
    s.big_euler_stamp = big_angles_.stamp;
    s.big_gyro_stamp = big_rates_.stamp;
    s.manual_online = cmd_.Online() && cmd_.GetCtrlMode() == CMD::Mode::CMD_OP_CTRL;
    s.yaw_stick = commands_.value.yaw;
    s.pit_stick = commands_.value.pit;
    if (s.head_euler_stamp)
    {
      s.pitch = head_angles_.value.Pitch();
      s.yaw = head_angles_.value.Yaw();
    }
    if (s.head_gyro_stamp)
    {
      s.gyro_z = head_rates_.value.z();
      s.gyro_y = head_rates_.value.y();
    }
    if (s.big_euler_stamp) s.big_yaw = big_angles_.value.Yaw();
    if (s.big_gyro_stamp) s.big_rate = big_rates_.value.z();

    s.small_ok = small_.Update() == LibXR::ErrorCode::OK;
    s.pit_ok = pit_.Update() == LibXR::ErrorCode::OK;
    s.big_ok = big_.Update() == LibXR::ErrorCode::OK;
    const auto& small = small_.GetFeedback();
    const auto& pit = pit_.GetFeedback();
    const auto& big = big_.GetFeedback();
    s.small_stamp = small.rx_us;
    s.pit_stamp = pit.rx_us;
    s.big_stamp = big.rx_us;
    s.small_position = small.abs_angle;
    s.pit_position = pit.abs_angle;
    s.big_position = big.position;
    s.small_state = small.state;
    s.pit_state = pit.state;
    s.big_state = big.state;
    s.small_temp = small.temp;
    s.pit_temp = pit.temp;
    s.big_temp = big.temp;

    const auto now = LibXR::Timebase::GetMicroseconds();
    s.period = (now - previous_).ToMicrosecond();
    previous_ = now;
    s.now = now;
    return s;
  }

  /**
   * @brief 向指定电机发送力矩模式命令。
   *        Send a torque-mode command to a motor.
   *
   * @param motor 接收命令的电机。
   *              Motor receiving the command.
   * @param value 请求的电机力矩 (N·m)。
   *              Requested motor torque (N·m).
   */
  static void Torque(Motor& motor, float value)
  {
    motor.Control(
        Motor::MotorCmd{.mode = Motor::ControlMode::MODE_TORQUE, .torque = value});
  }

  /**
   * @brief 等待三轴就绪时，使能已失能的 DM 电机，对已使能的电机发送零力矩。
   *        While arming, enable a disabled DM motor or request zero torque from an
   *        enabled motor.
   *
   * @param motor 俯仰或大轴电机。
   *              Pitch or platform motor.
   * @param state 本拍的电机反馈状态，0 表示失能，1 表示使能。
   *              Motor state for this tick, 0 for disabled and 1 for enabled.
   */
  static void Arm(Motor& motor, uint8_t state)
  {
    if (state == 0)
      motor.Enable();
    else
      Torque(motor, 0);
  }

  /**
   * @brief 在就绪信号变化时触发对应事件，抑制连续重复通知。
   *        Emit an event when the readiness signal changes, suppressing repeated
   *        notifications.
   *
   * @param mode 本拍的就绪信号。
   *             Readiness signal for this tick.
   */
  void Notify(Signal mode)
  {
    if (mode == last_signal_) return;
    last_signal_ = mode;
    event_.Active(uint32_t(mode));
  }

  /**
   * @brief 执行一次采样、控制解算和电机指令下发，发布本拍状态。
   *        Sample inputs, compute control outputs, send motor commands and publish the
   *        state for one tick.
   *
   * @details 解算后若有停机请求或命令源离线，按放松模式处理。
   *          仅在闭环时发布大轴关节角和固定为零的平台俯仰角。
   *          A pending stop or an offline command source overrides the computed output.
   *          Publish the platform joint angle and zero platform pitch only in ACTIVE.
   */
  void Tick()
  {
    const auto s = Read();
    const Mode mode = stop_.exchange(false) ? Mode::RELAX : requested_.load();
    auto out = control_.Step(mode, s);
    if (stop_.load() || !cmd_.Online()) out = control_.Step(Mode::RELAX, s);

    if (out.state == Synergetic::State::ACTIVE)
    {
      Torque(pit_, out.pit_torque);
      Torque(small_, out.yaw_torque);
      Torque(big_, out.big_torque);
      float level = 0;
      yaw_topic_.Publish(out.big, previous_);
      pitch_topic_.Publish(level, previous_);
      Notify(mode == Mode::CONTINUOUS ? Signal::CONTINUOUS_READY : Signal::FOLLOW_READY);
    }
    else
    {
      small_.Relax();
      if (out.state == Synergetic::State::ENABLING)
      {
        Arm(pit_, s.pit_state);
        Arm(big_, s.big_state);
      }
      else
      {
        pit_.Relax();
        big_.Relax();
      }
      Notify(Signal::INACTIVE);
    }
    status_topic_.Publish(out, previous_);
  }

  /**
   * @brief 云台控制线程入口，按 1 ms 周期执行 Tick()。
   *        Gimbal control thread entry point. Run Tick() at 1 ms intervals.
   *
   * @param self 在线程运行期间保持有效的云台实例。
   *             Gimbal instance that remains valid for the lifetime of the thread.
   */
  static void Run(SynergeticGimbal* self)
  {
    auto next = LibXR::Timebase::GetMilliseconds();
    self->previous_ = LibXR::Timebase::GetMicroseconds();
    while (true)
    {
      self->Tick();
      LibXR::Thread::SleepUntil(next, 1);
    }
  }

  CMD& cmd_;
  Motor& pit_;
  Motor& small_;
  Motor& big_;
  Synergetic::Controller control_;
  Input<CMD::GimbalCMD> commands_;
  Input<LibXR::EulerAngle<float>> head_angles_;
  Input<Eigen::Matrix<float, 3, 1>> head_rates_;
  Input<LibXR::EulerAngle<float>> big_angles_;
  Input<Eigen::Matrix<float, 3, 1>> big_rates_;
  LibXR::Topic yaw_topic_, pitch_topic_, status_topic_;
  LibXR::MicrosecondTimestamp previous_{};
  std::atomic<Mode> requested_{Mode::RELAX};
  std::atomic<bool> stop_{false};
  Signal last_signal_ = Signal::INACTIVE;
  LibXR::Event event_;
  LibXR::Thread task_;
};
