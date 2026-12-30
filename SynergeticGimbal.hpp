#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 单板双偏航与俯仰随动控制 / Single-board dual-yaw and pitch controller
depends:
- id: QDU-Robomaster/CMD
  ref: same-or-dev
- id: QDU-Robomaster/DR16
  ref: same-or-dev
- id: FHU-RoboMaster/Motor
  ref: same-or-dev
=== END MANIFEST === */
// clang-format on

#include <atomic>
#include <cmath>
#include <cstdint>
#include <initializer_list>

#include "CMD.hpp"
#include "Motor.hpp"
#include "SynergeticGimbalInput.hpp"
#include "SynergeticGimbalKinematics.hpp"
#include "event.hpp"
#include "latest_snapshot.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "message.hpp"
#include "pid.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"

class SynergeticGimbal;

namespace Synergetic
{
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
   * @brief 保存标定参数，初始化 PID 并检查配置。
   *        Copy the calibration, initialize the PID loops and validate the settings.
   *
   * @param param 三轴控制参数，构造后由控制器持有副本。
   *              Three-axis control settings copied into the controller.
   */
  explicit Controller(const SynergeticControlParam& param)
      : param_(param),
        kinematics_(param),
        pid_yaw_angle_(AngleLoop(param.pid_yaw_angle)),
        pid_yaw_omega_(param.pid_yaw_omega),
        pid_pit_angle_(AngleLoop(param.pid_pit_angle)),
        pid_pit_omega_(param.pid_pit_omega),
        pid_big_follow_(param.pid_big_follow),
        pid_big_omega_(param.pid_big_omega),
        pid_big_hold_(AngleLoop(param.pid_big_hold)),
        config_valid_(Guard::ValidateConfig(param, kinematics_))
  {
    pid_pit_omega_.SetOutLimit(
        std::min(param.pit_max_torque, param.pid_pit_omega.out_limit));
    pid_big_omega_.SetOutLimit(
        std::min(param.big_max_torque, param.pid_big_omega.out_limit));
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
   * @param sample 本拍采样，包含各数据源的原始时间戳。
   *               Inputs for this tick with their original source timestamps.
   *
   * @return 本拍的控制结果。仅 ACTIVE 状态允许非零力矩请求。
   *         Control output for this tick. Only ACTIVE permits nonzero torque requests.
   */
  Output Step(Mode mode, const Sample& sample)
  {
    Output output{};
    output.raw_small = sample.small_position;
    output.raw_big = sample.big_position;
    output.raw_pit = sample.pit_position;
    output.small = Wrap(sample.small_position - param_.small_zero);
    output.pit = Wrap(sample.pit_position - param_.pit_zero);
    const bool big_valid = Guard::CanTrackBigYaw(sample);
    if (config_valid_)
    {
      kinematics_.TrackBigYaw(param_, sample, big_valid, Guard::MOTOR_MAX_AGE_US);
    }
    output.big = kinematics_.ReportedBigYaw(param_);

    const auto& in = sample.input;
    output.requested = mode;
    output.auto_requested = in.local && in.rc.right > 1;
    output.rc_seq = in.rc.seq;
    output.auto_seq = in.frame.seq;
    output.request_version = in.request_version;
    output.epoch = in.frame.source_epoch;
    output.auto_seen = in.frame.valid;
    output.rejected = in.rejected;
    if (in.frame.valid) output.auto_age_us = ElapsedUs(sample.now, in.frame.rx_us);
    output.auto_fresh = param_.auto_enabled && in.frame.valid &&
                        Fresh(sample.now, in.frame.rx_us, param_.auto_timeout_us);
    output.reason = in.conflict ? Reason::CONFLICT : reason_;
    output.waiting_center = takeover_;
    if (in.stop || mode == Mode::RELAX ||
        (in.local && state_ == State::RELAX && !in.left_edge && !in.right_edge))
    {
      // A stopped takeover needs a later physical confirmation and a new arm edge.
      if (takeover_ && !in.stop && in.new_rc && in.rc.right == 1 && Neutral(sample))
      {
        takeover_ = false;
        takeover_seq_ = in.rc.seq;
        output.reason = reason_ = Reason::NONE;
      }
      return Stop(output, Fault::NONE);
    }
    if (state_ == State::FAULT) return Stop(output, fault_);
    if (!config_valid_) return Stop(output, Fault::CONFIG);

    const uint64_t elapsed =
        state_ == State::ENABLING ? ElapsedUs(sample.now, enable_start_us_) : 0;
    if (elapsed >= Guard::ENABLE_TIMEOUT_US)
    {
      return Stop(output, Fault::ENABLE_TIMEOUT);
    }

    const Fault fault =
        Guard::CheckInputs(param_, kinematics_, mode, sample, output, big_valid);
    if (fault != Fault::NONE) return Stop(output, fault);

    if (in.local)
    {
      if (automatic_ && (in.malformed || !Guard::FiniteTarget(in.frame)))
        return Stop(output, Fault::COMMAND);
      Select(mode, sample, output);
      if (!armed_) return Stop(output, Fault::NONE);
    }
    else if (mode == Mode::AUTOPATROL)
      return Stop(output, Fault::COMMAND);

    const bool dm_enabled = sample.pit_state == 1 && sample.big_state == 1;
    if (state_ == State::ACTIVE && !dm_enabled) return Stop(output, Fault::MOTOR);
    if (state_ != State::ACTIVE)
    {
      if (state_ == State::RELAX)
      {
        state_ = State::ENABLING;
        enable_start_us_ = sample.now;
      }
      // 仅接受使能开始之后的反馈。比较帧龄可跨越时钟回绕点。
      // A post-arm frame is younger than the arming interval, even across wrap.
      if (!dm_enabled || ElapsedUs(sample.now, sample.pit_stamp) >= elapsed ||
          ElapsedUs(sample.now, sample.big_stamp) >= elapsed ||
          ElapsedUs(sample.now, sample.small_stamp) >= elapsed)
      {
        output.state = State::ENABLING;
        return output;
      }
      state_ = State::ACTIVE;
    }

    output.automatic = automatic_;
    output.behavior = takeover_                  ? Behavior::LINK_HOLD
                      : !automatic_              ? Behavior::MANUAL
                      : in.frame.has_target      ? Behavior::TRACK
                      : mode == Mode::AUTOPATROL ? Behavior::PATROL
                                                 : Behavior::MANUAL;
    output.big_hold = output.behavior == Behavior::LINK_HOLD;
    if (!Solve(sample, output))
    {
      return Stop(output, Fault::OUTPUT);
    }
    output.state = state_;
    output.chassis_allowed = mode == Mode::FOLLOW && (!in.local || permit_);
    return output;
  }

 private:
  friend class ::SynergeticGimbal;

  static bool Neutral(const Sample& s)
  {
    return s.manual_online && !s.input.conflict && s.input.rc.centered &&
           !s.input.rc.motion &&
           Fresh(s.now, s.input.rc.rx_us, Guard::COMMAND_MAX_AGE_US) &&
           Fresh(s.now, s.command_stamp, Guard::COMMAND_MAX_AGE_US);
  }

  void Select(Mode mode, const Sample& s, Output& out)
  {
    const auto& in = s.input;
    const bool manual = in.rc.right == 1;
    const bool new_top = in.from_top && in.top_seq != takeover_seq_ &&
                         in.top_seq - takeover_seq_ < 0x80000000u;
    const bool patrol = mode == Mode::AUTOPATROL;
    if (patrol) permit_ = false;
    if (automatic_ && (in.gap || !out.auto_fresh))
    {
      // Arming has no stable reference to hold. Drop the run request.
      if (state_ != State::ACTIVE) armed_ = false;
      automatic_ = permit_ = false;
      takeover_ = interlock_ = true;
      reason_ = Reason::TIMEOUT;
    }
    else if (takeover_)
    {
      if (manual && in.new_rc && Neutral(s))
      {
        takeover_ = false;
        takeover_seq_ = in.rc.seq;
        reason_ = Reason::NONE;
      }
    }
    else if (manual)
    {
      automatic_ = false;
      reason_ = Reason::NONE;
      if (in.left_edge && in.new_rc && Neutral(s) &&
          (!interlock_ || (!patrol && new_top)))
      {
        armed_ = true;
        if (!patrol)
        {
          permit_ = true;
          interlock_ = false;
        }
      }
    }
    else if (!automatic_ && (in.left_edge || (in.right_edge && in.right_was_top)))
    {
      reason_ = !param_.auto_enabled ? Reason::DISABLED : in.admission;
      if (reason_ == Reason::NONE && !out.auto_fresh) reason_ = Reason::STALE;
      if (reason_ == Reason::NONE &&
          (in.malformed || !Guard::FiniteTarget(in.frame) ||
           (interlock_ && (!patrol || !in.right_edge || !in.right_was_top || !armed_)) ||
           (!armed_ && (!in.left_edge || !Neutral(s)))))
        reason_ = Reason::UNAUTHORIZED;
      if (reason_ == Reason::NONE) automatic_ = armed_ = true;
    }
    out.reason = reason_;
    out.waiting_center = takeover_;
  }

  // 角度环输入已在机械限位内。兼容旧配置，避免 PID 再次回绕半圈误差。
  // Errors are already constrained. Ignore legacy cycle flags on the angle loops.
  static LibXR::PID<float>::Param AngleLoop(LibXR::PID<float>::Param param)
  {
    param.cycle = false;
    return param;
  }

  void ClearFeedForward()
  {
    pid_yaw_angle_.SetFeedForward(0);
    pid_pit_angle_.SetFeedForward(0);
    pid_yaw_omega_.SetFeedForward(0);
    pid_pit_omega_.SetFeedForward(0);
  }

  bool FeedForward(const AutoFrame& f, Output& out)
  {
    auto limit = [](float value, float sign, float angle, float low, float high)
    {
      if ((angle <= low && sign * value < 0) || (angle >= high && sign * value > 0))
        return 0.0f;
      return value;
    };
    auto yaw = [&](float v)
    { return limit(v, 1, out.small, kinematics_.SmallMin(), kinematics_.SmallMax()); };
    auto pit = [&](float v)
    {
      return limit(v, param_.pit_sign, out.pit, kinematics_.PitMin(),
                   kinematics_.PitMax());
    };
    out.yaw_ff = yaw(f.yaw_dot);
    out.pit_ff = pit(f.pit_dot);
    out.yaw_torque_ff = param_.j_yaw * yaw(f.yaw_ddot);
    out.pit_torque_ff = param_.j_pit * pit(f.pit_ddot);
    if (!std::isfinite(out.yaw_torque_ff) || !std::isfinite(out.pit_torque_ff))
      return false;
    // LibXR includes feed-forward before its finite check, anti-windup and clamp.
    pid_yaw_angle_.SetFeedForward(out.yaw_ff);
    pid_pit_angle_.SetFeedForward(out.pit_ff);
    pid_yaw_omega_.SetFeedForward(out.yaw_torque_ff);
    pid_pit_omega_.SetFeedForward(out.pit_torque_ff);
    return true;
  }

  /**
   * @brief 根据摇杆输入和关节限位更新目标，计算三轴串级 PID 输出。
   *        Update the targets within joint limits and run the three cascaded PID loops.
   *
   * @param sample 本周期的摇杆输入和反馈。
   *               Stick inputs and feedback for this cycle.
   * @param output 保存关节角、控制目标和力矩请求。
   *               Joint angles, control targets and torque requests.
   * @return 运动学解算值、角速度目标和力矩请求均为有限值时返回 true。
   *         True if all kinematic values, rate targets and torque requests are finite.
   */
  bool Solve(const Sample& sample, Output& output)
  {
    // 乘以微秒换算系数，保持原有 PID 步长的单精度舍入。
    // Multiplication preserves the original single-precision rounding of the PID step.
    const float dt = static_cast<float>(sample.period) * 1e-6f;
    ClearFeedForward();
    const bool entering = previous_ != output.behavior || last_auto_ != output.automatic;
    if (entering)
    {
      pid_yaw_angle_.Reset();
      pid_pit_angle_.Reset();
      pid_big_follow_.Reset();
      pid_big_hold_.Reset();
      pid_yaw_omega_.SetIntegralError(0);
      pid_big_omega_.SetIntegralError(0);
      // Retain the pitch rate integral supporting gravity.
      hold_big_ = sample.big_yaw;
    }
    bool takeover = previous_ == Behavior::LINK_HOLD && entering;
    previous_ = output.behavior;
    last_auto_ = output.automatic;
    const auto targets =
        kinematics_.Motion(param_, sample, output.small, output.pit, takeover ? 0.f : dt,
                           output.behavior, entering);
    if (output.behavior == Behavior::TRACK && !FeedForward(sample.input.frame, output))
      return false;
    const float yaw_omega = Kinematics::YawRate(sample);
    if (!Guard::CheckTargets(targets, yaw_omega)) return false;
    output.yaw_target = targets.yaw;
    output.pit_target = targets.pit;

    const float target_yaw_omega =
        pid_yaw_angle_.Calculate(targets.yaw_error, 0.0f, yaw_omega, dt);
    const float target_pit_omega =
        pid_pit_angle_.Calculate(targets.pit_error, 0.0f, sample.gyro_y, dt);

    // 死区内大轴仍闭环保持零惯性角速度。
    // Inside the deadband the platform rate loop still targets zero inertial rate.
    output.yaw_rate_target = target_yaw_omega;
    output.pit_rate_target = target_pit_omega;
    if (output.big_hold)
    {
      output.big_target = hold_big_;
      const float error = Wrap(hold_big_ - sample.big_yaw);
      if (!std::isfinite(error)) return false;
      output.big_rate_target = pid_big_hold_.Calculate(error, 0, sample.big_rate, dt);
      output.hold_stable =
          !entering && std::abs(error) < 0.01f && std::abs(targets.yaw_error) < 0.01f &&
          std::abs(targets.pit_error) < 0.01f && std::abs(sample.big_rate) < 0.02f &&
          std::abs(yaw_omega) < 0.02f && std::abs(sample.gyro_y) < 0.02f;
    }
    else if (std::abs(output.small) > param_.deadband)
    {
      output.big_rate_target =
          pid_big_follow_.Calculate(0, -param_.follow_sign * output.small, dt);
    }
    else
    {
      pid_big_follow_.Reset();
    }
    if (!Guard::CheckRates(target_yaw_omega, target_pit_omega, output.big_rate_target))
    {
      return false;
    }
    auto& big_angle = output.big_hold ? pid_big_hold_ : pid_big_follow_;
    const float limited_rate = kinematics_.LimitBigRate(output.big_rate_target);
    if (limited_rate != output.big_rate_target)
    {
      big_angle.SetIntegralError(0);
      output.big_rate_target = limited_rate;
    }

    output.yaw_torque = pid_yaw_omega_.Calculate(target_yaw_omega, yaw_omega, dt);
    output.pit_torque =
        param_.pit_sign * pid_pit_omega_.Calculate(target_pit_omega, sample.gyro_y, dt);
    output.big_torque =
        pid_big_omega_.Calculate(output.big_rate_target, sample.big_rate, dt);

    if (!Guard::CheckTorques(output))
    {
      return false;
    }

    Guard::LimitTorque(output.small, kinematics_.SmallMin(), kinematics_.SmallMax(),
                       output.yaw_torque, pid_yaw_angle_, pid_yaw_omega_);
    Guard::LimitTorque(output.pit, kinematics_.PitMin(), kinematics_.PitMax(),
                       output.pit_torque, pid_pit_angle_, pid_pit_omega_);
    if (!kinematics_.BigUnlimited())
    {
      // 行程使用展开角，不能用发布给底盘的单圈角。
      // Check the unwrapped joint angle even when the published yaw wraps.
      Guard::LimitTorque(kinematics_.BigJointAngle(), kinematics_.BigSoftMin(),
                         kinematics_.BigSoftMax(), output.big_torque, big_angle,
                         pid_big_omega_);
    }
    output.yaw_i = pid_yaw_omega_.GetIntegralError();
    output.pit_i = pid_pit_omega_.GetIntegralError();
    output.big_i = pid_big_omega_.GetIntegralError();
    return true;
  }

  /// 放松或锁存故障。保留本拍关节读数与大轴圈数，不重复解算反馈。
  /// Relax or latch a fault. Preserve joint readings without replaying the sample.
  Output Stop(Output output, Fault reason)
  {
    if (state_ == State::ACTIVE)
    {
      pid_yaw_angle_.Reset();
      pid_yaw_omega_.Reset();
      pid_pit_angle_.Reset();
      pid_pit_omega_.Reset();
      pid_big_follow_.Reset();
      pid_big_omega_.Reset();
    }
    armed_ = automatic_ = permit_ = false;
    if (takeover_) interlock_ = true;
    output.chassis_allowed = output.automatic = output.big_hold = output.hold_stable =
        false;
    output.waiting_center = takeover_;
    output.behavior = previous_ = Behavior::IDLE;
    output.yaw_rate_target = output.pit_rate_target = output.big_target = 0;
    output.yaw_ff = output.pit_ff = output.yaw_torque_ff = output.pit_torque_ff = 0;
    output.yaw_i = output.pit_i = output.big_i = 0;
    pid_big_hold_.Reset();
    ClearFeedForward();
    fault_ = reason;
    state_ = reason == Fault::NONE ? State::RELAX : State::FAULT;
    output.state = state_;
    output.fault = fault_;
    output.yaw_target = output.pit_target = output.big_rate_target = 0.0f;
    output.yaw_torque = output.pit_torque = output.big_torque = 0.0f;
    return output;
  }

  const JointSettings param_;
  Kinematics kinematics_;
  LibXR::PID<float> pid_yaw_angle_;
  LibXR::PID<float> pid_yaw_omega_;
  LibXR::PID<float> pid_pit_angle_;
  LibXR::PID<float> pid_pit_omega_;
  LibXR::PID<float> pid_big_follow_;
  LibXR::PID<float> pid_big_omega_;
  LibXR::PID<float> pid_big_hold_;
  const bool config_valid_;
  Behavior previous_ = Behavior::IDLE;
  Reason reason_ = Reason::NONE;
  bool armed_{}, automatic_{}, permit_{}, takeover_{}, interlock_{};
  uint32_t takeover_seq_{};
  float hold_big_{};
  bool last_auto_{};

  State state_ = State::RELAX;
  Fault fault_ = Fault::NONE;
  uint64_t enable_start_us_ = 0;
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
  const char* snapshot_topic = nullptr;
  const char* auto_topic = "synergetic_auto_cmd";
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

  enum class Source : uint32_t
  {
    MANUAL = 0x20,
    AUTO_MID,
    AUTO_BOT
  };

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
    CONTINUOUS_READY,  ///< 连续旋转模式已进入闭环
    ///< Continuous mode is active
    CHASSIS_RELAX,
    CHASSIS_FOLLOW,
    LOCAL_ACTIVE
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
        motor_pit_(motor_pit),
        motor_small_yaw_(motor_small_yaw),
        motor_big_yaw_(motor_big_yaw),
        controller_(param.control),
        local_(param.snapshot_topic != nullptr),
        inbox_(param.control.auto_timeout_us),
        gimbal_cmd_(param.command_topic),
        head_euler_(param.head_euler_topic),
        head_gyro_(param.head_gyro_topic, Gyro::Zero()),
        big_euler_(param.big_euler_topic),
        big_gyro_(param.big_gyro_topic, Gyro::Zero()),
        topic_yaw_angle_(LibXR::Topic::CreateTopic<float>(param.yaw_topic)),
        topic_pit_angle_(LibXR::Topic::CreateTopic<float>(param.pitch_topic)),
        topic_status_(LibXR::Topic::CreateTopic<Synergetic::Output>(param.status_topic))
  {
    auto mode_callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, SynergeticGimbal* gimbal, uint32_t event_id)
        {
          const bool link_event = event_id == CMD::CMD_EVENT_START_CTRL ||
                                  event_id == CMD::CMD_EVENT_LOST_CTRL;
          if (link_event || event_id == 0) gimbal->RequestMode(Mode::RELAX);
          if (gimbal->local_)
          {
            if (link_event)
              gimbal->inbox_.Reconnect();
            else if (!in_isr)
              gimbal->RecordEdge(event_id);
          }
          else if (!link_event && event_id != 0)
            gimbal->RequestMode(static_cast<Mode>(event_id));
        },
        this);
    for (auto mode : {Mode::RELAX, Mode::FOLLOW, Mode::CONTINUOUS})
    {
      gimbal_event_.Register(static_cast<uint32_t>(mode), mode_callback);
    }
    if (local_)
    {
      gimbal_event_.Register(static_cast<uint32_t>(Mode::AUTOPATROL), mode_callback);
      for (auto src : {Source::MANUAL, Source::AUTO_MID, Source::AUTO_BOT})
        gimbal_event_.Register(static_cast<uint32_t>(src), mode_callback);
      auto rc = LibXR::Topic::Callback::Create(
          [](bool isr, Synergetic::Inbox* inbox, const Synergetic::RemoteFrame& frame)
          {
            if (!isr) inbox->Remote(frame, LibXR::Timebase::GetMicroseconds());
          },
          &inbox_);
      LibXR::Topic::CreateTopic<Synergetic::RemoteFrame>(param.snapshot_topic)
          .RegisterCallback(rc);
      if (param.control.auto_enabled && param.auto_topic)
      {
        auto topic = LibXR::Topic::CreateTopic<Synergetic::AutoFrame>(param.auto_topic);
        auto cb = LibXR::Topic::Callback::Create(
            [](bool isr, Synergetic::Inbox* inbox, const Synergetic::AutoFrame& frame)
            {
              if (!isr) inbox->Receive(frame, LibXR::Timebase::GetMicroseconds());
            },
            &inbox_);
        topic.RegisterCallback(cb);
      }
    }
    cmd_.GetEvent().Register(CMD::CMD_EVENT_START_CTRL, mode_callback);
    cmd_.GetEvent().Register(CMD::CMD_EVENT_LOST_CTRL, mode_callback);

    thread_.Create(this, ThreadFunc, thread_name, task_stack_depth, thread_priority);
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
  LibXR::Event& GetEvent() { return gimbal_event_; }
  void ResetAutoSession(uint32_t epoch) { inbox_.ResetSession(epoch); }

 private:
  /**
   * @brief 云台控制线程入口，每 1 ms 采样并执行一次控制。
   *        Gimbal control thread entry point. Sample inputs and run control every 1 ms.
   *
   * @param gimbal 在线程运行期间保持有效的云台实例。
   *               Gimbal instance that remains valid for the lifetime of the thread.
   */
  static void ThreadFunc(SynergeticGimbal* gimbal)
  {
    auto last_wakeup = LibXR::Timebase::GetMilliseconds();
    gimbal->last_sample_time_ = LibXR::Timebase::GetMicroseconds();

    while (true)
    {
      const auto sample = gimbal->Update();
      gimbal->Control(sample);
      LibXR::Thread::SleepUntil(last_wakeup, 1);
    }
  }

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
    using Message = LibXR::Topic::Message<T>;
    using Snapshot = LibXR::LatestSnapshot<Message>;

   public:
    // 每个 Topic 串行派发，只有云台线程读取。回调内不等待。
    // Each Topic serializes writes. Only the gimbal thread reads the snapshot.
    explicit Input(const char* name, const T& initial = {})
        : latest_(Message{{}, initial})
    {
      auto callback = LibXR::Topic::Callback::Create(
          [](bool, Snapshot* latest, LibXR::MicrosecondTimestamp stamp, const T& data)
          { latest->Store({stamp, data}); }, &latest_);
      LibXR::Topic(LibXR::Topic::WaitTopic(name)).RegisterCallback(callback);
    }

    Message Poll()
    {
      Message message;
      latest_.LoadLatest(message);
      return message;
    }

   private:
    Snapshot latest_;
  };

  /**
   * @brief 轮询命令和两路 IMU，更新三台电机反馈并记录采样间隔。
   *        Poll the command and both IMUs, update all three motors and measure the sample
   *        interval.
   *
   * @return 本拍的输入快照，电机时间戳取自驱动收到反馈帧的时刻。
   *         Inputs for this tick with motor timestamps taken at frame reception.
   */
  Synergetic::Sample Update()
  {
    Synergetic::Sample sample{};
    const auto& command = gimbal_cmd_.Poll();
    const auto& head_euler = head_euler_.Poll();
    const auto& head_gyro = head_gyro_.Poll();
    const auto& big_euler = big_euler_.Poll();
    const auto& big_gyro = big_gyro_.Poll();

    sample.command_stamp = command.timestamp;
    sample.head_euler_stamp = head_euler.timestamp;
    sample.head_gyro_stamp = head_gyro.timestamp;
    sample.big_euler_stamp = big_euler.timestamp;
    sample.big_gyro_stamp = big_gyro.timestamp;

    sample.manual_online = cmd_.Online() && cmd_.GetCtrlMode() == CMD::Mode::CMD_OP_CTRL;
    sample.yaw_stick = command.data.yaw;
    sample.pit_stick = command.data.pit;

    if (sample.head_euler_stamp != 0)
    {
      sample.pitch = head_euler.data.Pitch();
      sample.yaw = head_euler.data.Yaw();
    }
    if (sample.head_gyro_stamp != 0)
    {
      sample.gyro_z = head_gyro.data.z();
      sample.gyro_y = head_gyro.data.y();
    }
    if (sample.big_euler_stamp != 0)
    {
      sample.big_yaw = big_euler.data.Yaw();
    }
    if (sample.big_gyro_stamp != 0)
    {
      sample.big_rate = big_gyro.data.z();
    }

    sample.small_ok = motor_small_yaw_.Update() == LibXR::ErrorCode::OK;
    sample.pit_ok = motor_pit_.Update() == LibXR::ErrorCode::OK;
    sample.big_ok = motor_big_yaw_.Update() == LibXR::ErrorCode::OK;

    const auto& small = motor_small_yaw_.GetFeedback();
    const auto& pit = motor_pit_.GetFeedback();
    const auto& big = motor_big_yaw_.GetFeedback();

    sample.small_stamp = small.rx_us;
    sample.pit_stamp = pit.rx_us;
    sample.big_stamp = big.rx_us;

    sample.small_position = small.abs_angle;
    sample.pit_position = pit.abs_angle;
    sample.big_position = big.position;

    sample.small_state = small.state;
    sample.pit_state = pit.state;
    sample.big_state = big.state;

    sample.small_temp = small.temp;
    sample.pit_temp = pit.temp;
    sample.big_temp = big.temp;

    if (local_)
    {
      const bool stop =
          mode_request_.fetch_and(~STOP_PENDING, std::memory_order_acquire) &
          STOP_PENDING;
      sample.input = inbox_.Take(stop);
      sample.input.conflict = cmd_.GetCtrlMode() != CMD::Mode::CMD_OP_CTRL;
      // Keep stick values paired with the physical switch frame even if CMD republishes.
      sample.yaw_stick = sample.input.rc.yaw;
      sample.pit_stick = sample.input.rc.pit;
    }
    const auto now = LibXR::Timebase::GetMicroseconds();
    sample.period = (now - last_sample_time_).ToMicrosecond();
    last_sample_time_ = now;
    sample.now = now;
    return sample;
  }

  // 不同事件源共用一个原子字。新模式保留待处理的 RELAX 位，只有控制线程清除它。
  // Publish mode and stop together. Only the control thread consumes a pending stop.
  static constexpr uint32_t STOP_PENDING = 1U << 31;
  static_assert(std::atomic<uint32_t>::is_always_lock_free);

  void RecordEdge(uint32_t id)
  {
    const bool left = id < static_cast<uint32_t>(Source::MANUAL);
    const uint8_t pos = left ? (id == 0                                     ? 1
                                : id == static_cast<uint32_t>(Mode::FOLLOW) ? 3
                                                                            : 2)
                             : (id == static_cast<uint32_t>(Source::MANUAL)     ? 1
                                : id == static_cast<uint32_t>(Source::AUTO_MID) ? 3
                                                                                : 2);
    inbox_.Edge(left, pos, LibXR::Timebase::GetMicroseconds());
  }

  void RequestMode(Mode mode)
  {
    const uint32_t request = static_cast<uint32_t>(mode);
    if (mode == Mode::RELAX)
    {
      mode_request_.store(request | STOP_PENDING, std::memory_order_release);
      return;
    }
    uint32_t previous = mode_request_.load(std::memory_order_relaxed);
    while (!mode_request_.compare_exchange_weak(
        previous, request | (previous & STOP_PENDING), std::memory_order_release,
        std::memory_order_relaxed))
    {
    }
  }

  /// 放松至少占一拍，同时保留后续运行请求。
  /// Spend a full tick in RELAX without losing a later run request.
  Mode ConsumeMode()
  {
    const auto request =
        mode_request_.fetch_and(~STOP_PENDING, std::memory_order_acquire);
    return (request & STOP_PENDING) ? Mode::RELAX : static_cast<Mode>(request);
  }

  bool StopRequested() const
  {
    return (mode_request_.load(std::memory_order_acquire) & STOP_PENDING) ||
           !cmd_.Online() || cmd_.GetCtrlMode() != CMD::Mode::CMD_OP_CTRL;
  }

  /// 每次电机调用或 Topic 发布都可能触发停机回调。
  /// A motor call or Topic publication can deliver a stop before the next command.
  bool Drive(const Synergetic::Output& output)
  {
    if (StopRequested()) return false;
    SetTorque(motor_pit_, output.pit_torque);
    if (StopRequested()) return false;
    SetTorque(motor_small_yaw_, output.yaw_torque);
    if (StopRequested()) return false;
    SetTorque(motor_big_yaw_, output.big_torque);

    if (StopRequested()) return false;
    float yaw = output.big;
    float level = 0.0f;
    topic_yaw_angle_.Publish(yaw, last_sample_time_);
    if (StopRequested()) return false;
    topic_pit_angle_.Publish(level, last_sample_time_);
    return !StopRequested();
  }

  /// 使能途中收到放松请求时，禁止继续使能另一轴。
  /// Stop arming immediately if a release arrives between motor commands.
  bool Arm(const Synergetic::Sample& sample)
  {
    motor_small_yaw_.Relax();
    if (StopRequested()) return false;
    EnableDmMotor(motor_pit_, sample.pit_state);
    if (StopRequested()) return false;
    EnableDmMotor(motor_big_yaw_, sample.big_state);
    return !StopRequested();
  }

  /**
   * @brief 每拍只解算一次。下发中断时立即放松三轴，撤销就绪并发布本拍状态。
   *        Solve once per tick. On interruption release all axes and revoke readiness.
   *
   * @param sample 本拍输入。 / Inputs for this tick.
   */
  void Control(const Synergetic::Sample& sample)
  {
    using Synergetic::State;
    const Mode mode = !local_                     ? ConsumeMode()
                      : sample.input.rc.left == 3 ? Mode::FOLLOW
                      : sample.input.rc.left == 2 ? Mode::AUTOPATROL
                                                  : Mode::RELAX;
    auto output = controller_.Step(mode, sample);
    if ((output.state == State::ACTIVE && !Drive(output)) ||
        (output.state == State::ENABLING && !Arm(sample)) ||
        (output.state == State::FAULT &&
         (!cmd_.Online() || (mode_request_.load() & STOP_PENDING))))
    {
      output = controller_.Stop(output, Synergetic::Fault::NONE);
    }

    if (output.state == State::ACTIVE)
    {
      NotifyReady(local_                     ? Signal::LOCAL_ACTIVE
                  : mode == Mode::CONTINUOUS ? Signal::CONTINUOUS_READY
                                             : Signal::FOLLOW_READY);
    }
    else
    {
      if (output.state != State::ENABLING)
      {
        motor_small_yaw_.Relax();
        motor_pit_.Relax();
        motor_big_yaw_.Relax();
      }
      NotifyReady(Signal::INACTIVE);
    }
    if (local_)
    {
      if (output.state == State::ACTIVE && StopRequested())
      {
        output = controller_.Stop(output, Synergetic::Fault::NONE);
        motor_small_yaw_.Relax();
        motor_pit_.Relax();
        motor_big_yaw_.Relax();
        NotifyReady(Signal::INACTIVE);
      }
      const auto signal =
          output.chassis_allowed ? Signal::CHASSIS_FOLLOW : Signal::CHASSIS_RELAX;
      if (signal != last_chassis_)
      {
        last_chassis_ = signal;
        gimbal_event_.Active(static_cast<uint32_t>(signal));
      }
      output.chassis_follow = signal == Signal::CHASSIS_FOLLOW;
    }
    topic_status_.Publish(output, last_sample_time_);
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
  static void SetTorque(Motor& motor, float value)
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
  static void EnableDmMotor(Motor& motor, uint8_t state)
  {
    if (state == 0)
    {
      motor.Enable();
    }
    else
    {
      SetTorque(motor, 0.0f);
    }
  }

  /**
   * @brief 在就绪信号变化时触发对应事件，抑制连续重复通知。
   *        Emit an event when the readiness signal changes, suppressing repeated
   *        notifications.
   *
   * @param signal 本拍的就绪信号。
   *               Readiness signal for this tick.
   */
  void NotifyReady(Signal signal)
  {
    if (signal == last_signal_)
    {
      return;
    }

    last_signal_ = signal;
    gimbal_event_.Active(static_cast<uint32_t>(signal));
  }

  CMD& cmd_;
  Motor& motor_pit_;
  Motor& motor_small_yaw_;
  Motor& motor_big_yaw_;
  Synergetic::Controller controller_;

  const bool local_;
  Synergetic::Inbox inbox_;
  Signal last_chassis_ = Signal::INACTIVE;
  using Gyro = Eigen::Matrix<float, 3, 1>;
  Input<CMD::GimbalCMD> gimbal_cmd_;
  Input<LibXR::EulerAngle<float>> head_euler_;
  Input<Gyro> head_gyro_;
  Input<LibXR::EulerAngle<float>> big_euler_;
  Input<Gyro> big_gyro_;
  LibXR::Topic topic_yaw_angle_;
  LibXR::Topic topic_pit_angle_;
  LibXR::Topic topic_status_;

  LibXR::MicrosecondTimestamp last_sample_time_{};
  std::atomic<uint32_t> mode_request_{static_cast<uint32_t>(Mode::RELAX)};
  Signal last_signal_ = Signal::INACTIVE;
  LibXR::Event gimbal_event_;

  LibXR::Thread thread_;
};
