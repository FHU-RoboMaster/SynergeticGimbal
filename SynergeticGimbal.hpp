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

#include <atomic>
#include <cstdint>

#include "CMD.hpp"
#include "Motor.hpp"
#include "SynergeticControl.hpp"
#include "can.hpp"
#include "event.hpp"
#include "latest_snapshot.hpp"
#include "message.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"

/// @brief 线程、话题和关节配置。 / Task, topic and joint configuration.
struct SynergeticGimbalParam
{
  SynergeticControlParam control{};    ///< 轴参数 / Joint and PID parameters
  uint16_t small_feedback_id = 0x205;  ///< 小轴反馈 ID / Standard small motor reply ID
  const char* command_topic = "gimbal_cmd";        ///< 手动命令 / Manual input
  const char* head_euler_topic = "dmimu_euler";    ///< 头部姿态 / Head angles
  const char* head_gyro_topic = "dmimu_gyro";      ///< 头部角速度 / Head rates
  const char* big_euler_topic = "dmimu2_euler";    ///< 大轴姿态 / Platform angles
  const char* big_gyro_topic = "dmimu2_gyro";      ///< 大轴角速度 / Platform rates
  const char* yaw_topic = "yawmotor_angle";        ///< 大轴关节角 / Platform joint angle
  const char* pitch_topic = "pitchmotor_angle";    ///< 平台俯仰 / Platform pitch
  const char* status_topic = "synergetic_status";  ///< 三轴诊断 / Controller diagnostics
  uint32_t task_stack_depth = 4096;                ///< 控制栈 / Task stack
  LibXR::Thread::Priority thread_priority =
      LibXR::Thread::Priority::HIGH;  ///< 优先级 / Priority
};

/// @brief 单线程双 YAW 控制。 / Single-thread dual-yaw controller.
/// @note 本实例和所有依赖须常驻。 / All objects must live for the firmware lifetime.
class SynergeticGimbal
{
 public:
  using Param = SynergeticGimbalParam;
  using Mode = Synergetic::Mode;

  /// @brief 三轴就绪状态的边沿。 / Readiness edges from all three axes.
  enum class Signal : uint32_t
  {
    INACTIVE = 0x100,  ///< 退出闭环 / Control deactivated
    FOLLOW_READY,      ///< 随动已就绪 / Following
    CONTINUOUS_READY   ///< 允许连续转动 / Continuous travel permitted
  };

  /**
   * @brief 创建话题并启动 1 kHz 控制线程。 / Create topics and start the 1 kHz task.
   * @param cmd 手动命令源 / Manual command owner
   * @param motor_pit 俯仰 DM / Pitch DM motor
   * @param motor_small_yaw 头部 GM6020 / Head GM6020
   * @param motor_big_yaw 大轴 DM / Platform DM motor
   * @param small_can 小轴反馈所在 CAN / CAN bus carrying small-axis feedback
   * @param param 参数和话题名 / Settings and topic names
   */
  SynergeticGimbal(CMD& cmd, Motor& motor_pit, Motor& motor_small_yaw,
                   Motor& motor_big_yaw, LibXR::CAN& small_can, const Param& param = {})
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
    // 原 GM 驱动的 Update 可返回缓存值。仅旁听时间戳，电机仍只有一个驱动。
    // Observe RX time separately since a cached GM sample can still return OK.
    auto observe = LibXR::CAN::Callback::Create(
        [](bool, SynergeticGimbal* self, const LibXR::CAN::ClassicPack& frame)
        {
          self->small_rx_.Store(
              frame.dlc == 8 ? uint64_t(LibXR::Timebase::GetMicroseconds()) : 0);
        },
        this);
    small_can.Register(observe, LibXR::CAN::Type::STANDARD,
                       LibXR::CAN::FilterMode::ID_RANGE, param.small_feedback_id,
                       param.small_feedback_id);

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
    task_.Create(this, Run, "Synergetic", param.task_stack_depth, param.thread_priority);
  }

  /// @return 请求和就绪事件对象。 / Request and readiness events.
  LibXR::Event& GetEvent() { return event_; }

 private:
  template <class T>
  class Input
  {
   public:
    explicit Input(const char* name) : sub_(name) { sub_.StartWaiting(); }
    void Poll()
    {
      if (!sub_.Available()) return;
      stamp = sub_.GetTimestamp();
      value = sub_.GetData();
      sub_.StartWaiting();
    }
    T value{};
    uint64_t stamp{};

   private:
    LibXR::Topic::ASyncSubscriber<T> sub_;
  };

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

    small_rx_.LoadLatest(s.small_stamp);
    s.small_ok = small_.Update() == LibXR::ErrorCode::OK;
    s.pit_ok = pit_.Update() == LibXR::ErrorCode::OK;
    s.big_ok = big_.Update() == LibXR::ErrorCode::OK;
    const auto& small = small_.GetFeedback();
    const auto& pit = pit_.GetFeedback();
    const auto& big = big_.GetFeedback();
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

  static void Torque(Motor& motor, float value)
  {
    motor.Control(
        Motor::MotorCmd{.mode = Motor::ControlMode::MODE_TORQUE, .torque = value});
  }

  static void Arm(Motor& motor, uint8_t state)
  {
    if (state == 0)
      motor.Enable();
    else
      Torque(motor, 0);
  }

  void Notify(Signal mode)
  {
    if (mode == last_signal_) return;
    last_signal_ = mode;
    event_.Active(uint32_t(mode));
  }

  void Tick()
  {
    const auto s = Read();
    const Mode mode = stop_.exchange(false) ? Mode::RELAX : requested_.load();
    auto out = control_.Step(mode, s);
    // 求解期间的断联或停机优先。 / A stop arriving during the solve takes priority.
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
  LibXR::LatestSnapshot<uint64_t> small_rx_{0};
  LibXR::MicrosecondTimestamp previous_{};
  std::atomic<Mode> requested_{Mode::RELAX};
  std::atomic<bool> stop_{false};
  Signal last_signal_ = Signal::INACTIVE;
  LibXR::Event event_;
  LibXR::Thread task_;
};
