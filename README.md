# SynergeticGimbal

单板双偏航与俯仰随动控制 / Single-board dual-yaw and pitch controller

## 1. 模块作用 / Purpose

`SynergeticGimbal` 在同一块控制板上控制小偏航轴（小轴）、大偏航轴（大轴）和俯仰轴。构造时，模块订阅 CMD 命令和两路 IMU 数据，创建角度与状态 Topic，并启动周期为 1 ms 的控制线程。该线程独占三台电机，每个周期由 [`SynergeticGimbal.hpp`](SynergeticGimbal.hpp) 中的 `Synergetic::Controller::Step()` 计算三轴力矩请求。

`SynergeticGimbal` controls the small yaw axis, the large yaw axis (the platform) and pitch on one board. The constructor subscribes to CMD commands and two IMUs, creates the angle and status Topics and starts a control thread with a 1 ms period. This thread owns all three motors and calls `Synergetic::Controller::Step()` in [`SynergeticGimbal.hpp`](SynergeticGimbal.hpp) each cycle to compute the torque requests.

### 三轴控制 / Axis Control

- **小轴**用头部 IMU 的航向和角速度稳向。控制器按 `yaw_rate` 将偏航杆量换算成角速度，积分得到目标航向，跨越 ±π 时取最短角差。
- **大轴**根据小轴相对中位的机械偏角设定目标角速度，以平台 IMU 的 Z 轴角速度为反馈。偏角进入 `deadband` 后，随动外环复位，速度环继续将平台惯性角速度控制在零附近。
- **俯仰轴**以头部 IMU 的俯仰角和 Y 轴角速度闭环。控制器按 `pit_rate` 将俯仰杆量换算成角速度，积分得到目标俯仰角。`pit_sign` 用于换算编码器与 IMU 的正方向。

小轴和俯仰轴在机械行程内限制目标，下一周期从限幅后的目标继续积分。到达软限位时，若力矩指向限位外，控制器将该轴力矩请求清零，并清除角度环和速度环的积分。

- The **small yaw axis** uses the head IMU for angle and rate feedback. The controller integrates the yaw stick input scaled by `yaw_rate` to obtain the target heading and takes the shortest angular path across ±π.
- The **platform** follows a rate target set by the small yaw encoder offset from center. Its IMU supplies Z-axis rate feedback. Inside `deadband`, the outer loop resets and the rate loop continues to hold the platform near zero inertial rate.
- The **pitch axis** uses the head IMU pitch angle and Y-axis rate for feedback. The controller integrates the pitch stick input scaled by `pit_rate` to obtain the pitch target. `pit_sign` relates the encoder direction to the IMU pitch direction.

Small yaw and pitch targets are limited to the available mechanical travel. Each new integration step starts from the limited target. At either soft limit, the controller blocks outward torque and clears both integrators on that axis.

### 模式与就绪事件 / Modes and Readiness Events

`GetEvent()` 返回 `LibXR::Event&`。激活 `SynergeticGimbal::Mode` 对应的事件 ID 提交模式请求。控制线程仅在就绪状态变化时发出 `SynergeticGimbal::Signal` 事件。

| 请求 | 控制行为 | 就绪状态变化时的事件 |
| --- | --- | --- |
| `Mode::RELAX` | 三轴放松，退出闭环并清除锁存的故障码 | 退出闭环时发出 `Signal::INACTIVE` |
| `Mode::FOLLOW` | 小轴稳向、大轴随动、俯仰独立控制 | `Signal::FOLLOW_READY` |
| `Mode::CONTINUOUS` | 沿用随动控制，要求 `allow_continuous = true` 且 `big_travel = 0` | `Signal::CONTINUOUS_READY` |

在双偏航哨兵配置中，`EventBinder` 将 `FOLLOW_READY` 绑定到底盘 `FOLLOW`，将 `CONTINUOUS_READY` 绑定到 `ROTOR`，将 `INACTIVE` 绑定到 `RELAX`。这样，底盘会等到云台进入闭环后再切换到跟随或小陀螺模式。

上电默认放松。收到 `CMD::CMD_EVENT_START_CTRL` 或 `CMD::CMD_EVENT_LOST_CTRL` 时，模块请求放松。重新上线后需再次请求运行。只有命令源在线且处于 `CMD::Mode::CMD_OP_CTRL` 时，云台才能进入闭环。

在 `RELAX` 下请求运行且输入和配置检查通过后，控制器进入 `ENABLING`。小轴保持放松，两台 DM 电机按反馈状态执行使能或接收零力矩。控制器须收到三轴在本轮使能开始后各自返回的状态为 1 的新帧，才进入 `ACTIVE` 并以当前头部姿态初始化目标。等待达到 100 ms 时，即使本周期刚好就绪，也会锁存 `ENABLE_TIMEOUT`。

`GetEvent()` returns a `LibXR::Event&`. Activate a `SynergeticGimbal::Mode` event ID to request a mode. The control thread emits a `SynergeticGimbal::Signal` event only when readiness changes.

| Request | Control behavior | Event on readiness change |
| --- | --- | --- |
| `Mode::RELAX` | Release all motors, leave closed-loop control and clear the latched fault code | `Signal::INACTIVE` when leaving active control |
| `Mode::FOLLOW` | Stabilize head yaw, follow with the platform and control pitch independently | `Signal::FOLLOW_READY` |
| `Mode::CONTINUOUS` | Follow the head when `allow_continuous = true` and `big_travel = 0` | `Signal::CONTINUOUS_READY` |

In the dual-yaw sentry configuration, `EventBinder` maps `FOLLOW_READY` to chassis `FOLLOW`, `CONTINUOUS_READY` to `ROTOR` and `INACTIVE` to `RELAX`. The chassis waits for the gimbal to enter closed-loop control before following or spinning.

The gimbal starts relaxed. Both `CMD::CMD_EVENT_START_CTRL` and `CMD::CMD_EVENT_LOST_CTRL` request release. A new run request is needed after reconnection. Closed-loop operation requires an online command source in `CMD::Mode::CMD_OP_CTRL`.

A run request in `RELAX` enters `ENABLING` once the input and configuration checks pass. Small yaw stays relaxed. Each DM motor receives an enable command if disabled or zero torque if enabled. All three motors must report state 1 in frames received after arming began. The controller then enters `ACTIVE` and initializes the targets from the current head attitude. At 100 ms, `ENABLE_TIMEOUT` takes priority even if all three motors become ready on that tick.

## 2. 构造接口 / Constructor

```cpp
SynergeticGimbal(
    CMD& cmd, Motor& motor_pit, Motor& motor_small_yaw, Motor& motor_big_yaw,
    const Param& param = {}, const char* thread_name = "Synergetic",
    uint32_t task_stack_depth = 4096,
    LibXR::Thread::Priority thread_priority = LibXR::Thread::Priority::HIGH);
```

### 依赖参数 / Dependencies

四个依赖均为引用，须先于云台创建，并在控制线程运行期间保持有效。

- `cmd` 提供在线状态、控制模式和遥控器上下线事件。云台通过 `param.command_topic` 订阅手动杆量。
- `motor_pit` 为俯仰电机，读取 `Motor::Feedback::abs_angle`。
- `motor_small_yaw` 为小轴 GM6020，读取 `abs_angle`，正常反馈的 `state` 为 1。
- `motor_big_yaw` 为大轴电机，读取 `Motor::Feedback::position`，按反馈周期与传动比换算为关节角。

俯仰和大轴驱动使用 DM 状态码，0 表示失能，1 表示使能，其他值表示故障。三台驱动均须在 `Motor::Feedback::rx_us` 中记录解码帧的接收时间（LibXR 微秒时基）。读取缓存时保留原时间戳。

All four dependencies are references. Construct them before the gimbal and keep them alive for the lifetime of its control thread.

- `cmd` provides link status, control mode and remote link events. The gimbal reads stick inputs from `param.command_topic`.
- `motor_pit` is the pitch motor. Its angle comes from `Motor::Feedback::abs_angle`.
- `motor_small_yaw` is the GM6020 on the small yaw axis. It supplies `abs_angle` and reports `state` 1 when ready.
- `motor_big_yaw` is the platform motor. The controller converts `Motor::Feedback::position` to joint angle using the feedback period and gear ratio.

The pitch and platform drivers use DM state codes. A value of 0 means disabled, 1 means enabled and other values indicate a fault. All three drivers must record the reception time of the decoded frame in `Motor::Feedback::rx_us` using the LibXR microsecond clock. Cached reads retain the original timestamp.

### 配置参数 / Configuration Parameters

- `param` 的类型 `SynergeticGimbal::Param` 是 `SynergeticGimbalParam` 的别名。`param.control` 保存三轴控制参数，其他八个字段指定 Topic 名称，见第 3 节。
- `thread_name` 为控制线程名，默认 `"Synergetic"`。
- `task_stack_depth` 为控制线程栈大小，默认 4096 字节。
- `thread_priority` 为控制线程优先级，默认 `LibXR::Thread::Priority::HIGH`。

`param.control` 的类型为 `SynergeticControlParam`。角度单位为 rad，角速度为 rad/s，力矩为 N·m。

| 字段 | 默认值 | 含义与约束 |
| --- | --- | --- |
| `calibrated` | `false` | 确认实机标定。为 `false` 时请求运行会触发 `CONFIG` |
| `allow_continuous` | `false` | 允许请求连续旋转模式，机构与线束须支持连续转动 |
| `small_zero` | 0 | 小轴对中时的编码器角 |
| `small_min`、`small_max` | 0、0 | 相对中位的有符号行程，须满足 `-π < small_min < -deadband` 和 `deadband < small_max < π` |
| `deadband` | 0.03 | 小轴回中死区半宽，须非负 |
| `follow_sign` | +1 | 大轴随动方向，取 +1 或 -1 |
| `big_zero`、`big_ratio` | 0、0 | 关节零位对应的电机位置，以及电机转角与关节转角之比。传动比须大于 0 |
| `big_period` | 0 | 电机位置反馈的回绕周期。连续位置反馈填 0，回绕反馈填实测正周期 |
| `big_travel` | 0 | 大轴关节从零位到单侧保护边界的角度。有限行程填正值，无限位填 0 |
| `pit_zero`、`pit_min`、`pit_max` | 均为 0 | 俯仰中位和两端限位的编码器绝对角。相对中位的最短角差须一负一正，跨度小于 π |
| `pit_sign` | -1 | 编码器与 IMU 的俯仰正方向相同取 +1，相反取 -1 |
| `yaw_rate`、`pit_rate` | 1、1 | 满杆偏航和俯仰角速度，均须为正，分别不超过 `pid_big_follow.out_limit` 和 `pid_pit_angle.out_limit` |

- `param` has type `SynergeticGimbal::Param`, an alias of `SynergeticGimbalParam`. `param.control` holds the axis settings. The other eight fields name the Topics in section 3.
- `thread_name` names the control thread and defaults to `"Synergetic"`.
- `task_stack_depth` sets the stack size in bytes and defaults to 4096.
- `thread_priority` defaults to `LibXR::Thread::Priority::HIGH`.

`param.control` has type `SynergeticControlParam`. Angles are in rad, rates in rad/s and torques in N·m.

| Field | Default | Meaning and constraints |
| --- | --- | --- |
| `calibrated` | `false` | Confirms calibration on the machine. A run request with this flag clear raises `CONFIG` |
| `allow_continuous` | `false` | Permits continuous mode when the mechanism and wiring allow unrestricted rotation |
| `small_zero` | 0 | Small yaw encoder angle at center |
| `small_min`, `small_max` | 0, 0 | Signed offsets from center satisfying `-π < small_min < -deadband` and `deadband < small_max < π` |
| `deadband` | 0.03 | Nonnegative half-width of the centering deadband |
| `follow_sign` | +1 | Platform follow direction, +1 or -1 |
| `big_zero`, `big_ratio` | 0, 0 | Motor position at joint zero and the positive ratio of motor travel to joint travel |
| `big_period` | 0 | Motor feedback wrap period. Use 0 for continuous position or the measured positive period for wrapping feedback |
| `big_travel` | 0 | Platform travel from zero to either stop threshold. Use a positive value for bounded travel or 0 for unrestricted rotation |
| `pit_zero`, `pit_min`, `pit_max` | All 0 | Absolute encoder angles at center and both stops. The shortest offsets from center must straddle zero and span less than π |
| `pit_sign` | -1 | +1 if the encoder and IMU pitch directions agree, -1 otherwise |
| `yaw_rate`, `pit_rate` | 1, 1 | Positive full-stick rates bounded by `pid_big_follow.out_limit` and `pid_pit_angle.out_limit`, respectively |

### 串级 PID / Cascaded PID Loops

| 关节 / Axis | 外环，输出角速度 / Outer loop, rad/s | 内环，输出力矩 / Inner loop, N·m |
| --- | --- | --- |
| 小轴 / Small yaw | `pid_yaw_angle` | `pid_yaw_omega` |
| 俯仰 / Pitch | `pid_pit_angle` | `pid_pit_omega` |
| 大轴 / Platform | `pid_big_follow` | `pid_big_omega` |

六个字段均为 `LibXR::PID<float>::Param`，按 `{k, p, i, d, i_limit, out_limit, cycle}` 填写，默认 `{1, 0, 0, 0, 0, 0, false}`。各数值须有限，`k` 和 `p` 须为正，`i`、`d` 和 `i_limit` 须非负，`out_limit` 须大于 `LibXR::PID_SIGMA`。大轴随动环和三个角速度环的 `cycle` 须为 `false`。小轴 `pid_yaw_omega.out_limit` 上限为 2.223 N·m。

All six fields use `LibXR::PID<float>::Param` in the order `{k, p, i, d, i_limit, out_limit, cycle}`, defaulting to `{1, 0, 0, 0, 0, 0, false}`. All numbers must be finite. The controller requires positive `k` and `p`, nonnegative `i`, `d` and `i_limit`, and `out_limit` above `LibXR::PID_SIGMA`. Set `cycle` to `false` for the platform follow loop and all three rate loops. The maximum `pid_yaw_omega.out_limit` is 2.223 N·m.

## 3. Topic

| Topic | 方向 | 类型 | 说明 |
| --- | --- | --- | --- |
| `param.command_topic`（默认 `gimbal_cmd`） | 订阅 | `CMD::GimbalCMD` | 手动杆量 `yaw`、`pit`，按 [-1, 1] 限幅 |
| `param.head_euler_topic`（默认 `dmimu_euler`） | 订阅 | `LibXR::EulerAngle<float>` | 头部偏航角和俯仰角 |
| `param.head_gyro_topic`（默认 `dmimu_gyro`） | 订阅 | `Eigen::Matrix<float, 3, 1>` | 头部 Z、Y 轴角速度 |
| `param.big_euler_topic`（默认 `dmimu2_euler`） | 订阅 | `LibXR::EulerAngle<float>` | 平台航向，用于检查数据有效性 |
| `param.big_gyro_topic`（默认 `dmimu2_gyro`） | 订阅 | `Eigen::Matrix<float, 3, 1>` | 平台 Z 轴角速度，作为大轴速度环反馈 |
| `param.yaw_topic`（默认 `yawmotor_angle`） | 发布 | `float` | 大轴相对安装座的关节角，折算到 [-π, π] |
| `param.pitch_topic`（默认 `pitchmotor_angle`） | 发布 | `float` | 大轴平台的固定俯仰角 0 |
| `param.status_topic`（默认 `synergetic_status`） | 发布 | `Synergetic::Output` | 每周期的关节读数、目标、力矩请求、状态与故障码 |

五个输入 Topic 须在云台构造前创建。`yawmotor_angle` 和 `pitchmotor_angle` 仅在 `ACTIVE` 时发布。与 `Chassis<Omni>` 配合时，保持这两个默认名称，将底盘的 `gimbal_euler_topic_name` 设为平台姿态 Topic（默认 `dmimu2_euler`）。

`synergetic_status` 每周期发布。`pit` 是头部俯仰相对中位的机械偏角，`small` 是小轴偏角，`big` 是大轴单圈关节角。放松时仍可通过 `raw_small`、`raw_big`、`raw_pit` 读取驱动最近的反馈。下游模块使用缓存角度前应检查 `state` 和 Topic 时间戳。

| Topic | Direction | Type | Meaning |
| --- | --- | --- | --- |
| `param.command_topic` (default `gimbal_cmd`) | Subscribe | `CMD::GimbalCMD` | Manual `yaw` and `pit` inputs clamped to [-1, 1] |
| `param.head_euler_topic` (default `dmimu_euler`) | Subscribe | `LibXR::EulerAngle<float>` | Head yaw and pitch |
| `param.head_gyro_topic` (default `dmimu_gyro`) | Subscribe | `Eigen::Matrix<float, 3, 1>` | Head Z- and Y-axis rates |
| `param.big_euler_topic` (default `dmimu2_euler`) | Subscribe | `LibXR::EulerAngle<float>` | Platform heading used for input validation |
| `param.big_gyro_topic` (default `dmimu2_gyro`) | Subscribe | `Eigen::Matrix<float, 3, 1>` | Platform Z-axis rate for the inner loop |
| `param.yaw_topic` (default `yawmotor_angle`) | Publish | `float` | Platform joint angle relative to its mount, wrapped to [-π, π] |
| `param.pitch_topic` (default `pitchmotor_angle`) | Publish | `float` | Fixed platform pitch of zero |
| `param.status_topic` (default `synergetic_status`) | Publish | `Synergetic::Output` | Joint readings, targets, torque requests, state and fault code for each tick |

Create all five input Topics before constructing the gimbal. The gimbal publishes `yawmotor_angle` and `pitchmotor_angle` only in `ACTIVE`. With `Chassis<Omni>`, keep these default names and set the chassis parameter `gimbal_euler_topic_name` to the platform attitude Topic (`dmimu2_euler` by default).

The controller publishes `synergetic_status` every tick. Read `pit` for the head pitch offset from center, `small` for the small yaw offset and `big` for the wrapped platform joint angle. The latest driver readings in `raw_small`, `raw_big` and `raw_pit` remain available for calibration while relaxed. Consumers should check `state` and the Topic timestamp before using cached angles.

### 状态与故障 / State and Faults

`Synergetic::Output` 中的 `yaw_target`、`pit_target` 为头部惯性角目标，`big_rate_target` 为平台角速度目标。`yaw_torque`、`pit_torque`、`big_torque` 依次为小轴、俯仰和大轴力矩请求。

`Synergetic::Output::state` 取 `Synergetic::State` 的值。只有 `ACTIVE` 允许非零力矩请求。`RELAX`、`ENABLING` 和 `FAULT` 的三轴力矩请求均为零。`fault` 记录 `Synergetic::Fault` 故障码，无故障时为 `NONE`。

In `Synergetic::Output`, `yaw_target` and `pit_target` are the inertial angle targets for the head. `big_rate_target` is the platform rate target. `yaw_torque`, `pit_torque` and `big_torque` are the torque requests for small yaw, pitch and the platform, respectively.

`Synergetic::Output::state` holds a `Synergetic::State` value. Only `ACTIVE` permits nonzero torque requests. All three requests are zero in `RELAX`, `ENABLING` and `FAULT`. The `fault` field holds a `Synergetic::Fault` code and defaults to `NONE`.

| 故障码 / Fault | 触发条件 | Trigger |
| --- | --- | --- |
| `CONFIG` | 未确认标定，或第 2 节的参数检查未通过 | Calibration is unconfirmed or the settings fail the checks in section 2 |
| `CONTINUOUS_BLOCKED` | 请求连续旋转时，`allow_continuous` 为假或 `big_travel` 大于 0 | Continuous mode requested with permission off or a positive travel limit |
| `TIMING` | 采样间隔为 0 或超过 10 ms | Sample interval is zero or exceeds 10 ms |
| `COMMAND` | 手动控制不可用、杆量无效或命令超过 100 ms | Manual control unavailable, invalid stick input or command older than 100 ms |
| `IMU` | 任一 IMU 输入无效或超过 50 ms | Any IMU input is invalid or older than 50 ms |
| `MOTOR` | 驱动更新失败、反馈无效或超过 50 ms，或闭环中电机失能 | Driver update failed, feedback invalid or older than 50 ms, or a motor disabled during active control |
| `TEMPERATURE` | 温度无效、小轴超过 75 °C，或大轴、俯仰任一超过 90 °C | Invalid temperature, small yaw above 75 °C, or platform or pitch above 90 °C |
| `DATUM_LOST` | 无法确定大轴位置或回绕反馈丢圈 | Platform position unavailable or turn count lost |
| `TRAVEL` | 大轴达到设定的单侧行程，或小轴、俯仰越过软限位超过 0.05 rad | Platform reaches its configured travel threshold, or small yaw or pitch exceeds a soft limit by more than 0.05 rad |
| `ENABLE_TIMEOUT` | 等待使能达到 100 ms | Arming reaches the 100 ms deadline |
| `OUTPUT` | 角速度目标或力矩请求为非有限值 | Non-finite rate target or torque request |

输入时间戳为 0 或晚于采样时刻时，该输入无效。闭环中发生故障时，模块放松三轴并发出 `Signal::INACTIVE`。排除原因后先请求 `RELAX`，再请求运行。大轴回绕反馈丢圈后，`RELAX` 只能清除故障码，须在已知零位重启以恢复圈数。

A zero or future timestamp invalidates the input. A fault during active control releases all three motors and emits `Signal::INACTIVE`. Correct the cause, request `RELAX` and then request a running mode. If wrapping feedback loses the platform turn count, `RELAX` clears only the fault code. Restart at a known zero position to restore tracking.

## 4. 配置示例 / Configuration Example

在已解析该模块且尚无 `gimbal` 实例的工程中，`xrobot instance add FHU-RoboMaster/SynergeticGimbal --id gimbal` 可添加默认实例。下例取自双偏航哨兵配置，依赖填写为先前创建的实例 ID，六组 PID 使用单引号包裹的 C++ 初始化列表。

**示例中三轴保持放松。** `calibrated` 为 `false`，`small_min`、`small_max` 和 `big_ratio` 为占位值。仅将 `calibrated` 改为 `true` 后请求运行，仍会触发 `CONFIG`。须按实机填写行程、零位、传动比、反馈周期和 PID，再确认标定。

In a project that has resolved the module and has no `gimbal` instance yet, `xrobot instance add FHU-RoboMaster/SynergeticGimbal --id gimbal` adds an instance with default arguments. This example uses the dual-yaw sentry configuration. Dependencies refer to earlier instance IDs. Each PID is a C++ initializer list enclosed in single quotes.

**The example keeps the motors released.** It sets `calibrated` to `false` and leaves `small_min`, `small_max` and `big_ratio` as placeholders. Changing only `calibrated` to `true` still triggers `CONFIG`. Set the travel limits, zeros, gear ratio, feedback period and PID values for the machine before confirming calibration.

```yaml
modules:
  - module: FHU-RoboMaster/SynergeticGimbal
    id: gimbal
    args:
      - cmd: cmd
      - motor_pit: motor_pit
      - motor_small_yaw: motor_small_yaw
      - motor_big_yaw: motor_big_yaw
      - param:
          control:
            calibrated: false
            allow_continuous: false
            small_zero: 1.77865076f
            small_min: 0.0f
            small_max: 0.0f
            big_zero: 0.0f
            big_ratio: 0.0f
            big_period: 0.0f
            big_travel: 0.0f
            follow_sign: 1.0f
            deadband: 0.03f
            pit_zero: 4.23302031f
            pit_min: 3.847224f
            pit_max: 4.88879681f
            pit_sign: -1.0f
            yaw_rate: 1.0f
            pit_rate: 1.0f
            pid_yaw_angle: '{1.0f, 12.0f, 0.0f, 0.004f, 0.0f, 10.0f, true}'
            pid_yaw_omega: '{1.0f, 0.71f, 4.5f, 0.0f, 0.333f, 2.2f, false}'
            pid_pit_angle: '{1.0f, 8.0f, 0.0f, 0.0f, 0.0f, 10.0f, false}'
            pid_pit_omega: '{1.0f, 0.35f, 1.5f, 0.0f, 0.357f, 2.5f, false}'
            pid_big_follow: '{1.0f, 4.0f, 0.0f, 0.0f, 0.0f, 1.0f, false}'
            pid_big_omega: '{1.0f, 1.4f, 0.0f, 0.0f, 0.0f, 0.5f, false}'
          command_topic: "gimbal_cmd"
          head_euler_topic: "dmimu_euler"
          head_gyro_topic: "dmimu_gyro"
          big_euler_topic: "dmimu2_euler"
          big_gyro_topic: "dmimu2_gyro"
          yaw_topic: "yawmotor_angle"
          pitch_topic: "pitchmotor_angle"
          status_topic: "synergetic_status"
      - thread_name: "Synergetic"
      - task_stack_depth: 4096
      - thread_priority: LibXR::Thread::Priority::HIGH
```

本例的 `cmd` 来自 `QDU-Robomaster/CMD`，`motor_small_yaw` 来自 `FHU-RoboMaster/RMMotorAncient`，`motor_pit` 和 `motor_big_yaw` 来自两个 `FHU-RoboMaster/VanguardDMMotor` 实例。两路 `xiaoshuaijie/DMimu` 实例分别发布头部和平台数据。云台列在这些实例之后、订阅角度的底盘之前。

旧配置中的 `small_can` 和 `param.small_feedback_id` 移至小轴驱动的 `can_bus` 与 `param.feedback_id`。`thread_name`、`task_stack_depth` 和 `thread_priority` 在 `args` 中紧接 `param`，与它同级。

Here `cmd` comes from `QDU-Robomaster/CMD`, `motor_small_yaw` from `FHU-RoboMaster/RMMotorAncient`, and `motor_pit` and `motor_big_yaw` from two `FHU-RoboMaster/VanguardDMMotor` instances. Two `xiaoshuaijie/DMimu` instances publish head and platform data. List the gimbal after these instances and before the chassis that subscribes to its angles.

For older configurations, move `small_can` and `param.small_feedback_id` to the small yaw driver's `can_bus` and `param.feedback_id`. List `thread_name`, `task_stack_depth` and `thread_priority` directly after `param` at the same level in `args`.

## 5. 依赖与硬件 / Dependencies and Hardware

### 模块依赖 / Module Dependencies

- `QDU-Robomaster/CMD@same-or-dev` 提供手动命令、控制模式和遥控链路事件。
- `FHU-RoboMaster/Motor@same-or-dev` 提供三台电机的反馈、使能、放松和力矩控制接口，所用版本须包含 `Motor::Feedback::rx_us`。

LibXR 提供 PID、Topic、事件、线程和时基。示例使用 XRobot 1.0.1 和 C++20。

- `QDU-Robomaster/CMD@same-or-dev` provides manual commands, control mode and remote link events.
- `FHU-RoboMaster/Motor@same-or-dev` provides feedback, enable, release and torque interfaces for all three motors. The selected version must include `Motor::Feedback::rx_us`.

LibXR provides PID, Topics, events, threads and the timebase. The example uses XRobot 1.0.1 and C++20.

### 安装与标定 / Mounting and Calibration

硬件包括一台小轴 GM6020、两台 DM 电机和两颗独立 IMU。BSP 为电机驱动和 IMU 模块提供 CAN、串口等接口。示例中两台 DM 驱动的 `timeout_ms` 均为 50，电机侧通信保护需单独配置。

1. 一颗 IMU 安装在头部，另一颗安装在小轴与大轴之间的平台上。固定大轴、单独转动小轴时，头部航向应变化，平台航向应保持不变。
2. 在 `RELAX` 下确认三台驱动收到有效反馈，用 `raw_small`、`raw_big`、`raw_pit` 测量零位。小轴限位填相对中位的偏角，俯仰限位填编码器绝对角。
3. 大轴转过已知角度时，以电机转角绝对值除以关节转角绝对值得到 `big_ratio`。反馈已是关节角时填 1。若反馈会回绕，控制器先累加相邻读数的最短角差，再按传动比换算关节角。上电时电机位置与 `big_zero` 的距离须小于半个 `big_period`。
4. 有限行程的大轴按机械余量设置 `big_travel`，保留 `allow_continuous: false`。核对三轴正方向、量程与限位后再确认 `calibrated`。

The hardware consists of a GM6020 for small yaw, two DM motors and two independent IMUs. The BSP provides CAN and serial interfaces to the motor and IMU drivers. Both DM drivers in the example set `timeout_ms` to 50. Configure the motor-side communication protection separately.

1. Mount one IMU on the head and the other on the platform between the two yaw axes. Hold the platform still and turn the small yaw axis. Only the head IMU should register a heading change.
2. In `RELAX`, confirm valid feedback from all three drivers and measure the zeros using `raw_small`, `raw_big` and `raw_pit`. Use offsets from center for small yaw limits and absolute encoder angles for pitch limits.
3. Divide the magnitude of motor travel by the known joint travel to obtain `big_ratio`. Use 1 if feedback already reports joint angle. For wrapping feedback, the controller unwraps successive readings using the shortest angular displacement and applies the gear ratio. Start within half the feedback period of `big_zero`.
4. For bounded platform travel, leave mechanical clearance in `big_travel` and keep `allow_continuous: false`. Verify directions, ranges and limits on all axes before setting `calibrated`.

### 主机测试 / Host Test

在模块目录用 Linux Bash 运行 [`tests/control_test.cpp`](tests/control_test.cpp)。下面的路径以模块位于 `Modules/FHU-RoboMaster/SynergeticGimbal` 为例。测试使用 LibXR PID，覆盖使能超时、重新使能、随动、限位、稳向和故障恢复。

Run [`tests/control_test.cpp`](tests/control_test.cpp) from the module directory in Bash on Linux. The paths below assume the module is under `Modules/FHU-RoboMaster/SynergeticGimbal`. The test uses LibXR PID and covers arming timeouts, rearming, tracking, travel limits, heading hold and fault recovery.

```bash
LIBXR=../../../Middlewares/Third_Party/LibXR
MODULES=../..
c++ -std=c++20 -pthread -DLIBXR_DEFAULT_SCALAR=double -DLIBXR_LOG_LEVEL=0 \
  -DXR_LOG_MESSAGE_MAX_LEN=256 -DLIBXR_SYSTEM_linux=True \
  -I"$LIBXR"/{system/linux,lib/Eigen,src} \
  -I"$LIBXR"/src/{core,system,utils,structure,middleware,driver,structure/queue} \
  -I"$LIBXR"/src/core/{assert,print,rw} \
  -I"$LIBXR"/src/middleware/{database,logger,message,ramfs,terminal} \
  -I"$MODULES"/{QDU-Robomaster/CMD,FHU-RoboMaster/Motor} tests/control_test.cpp -o /tmp/synergetic-test
/tmp/synergetic-test
```
