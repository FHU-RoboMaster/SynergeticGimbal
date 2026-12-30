# SynergeticGimbal

单板双偏航与俯仰随动控制 / Single-board dual-yaw and pitch controller

## 1. 模块作用 / Purpose

SynergeticGimbal 在同一块控制板上控制小偏航轴（小轴）、大偏航轴（大轴）和俯仰轴。构造时，模块订阅云台命令、头部 IMU 和平台 IMU 的五个 Topic，创建三个输出 Topic，并启动控制线程（默认名 `Synergetic`）。

控制线程独占三台电机。[SynergeticGimbal.hpp](SynergeticGimbal.hpp) 中的 `ThreadFunc()` 每 1 ms 调用一次 `Update()` 和 `Control()`，依次采集命令与反馈、计算三轴力矩并下发电机指令。`Synergetic::Controller::Step()` 使用实测采样间隔，`Solve()` 将间隔换算为秒供 PID 使用。

接入时只需包含 `SynergeticGimbal.hpp`。[运动学](SynergeticGimbalKinematics.hpp)负责大轴圈数跟踪、三轴绝对限位换算和头部目标更新。[保护逻辑](SynergeticGimbalGuard.hpp)检查标定参数、反馈时效、行程和力矩输出。控制器在 `Step()` 中锁存首个故障。

小轴和俯仰轴以头部 IMU 的欧拉角和角速度闭环，保持头部朝向。小轴角速度反馈为 `gyro_z / max(cos(pitch), 0.2)`，俯仰角速度反馈为 `gyro_y`。大轴随动外环根据小轴偏离中位的角度给出平台目标角速度，内环以平台 IMU 的 Z 轴角速度为反馈。小轴偏角进入死区后，随动外环复位，内环继续以零角速度为目标。

模块每周期发布三轴状态，仅在闭环时向底盘发布大轴关节角和固定为零的平台俯仰角（见第 4 节）。

SynergeticGimbal controls small yaw, large yaw (the platform) and pitch on one board. The constructor subscribes to five Topics for gimbal commands and the two IMUs, creates three output Topics and starts a control thread named `Synergetic` by default.

The thread owns all three motors. In [SynergeticGimbal.hpp](SynergeticGimbal.hpp), `ThreadFunc()` calls `Update()` and `Control()` every 1 ms to sample inputs, compute torque requests and command the motors. `Synergetic::Controller::Step()` uses the measured sample interval, which `Solve()` converts to seconds for the PID loops.

Include only `SynergeticGimbal.hpp` to use the module. [Kinematics](SynergeticGimbalKinematics.hpp) tracks platform turns, converts absolute stops on all three axes and updates head targets. The [guard](SynergeticGimbalGuard.hpp) checks calibration, feedback age, travel and torque outputs. The controller latches the first fault in `Step()`.

Small yaw and pitch use the head IMU angles and rates to stabilize the head. Rate feedback is `gyro_z / max(cos(pitch), 0.2)` for small yaw and `gyro_y` for pitch. The platform follow loop converts the small yaw offset from center into a rate target. The inner loop uses the platform IMU Z-axis rate as feedback. Inside the deadband, the follow loop resets and the inner loop continues to target zero rate.

The module publishes status every cycle. It publishes the platform joint angle and a fixed platform pitch of zero to the chassis only during active control (see section 4).

## 2. 模式与目标解析 / Modes and Target Resolution

`GetEvent()` 返回 `LibXR::Event&`。激活 `SynergeticGimbal::Mode` 对应的事件 ID 提交模式请求，控制线程处理请求。上电默认为 `RELAX`。`CMD::CMD_EVENT_START_CTRL` 和 `CMD::CMD_EVENT_LOST_CTRL` 都请求放松，重新上线后需再次请求运行。

- `RELAX` 放松三轴，退出闭环时复位 PID，清除锁存的故障码并保留大轴位置跟踪状态。
- `FOLLOW` 由小轴稳向、大轴随动，俯仰轴独立控制。
- `CONTINUOUS` 沿用 `FOLLOW` 的控制算法，要求 `allow_continuous = true` 且 `big_unlimited = true`。V2 哨兵不绑定此模式。

运行要求 CMD 在线且处于 `CMD::Mode::CMD_OP_CTRL`。控制器将 `gimbal_cmd` 的 `yaw`、`pit` 限制在 `[-1, 1]`，分别乘以 `yaw_rate`、`pit_rate`，再按实测时间积分为目标角。偏航跨越 ±π 时取最短角差，俯仰按 `pit_sign` 换算编码器与 IMU 的方向。下一周期从限幅后的目标继续积分。小轴或俯仰到达软限位时，若力矩指向限位外，该轴力矩请求和两级 PID 积分清零。

大轴有行程限制时，在每侧保护边界内预留 0.05 rad，最多占该侧行程的四分之一。向外的目标角速度上限为距软限位的剩余弧度乘以 4 s⁻¹。到达软限位时禁止向外驱动，仍允许制动和反向跟随，底盘保持就绪。反打摇杆时小轴先回中，偏角越过另一侧死区后大轴反向跟随。若惯性或外力使大轴到达原保护边界，仍锁存 `TRAVEL`。

从放松状态请求运行时，配置与输入检查通过后进入 `ENABLING`。小轴保持放松，两台 DM 电机失能时接收使能指令，已使能时接收零力矩。三轴都须在本轮使能开始后收到 `state = 1` 的新反馈帧，控制器才进入 `ACTIVE`，以当前头部姿态初始化目标。等待达到 100 ms 时，即使同一周期收到就绪反馈，也会锁存 `ENABLE_TIMEOUT`。


`GetEvent()` returns a `LibXR::Event&`. Activating a `SynergeticGimbal::Mode` event ID submits a request to the control thread. The gimbal starts in `RELAX`. Both `CMD::CMD_EVENT_START_CTRL` and `CMD::CMD_EVENT_LOST_CTRL` request `RELAX`. A new run request is required after reconnection.

- `RELAX` releases all motors, resets the PIDs on leaving active control, clears the latched fault code and preserves platform position tracking.
- `FOLLOW` stabilizes head yaw, drives the platform to center the small yaw axis and controls pitch independently.
- `CONTINUOUS` uses the same control law as `FOLLOW` and requires `allow_continuous = true` and `big_unlimited = true`. The V2 sentry leaves this mode unbound.

Control requires CMD to be online in `CMD::Mode::CMD_OP_CTRL`. The controller clamps `yaw` and `pit` from `gimbal_cmd` to `[-1, 1]`, scales them by `yaw_rate` and `pit_rate` and integrates over the measured interval. Yaw takes the shortest path across ±π. Pitch uses `pit_sign` to relate encoder and IMU directions. Each cycle starts from the previous limited targets. At a small yaw or pitch limit, the controller blocks outward torque and clears both PID integrators on that axis.

For bounded platform travel, each soft stop sits 0.05 rad inside its hard boundary, capped at one quarter of the travel on that side. The outward rate target is limited to the remaining distance in radians times 4 s⁻¹. At the soft stop, braking and inward torque remain available and the chassis stays ready. Reversing the stick moves small yaw first. The platform follows once small yaw crosses the opposite edge of the deadband. Reaching the hard boundary still latches `TRAVEL`.

A run request from `RELAX` enters `ENABLING` once configuration and input checks pass. Small yaw stays relaxed. Each DM motor receives an enable command if disabled or zero torque if enabled. All three motors must report `state = 1` in new frames received after arming began. The controller then enters `ACTIVE` and initializes the targets from the measured head attitude. At 100 ms, `ENABLE_TIMEOUT` takes priority over feedback arriving in the same cycle.


### V2 哨兵 / Sentry

标准 DR16 没有快照发布接口。使用该版本时省略 DR16 的第四个参数，将云台的 `snapshot_topic` 设为 `nullptr`，使用手动事件控制。以下配置需要支持快照的 DR16 扩展或等效的 `Synergetic::RemoteFrame` 发布者。

Stock DR16 has no snapshot publisher. Omit its fourth argument and leave the gimbal's `snapshot_topic` at `nullptr` for manual events. The following setup requires a snapshot-capable DR16 extension or an equivalent `Synergetic::RemoteFrame` publisher.

将 DR16 第四个构造参数和云台的 `snapshot_topic` 都设为 `"dr16_snapshot"`。默认空指针保留旧的手动事件路径。哨兵固定使用 `CMD_OP_CTRL`，用每次 FeedRC 的同帧副本读取杆量，仍检查 CMD 在线、模式与命令时效。首次快照只建立档位。使能和断联接管要求四通道均在 1024 ± 10，且没有 WASD 或鼠标 X/Y 运动。右 BOT 与 MID 同义，两者间切换不会重新授权。

Set the fourth DR16 constructor argument and the gimbal's `snapshot_topic` to `"dr16_snapshot"`. A null pointer keeps the legacy manual event path. Keep CMD in OP. The sentry reads a copy of the same stick payload passed to FeedRC and checks CMD link, mode and freshness. The first snapshot establishes switch positions. Arming and takeover require all four channels within 1024 ± 10 and no WASD or mouse X/Y movement. Right BOT and MID are equivalent. Switching between them grants no new authorization.

| 左 / Left | 右 TOP / Manual | 右 MID 或 BOT / Auto request | 底盘 / Chassis |
|---|---|---|---|
| TOP | RELAX | RELAX | RELAX |
| MID | 手动 / Manual | 跟踪或手动回退 / Track or manual fallback | 已有许可才跟随 / Existing permit only |
| BOT | 手动 / Manual | 跟踪或巡逻 / Track or patrol | RELAX |

- 左 TOP/MID/BOT 对应 `Mode::RELAX/FOLLOW/AUTOPATROL`。右 TOP/MID/BOT 对应 `Source::MANUAL/AUTO_MID/AUTO_BOT`。只有 `Signal::CHASSIS_FOLLOW` 允许底盘运行，`CHASSIS_RELAX` 撤销，`LOCAL_ACTIVE` 仅表示云台闭环。旧 `FOLLOW_READY` 和 `CONTINUOUS_READY` 仅用于旧接口。
- Left TOP/MID/BOT map to RELAX/FOLLOW/AUTOPATROL. Right TOP/MID/BOT map to MANUAL/AUTO_MID/AUTO_BOT. Only CHASSIS_FOLLOW authorizes movement. CHASSIS_RELAX revokes it. LOCAL_ACTIVE indicates closed-loop gimbal operation. Legacy READY events remain available on the old path.
- 自动帧须先于请求到达。无首帧或同微秒拒绝，晚到不补执行。已接受自动来源后超时锁存 `LINK_HOLD`，按进入时三轴惯性角保持。恢复发包后仍需右 TOP 并回中。接管后，左 BOT 下重新拨右 TOP → MID 可恢复自动。恢复底盘则保持右 TOP，另拨左 TOP → MID，先放松再使能。遥控断联直接放松。
- A valid sample must precede the switch request. Missing, simultaneous or late first frames cannot activate it. A stream timeout latches LINK_HOLD at the three measured inertial angles. Restoring packets alone cannot release it. Select right TOP and center the sticks. To return to automatic control with left BOT, move right TOP → MID after fresh data arrives. For chassis follow, keep right TOP and move left TOP → MID to release and rearm. RC loss releases all axes.

### 帧、参数与诊断 / Frames, parameters and diagnostics

`auto_enabled` 默认关闭。开启时云台先创建 `auto_topic`（默认 `synergetic_auto_cmd`），仅线程上下文发布 `Synergetic::AutoFrame`。`rx_us` 为首次接收时本地微秒时间，非零且帧龄 ≤ `auto_timeout_us`。同一 `source_epoch` 的 `seq` 按 uint32 半区间向前推进。新会话先调用 `ResetAutoSession(new_epoch)`。只有 `valid && !has_target` 明确表示无目标。跟踪载荷为头部 IMU 惯性系 yaw/pit、速度和加速度，单位 rad、rad/s、rad/s²。`FeedAI` 不提供此输入。

Automatic motion defaults off. When enabled, the gimbal creates `synergetic_auto_cmd` before registering its callback. Publish `Synergetic::AutoFrame` from a thread. Set `rx_us` once at local reception. A nonzero timestamp remains valid through `auto_timeout_us` inclusive. Sequence numbers advance within the unsigned 32-bit half range. Call `ResetAutoSession(new_epoch)` explicitly before changing sessions. Only `valid && !has_target` reports no target. Tracking uses head IMU inertial yaw/pitch angles, rates and accelerations in rad, rad/s and rad/s². FeedAI cannot supply these frames.

| 参数 / Parameter | 约束 / Constraints |
|---|---|
| `auto_timeout_us` | 正值，实测后设置 / Positive, measure packet timing first |
| `pid_big_hold` | 独立惯性角环，禁用 cycle，不超过随动环限速 / Separate inertial loop, cycle off, capped by follow speed |
| `j_yaw, j_pit` | kg·m²，非负，默认零 / Nonnegative inertia, zero by default |
| `patrol_yaw_rate` | rad/s，正值，受手动和外环上限约束 / Positive, within manual and angle-loop limits |
| `patrol_range, patrol_omega` | rad、rad/s，乘积不超过 pit_rate。按两侧余量缩幅 / Symmetric excursion limited by travel and pitch rate |
| `pit_max_torque, big_max_torque` | N·m，匹配驱动 t_max，与速度环取较小值 / Match driver t_max, use lower of driver and rate-loop limits |

有界大轴按展开关节角在软边界内折返。无限位大轴还需 `allow_continuous` 才能连续扫描。速度和惯量前馈只用于跟踪，进入 PID 合成限幅和抗饱和。`synergetic_status` 的 `requested/auto_requested` 为请求，`automatic/behavior/big_hold/hold_stable` 为实际来源与行为，`auto_seen/auto_fresh/epoch/auto_seq/auto_age_us/request_version` 描述输入，`reason/rejected/waiting_center` 记录接管或拒绝，`chassis_allowed/chassis_follow` 描述许可与通知。`fault` 仅记录锁存故障。更改后的 Output 需要订阅端重新编译。

Bounded patrol reverses using unwrapped joint position inside the soft limits. Unlimited travel also requires `allow_continuous` for continuous scanning. Only tracking supplies velocity and inertia feed-forward to the PID's saturation and anti-windup logic. Rebuild Output subscribers. Status separates requested mode, actual source and behavior, hold stability, sample age and sequence, rejection and takeover, chassis permission and notification, and latched faults. Chassis notification does not measure wheel speed.

## 3. 构造接口 / Constructor

```cpp
SynergeticGimbal(CMD& cmd,
                 Motor& motor_pit,
                 Motor& motor_small_yaw,
                 Motor& motor_big_yaw,
                 const Param& param = {},
                 const char* thread_name = "Synergetic",
                 uint32_t task_stack_depth = 4096,
                 LibXR::Thread::Priority thread_priority = LibXR::Thread::Priority::HIGH);
```

以下四个依赖均按引用传入，须先于云台构造，并在控制线程运行期间保持有效。

- `cmd` 提供在线状态、控制模式和遥控器上下线事件。手动命令通过 `param.command_topic` 订阅。
- `motor_pit` 为俯仰电机，读取 `Motor::Feedback::abs_angle`。
- `motor_small_yaw` 为小轴 GM6020，读取 `abs_angle`，正常反馈的 `state` 为 1。
- `motor_big_yaw` 为大轴电机，读取 `Motor::Feedback::position`，按反馈回绕周期和传动比换算为关节角。

`param` 的类型 `SynergeticGimbal::Param` 是 `SynergeticGimbalParam` 的别名。`param.control` 保存控制参数，另八个字段指定 Topic 名称（见第 4 节）。`thread_name`、`task_stack_depth` 和 `thread_priority` 是独立的构造参数，默认值分别为 `"Synergetic"`、4096 字节和 `LibXR::Thread::Priority::HIGH`。

`param.control` 的类型为 `SynergeticControlParam`。角度单位为 rad，角速度为 rad/s，力矩为 N·m。

- `calibrated` 表示已确认实机标定，默认 `false`。未确认时请求运行会触发 `CONFIG`。
- `allow_continuous` 允许大轴连续旋转，默认 `false`。机构与线束均须支持连续旋转。
- `small_zero` 为小轴对中时的编码器角，默认 0。`small_min`、`small_max` 为负向和正向软限位的编码器绝对角，默认均为 0。
- `deadband` 为随动死区半宽，默认 0.03，须非负。小轴两端减去 `small_zero` 后的最短角差须分别落在 `(-π, -deadband)` 和 `(deadband, π)`。
- `big_zero` 为大轴关节零位对应的电机位置，`big_ratio` 为电机转角与关节转角之比，默认均为 0。`big_ratio` 须大于 0。
- `big_period` 为电机位置反馈的回绕周期，默认 0。连续位置填 0，回绕位置填实测的正周期。
- `big_min`、`big_max` 为负向和正向保护边界的电机绝对位置。控制器减去 `big_zero`，按 `big_period` 取最短角差，再除以 `big_ratio`，两端必须一负一正。跨回绕点时按方向填写，原始读数可能出现 `big_min > big_max`。
- `big_limits_unwrapped` 默认为 `false`。若任一端距零位达到半个反馈周期，设为 `true` 并给两端都填写包含圈数的绝对电机位置。实时采样仍按原周期解回绕。
- `big_unlimited` 默认为 `false`。两端同时为 0 时拒绝运行。仅确认无限位后才设为 `true`，并将两端都设为 0。
- `follow_sign` 为大轴随动方向，取 +1 或 -1，默认 +1。
- `pit_zero`、`pit_min`、`pit_max` 为俯仰中位、下限和上限的编码器绝对角，默认均为 0。两端相对中位的最短角差须分别为负、正，跨度小于 π。
- `pit_sign` 表示俯仰编码器与 IMU 的方向关系，同向取 +1，反向取 -1，默认 -1。
- `yaw_rate`、`pit_rate` 为满杆偏航和俯仰角速度，默认均为 1。二者须为正，且分别不超过 `pid_big_follow.out_limit` 和 `pid_pit_angle.out_limit`。
- `pid_yaw_angle`、`pid_yaw_omega` 为小轴角度环与角速度环 PID。
- `pid_pit_angle`、`pid_pit_omega` 为俯仰角度环与角速度环 PID。
- `pid_big_follow`、`pid_big_omega` 为大轴随动环与角速度环 PID。

六组 PID 均为 `LibXR::PID<float>::Param`，按 `{k, p, i, d, i_limit, out_limit, cycle}` 填写，默认 `{1, 0, 0, 0, 0, 0, false}`。外环输出角速度，内环输出力矩。各数值须有限，`k` 和 `p` 须为正，`i`、`d` 和 `i_limit` 须非负，`out_limit` 须大于 `LibXR::PID_SIGMA`。大轴随动环和三个角速度环的 `cycle` 须为 `false`。偏航、俯仰角度环使用已限幅的角差，内部固定关闭 `cycle`，兼容旧配置中的 `true`。这样可避免偏航误差在半圈处再次回绕而反向。`pid_yaw_omega.out_limit` 上限为 2.223 N·m。

All four dependencies are passed by reference. Construct them before the gimbal and keep them alive for the lifetime of the control thread.

- `cmd` provides link status, control mode and link events. The gimbal subscribes to `param.command_topic` for manual input.
- `motor_pit` supplies the pitch angle through `Motor::Feedback::abs_angle`.
- `motor_small_yaw` is the GM6020 on the small yaw axis. It supplies `abs_angle` and reports `state` 1 when ready.
- `motor_big_yaw` supplies `Motor::Feedback::position`. The controller uses the feedback wrap period and gear ratio to obtain the platform joint angle.

`SynergeticGimbal::Param` is an alias of `SynergeticGimbalParam`. `param.control` holds the control settings. The other eight fields name the Topics in section 4. The separate constructor arguments `thread_name`, `task_stack_depth` and `thread_priority` default to `"Synergetic"`, 4096 bytes and `LibXR::Thread::Priority::HIGH`, respectively.

`param.control` has type `SynergeticControlParam`. Angles are in rad, rates in rad/s and torques in N·m.

- `calibrated` confirms calibration on the machine. It defaults to `false`, which triggers `CONFIG` on a run request.
- `allow_continuous` permits continuous platform rotation and defaults to `false`. Both the mechanism and wiring must support unrestricted rotation.
- `small_zero` is the encoder angle at center. `small_min` and `small_max` are absolute encoder readings at the negative and positive stops. All three default to 0.
- `deadband` is the nonnegative half-width of the follow deadband, default 0.03. The shortest offsets of the two stops from `small_zero` must lie in `(-π, -deadband)` and `(deadband, π)`, respectively.
- `big_zero` is the motor position at platform joint zero. `big_ratio` is motor travel divided by joint travel. Both default to 0. The ratio must be positive.
- `big_period` is the motor feedback wrap period. Use the default 0 for continuous position or the measured positive period for wrapping feedback.
- `big_min` and `big_max` are absolute motor readings at the negative and positive platform stops. The controller subtracts `big_zero`, takes the shortest displacement for wrapping feedback and divides by `big_ratio`. The resulting offsets must straddle zero. Across the seam the negative stop can have the larger raw reading.
- `big_limits_unwrapped` defaults to `false`. If either stop is at least half a feedback period from zero, set it to `true` and enter absolute motor positions including the turn count for both stops. Live position tracking still uses `big_period`.
- `big_unlimited` defaults to `false`, so two zero placeholders block operation. Only for unrestricted travel, set it to `true` and set both stops to zero.
- `follow_sign` sets the platform follow direction to +1 or -1 and defaults to +1.
- `pit_zero`, `pit_min` and `pit_max` are absolute pitch encoder angles at center and at the lower and upper stops. All default to 0. The shortest offsets from center must be negative and positive, respectively, and span less than π.
- `pit_sign` is +1 if the pitch encoder and IMU directions agree or -1 if they differ. It defaults to -1.
- `yaw_rate` and `pit_rate` are positive full-stick rates, each defaulting to 1. Their upper bounds are `pid_big_follow.out_limit` and `pid_pit_angle.out_limit`, respectively.
- `pid_yaw_angle` and `pid_yaw_omega` control small yaw angle and rate.
- `pid_pit_angle` and `pid_pit_omega` control pitch angle and rate.
- `pid_big_follow` and `pid_big_omega` control platform following and rate.

All six PIDs use `LibXR::PID<float>::Param` in the order `{k, p, i, d, i_limit, out_limit, cycle}`, defaulting to `{1, 0, 0, 0, 0, 0, false}`. The outer loops output rates and the inner loops output torques. All numbers must be finite. The controller requires positive `k` and `p`, nonnegative `i`, `d` and `i_limit`, and `out_limit` above `LibXR::PID_SIGMA`. Set `cycle` to `false` for the platform follow loop and all three rate loops. The yaw and pitch angle loops receive constrained errors and always disable `cycle` internally, even for legacy configurations that set it to `true`. This preserves the sign of a half-turn yaw error. The maximum `pid_yaw_omega.out_limit` is 2.223 N·m.

## 4. Topic

| Topic | 方向 | 类型 | 说明 |
| --- | --- | --- | --- |
| `param.command_topic`（默认 `gimbal_cmd`） | 订阅 | `CMD::GimbalCMD` | 手动杆量 `yaw`、`pit`，按 [-1, 1] 限幅 |
| `param.head_euler_topic`（默认 `dmimu_euler`） | 订阅 | `LibXR::EulerAngle<float>` | 头部偏航角和俯仰角 |
| `param.head_gyro_topic`（默认 `dmimu_gyro`） | 订阅 | `Eigen::Matrix<float, 3, 1>` | 头部 Z、Y 轴角速度 |
| `param.big_euler_topic`（默认 `dmimu2_euler`） | 订阅 | `LibXR::EulerAngle<float>` | 平台航向，用于检查数据有效性 |
| `param.big_gyro_topic`（默认 `dmimu2_gyro`） | 订阅 | `Eigen::Matrix<float, 3, 1>` | 平台 Z 轴角速度，作为大轴速度环反馈 |
| `param.yaw_topic`（默认 `yawmotor_angle`） | 发布 | `float` | 大轴相对安装座的关节角，折算到 `[-π, π]`，单位 rad |
| `param.pitch_topic`（默认 `pitchmotor_angle`） | 发布 | `float` | 大轴平台的固定俯仰角 0 |
| `param.status_topic`（默认 `synergetic_status`） | 发布 | `Synergetic::Output` | 每周期的关节读数、目标、力矩请求、状态与故障码 |

五个输入 Topic 须在云台构造前创建，名称须与 CMD 和两路 IMU 的发布配置一致。每路 Topic 串行发布，回调把数据和发布时间一起存入独立的 `LibXR::LatestSnapshot`，仅云台线程读取。两次读取间发布多帧时取最后一帧，无新帧时保留上次的值和时间戳。五路数据不保证同时采样。`yawmotor_angle` 和 `pitchmotor_angle` 仅在 `ACTIVE` 时发布。与 `Chassis<Omni>` 配合时，保持这两个默认名称，将底盘的 `gimbal_euler_topic_name` 设为平台姿态 Topic（默认 `dmimu2_euler`）。

`synergetic_status` 每周期发布。`pit` 是头部俯仰相对中位的机械偏角，`small` 是小轴偏角，`big` 是大轴单圈关节角。放松时仍可通过 `raw_small`、`raw_big`、`raw_pit` 读取驱动最近的反馈。下游模块使用缓存角度前应检查 `state` 和 Topic 时间戳。

`Synergetic::Output` 中的 `yaw_target`、`pit_target` 为头部惯性角目标，`big_rate_target` 为平台角速度目标。`yaw_torque`、`pit_torque`、`big_torque` 依次为小轴、俯仰和大轴力矩请求。

`Synergetic::Output::state` 取 `Synergetic::State` 的值。只有 `ACTIVE` 允许非零力矩请求。`RELAX`、`ENABLING` 和 `FAULT` 的三轴力矩请求均为零。`fault` 记录 `Synergetic::Fault` 故障码，无故障时为 `NONE`。

| Topic | Direction | Type | Meaning |
| --- | --- | --- | --- |
| `param.command_topic` (default `gimbal_cmd`) | Subscribe | `CMD::GimbalCMD` | Manual `yaw` and `pit` inputs clamped to [-1, 1] |
| `param.head_euler_topic` (default `dmimu_euler`) | Subscribe | `LibXR::EulerAngle<float>` | Head yaw and pitch |
| `param.head_gyro_topic` (default `dmimu_gyro`) | Subscribe | `Eigen::Matrix<float, 3, 1>` | Head Z- and Y-axis rates |
| `param.big_euler_topic` (default `dmimu2_euler`) | Subscribe | `LibXR::EulerAngle<float>` | Platform heading used for input validation |
| `param.big_gyro_topic` (default `dmimu2_gyro`) | Subscribe | `Eigen::Matrix<float, 3, 1>` | Platform Z-axis rate for the inner loop |
| `param.yaw_topic` (default `yawmotor_angle`) | Publish | `float` | Platform joint angle relative to its mount, wrapped to `[-π, π]` rad |
| `param.pitch_topic` (default `pitchmotor_angle`) | Publish | `float` | Fixed platform pitch of zero |
| `param.status_topic` (default `synergetic_status`) | Publish | `Synergetic::Output` | Joint readings, targets, torque requests, state and fault code for each tick |

Create all five input Topics before constructing the gimbal, using the names configured on CMD and both IMUs. Serialize publications per Topic. Each callback stores the payload and publication timestamp together in its own `LibXR::LatestSnapshot`. The gimbal thread is the sole reader. It takes the last complete publication on each input and retains the value and timestamp until another arrives. The five inputs can have different sample times. The gimbal publishes `yawmotor_angle` and `pitchmotor_angle` only in `ACTIVE`. With `Chassis<Omni>`, keep these default names and set the chassis parameter `gimbal_euler_topic_name` to the platform attitude Topic (`dmimu2_euler` by default).

The controller publishes `synergetic_status` every tick. Read `pit` for the head pitch offset from center, `small` for the small yaw offset and `big` for the wrapped platform joint angle. The latest driver readings in `raw_small`, `raw_big` and `raw_pit` remain available for calibration while relaxed. Consumers should check `state` and the Topic timestamp before using cached angles.

In `Synergetic::Output`, `yaw_target` and `pit_target` are the inertial angle targets for the head. `big_rate_target` is the platform rate target. `yaw_torque`, `pit_torque` and `big_torque` are the torque requests for small yaw, pitch and the platform, respectively.

`Synergetic::Output::state` holds a `Synergetic::State` value. Only `ACTIVE` permits nonzero torque requests. All three requests are zero in `RELAX`, `ENABLING` and `FAULT`. The `fault` field holds a `Synergetic::Fault` code and defaults to `NONE`.

| 故障码 / Fault | 触发条件 | Trigger |
| --- | --- | --- |
| `CONFIG` | 未确认标定，或第 3 节的参数检查未通过 | Calibration is unconfirmed or the settings fail the checks in section 3 |
| `CONTINUOUS_BLOCKED` | 请求连续旋转时，`allow_continuous` 或 `big_unlimited` 为假 | Continuous mode requested without permission or with bounded travel |
| `TIMING` | 采样间隔为 0 或超过 10 ms | Sample interval is zero or exceeds 10 ms |
| `COMMAND` | 手动控制不可用、杆量无效或命令超过 100 ms | Manual control unavailable, invalid stick input or command older than 100 ms |
| `IMU` | 任一 IMU 输入无效或超过 50 ms | Any IMU input is invalid or older than 50 ms |
| `MOTOR` | 驱动更新失败、反馈无效或超过 50 ms，或闭环中电机失能 | Driver update failed, feedback invalid or older than 50 ms, or a motor disabled during active control |
| `TEMPERATURE` | 温度无效、小轴超过 75 °C，或大轴、俯仰任一超过 90 °C | Invalid temperature, small yaw above 75 °C, or platform or pitch above 90 °C |
| `DATUM_LOST` | 无法确定大轴位置或回绕反馈丢圈 | Platform position unavailable or turn count lost |
| `TRAVEL` | 大轴到达任一保护边界，或小轴、俯仰越过软限位超过 0.05 rad | Platform reaches its configured travel threshold, or small yaw or pitch exceeds a soft limit by more than 0.05 rad |
| `ENABLE_TIMEOUT` | 等待使能达到 100 ms | Arming reaches the 100 ms deadline |
| `OUTPUT` | 运动学解算值、角速度目标或力矩请求为非有限值 | Non-finite kinematics, rate target or torque request |

输入时间戳为 0 时无效。帧龄、使能等待时间和相邻反馈间隔按 LibXR 时基计算，允许跨时钟回绕。回绕编码器只对新反馈累加角差，若相邻有效帧间隔超过 50 ms，即使新帧本身未超时，也会锁存丢圈状态。请确认在允许的最大帧间隔内，电机转角小于 `big_period` 的一半，否则仅凭位置无法确定圈数。

`Control()` 在每轴使能、下发力矩和发布就绪信号前复查放松请求与 CMD 在线状态。检测到停机后取消剩余下发，在本周期放松三轴并发布 `RELAX`。已发出的电机指令无法撤回。闭环中发生故障时，模块放松三轴并发出 `Signal::INACTIVE`。排除原因后先请求 `RELAX`，再请求运行。大轴回绕反馈丢圈后，`RELAX` 只能清除故障码，须在已知零位重启以恢复圈数。

A zero source timestamp is invalid. Frame age, arming time and feedback intervals use the configured LibXR clock range across wrap. For a wrapping encoder, only new frames advance the turn count. A gap over 50 ms between valid frames invalidates the count even when the latest frame is fresh. Motor displacement must remain below half of `big_period` between frames for position alone to determine the turn count.

`Control()` rechecks stop requests and the CMD link before each enable or torque command and before reporting readiness. A detected stop cancels the remaining commands, releases all axes and reports `RELAX` in the same tick. Commands already sent cannot be recalled. A fault during active control releases all three motors and emits `Signal::INACTIVE`. Correct the cause, request `RELAX` and then request a running mode. If wrapping feedback loses the platform turn count, `RELAX` clears only the fault code. Restart at a known zero position to restore tracking.

## 5. 配置示例 / Configuration Example

在尚无 `gimbal` 实例的工程中，`xrobot instance add FHU-RoboMaster/SynergeticGimbal --id gimbal` 可添加默认实例。下例节选自双偏航哨兵的 `User/sentry.yaml`，四个依赖填写为已有实例的 ID，六组 PID 使用单引号包裹的 C++ 初始化列表。

**此示例无法进入闭环。** `calibrated` 为 `false`，`small_min`、`small_max` 和 `big_ratio` 为占位值。仅将 `calibrated` 改为 `true` 后请求运行，仍会触发 `CONFIG`。须按实机填写行程、零位、传动比、反馈周期和 PID，再确认标定。

In a project without a `gimbal` instance, `xrobot instance add FHU-RoboMaster/SynergeticGimbal --id gimbal` adds a default instance. The following excerpt comes from the dual-yaw sentry configuration in `User/sentry.yaml`. Dependencies refer to earlier instance IDs. Each PID is a C++ initializer list enclosed in single quotes.

**This example cannot enter active control.** It sets `calibrated` to `false` and leaves `small_min`, `small_max` and `big_ratio` as placeholders. Changing only `calibrated` to `true` still triggers `CONFIG`. Set the travel limits, zeros, gear ratio, feedback period and PID values for the machine before confirming calibration.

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
            big_min: 0.0f
            big_max: 0.0f
            big_unlimited: false
            big_limits_unwrapped: false
            big_ratio: 0.0f
            big_period: 0.0f
            follow_sign: 1.0f
            deadband: 0.03f
            pit_zero: 4.23302031f
            pit_min: 3.847224f
            pit_max: 4.88879681f
            pit_sign: -1.0f
            yaw_rate: 1.0f
            pit_rate: 1.0f
            pid_yaw_angle: '{1.0f, 12.0f, 0.0f, 0.004f, 0.0f, 10.0f, false}'
            pid_yaw_omega: '{1.0f, 0.71f, 4.5f, 0.0f, 0.333f, 2.2f, false}'
            pid_pit_angle: '{1.0f, 8.0f, 0.0f, 0.0f, 0.0f, 10.0f, false}'
            pid_pit_omega: '{1.0f, 0.35f, 1.5f, 0.0f, 0.357f, 2.5f, false}'
            pid_big_follow: '{1.0f, 4.0f, 0.0f, 0.0f, 0.0f, 1.0f, false}'
            pid_big_omega: '{1.0f, 1.4f, 0.0f, 0.0f, 0.0f, 0.5f, false}'
            auto_enabled: false
            auto_timeout_us: 0
            j_yaw: 0.0f
            j_pit: 0.0f
            patrol_yaw_rate: 0.0f
            patrol_range: 0.0f
            patrol_omega: 0.0f
            pid_big_hold: '{}'
            pit_max_torque: 10.0f
            big_max_torque: 10.0f
          command_topic: "gimbal_cmd"
          head_euler_topic: "dmimu_euler"
          head_gyro_topic: "dmimu_gyro"
          big_euler_topic: "dmimu2_euler"
          big_gyro_topic: "dmimu2_gyro"
          yaw_topic: "yawmotor_angle"
          pitch_topic: "pitchmotor_angle"
          status_topic: "synergetic_status"
          snapshot_topic: nullptr
          auto_topic: "synergetic_auto_cmd"
      - thread_name: "Synergetic"
      - task_stack_depth: 4096
      - thread_priority: LibXR::Thread::Priority::HIGH
```

本例的 `cmd` 来自 `QDU-Robomaster/CMD`，`motor_small_yaw` 来自 `FHU-RoboMaster/RMMotor`，`motor_pit` 和 `motor_big_yaw` 来自两个 `FHU-RoboMaster/VanguardDMMotor` 实例。两路 `xiaoshuaijie/DMimu` 实例分别发布头部和平台数据。云台列在这些实例之后、订阅角度的底盘之前。

旧配置中的 `small_can` 和 `param.small_feedback_id` 移至小轴驱动的 `can_bus` 与 `param.feedback_id`。`thread_name`、`task_stack_depth` 和 `thread_priority` 在 `args` 中紧接 `param`，与它同级。

Here `cmd` comes from `QDU-Robomaster/CMD`, `motor_small_yaw` from `FHU-RoboMaster/RMMotor`, and `motor_pit` and `motor_big_yaw` from two `FHU-RoboMaster/VanguardDMMotor` instances. Two `xiaoshuaijie/DMimu` instances publish head and platform data. List the gimbal after these instances and before the chassis that subscribes to its angles.

For older configurations, move `small_can` and `param.small_feedback_id` to the small yaw driver's `can_bus` and `param.feedback_id`. List `thread_name`, `task_stack_depth` and `thread_priority` directly after `param` at the same level in `args`.

## 6. 依赖与硬件 / Dependencies and Hardware

- 若 DR16 扩展提供 `DR16Snapshot.hpp`，`Synergetic::RemoteFrame` 直接复用其类型。 / With the optional DR16 extension, `Synergetic::RemoteFrame` aliases its `DR16Snapshot` type.

- `QDU-Robomaster/CMD@same-or-dev` 提供手动命令、控制模式和遥控链路事件。
- `FHU-RoboMaster/Motor@same-or-dev` 提供三台电机的反馈、使能、放松和力矩控制接口，所用版本须包含 `Motor::Feedback::rx_us`。
- LibXR 提供 PID、Topic、事件、线程和时基。

俯仰和大轴驱动使用 DM 状态码，0 表示失能，1 表示使能，其他值表示故障。三台驱动均须使用 LibXR 微秒时基，将反馈帧的接收时间写入 `Motor::Feedback::rx_us`。读取缓存时保留原时间戳，避免将旧帧误判为使能后的新反馈。

硬件包括一台小轴 GM6020、两台 DM 电机和两颗独立 IMU。BSP 为电机驱动和 IMU 模块提供 CAN、串口等接口。示例中两台 DM 驱动的 `timeout_ms` 均为 50，电机侧通信保护需单独配置。

1. 一颗 IMU 安装在头部，另一颗安装在小轴与大轴之间的平台上。固定大轴、单独转动小轴时，头部航向应变化，平台航向应保持不变。
2. 在 `RELAX` 下确认三台驱动收到有效反馈，用 `raw_small`、`raw_big`、`raw_pit` 测量零位。三轴限位都填对应电机的绝对读数，按负向和正向区分两端。
3. 大轴转过已知角度时，以电机转角绝对值除以关节转角绝对值得到 `big_ratio`。反馈已是关节角时填 1。若反馈会回绕，控制器先累加相邻读数的最短角差，再按传动比换算关节角。使用回绕反馈时，上电位置与 `big_zero` 的距离须小于半个 `big_period`。
4. 有限行程的大轴预留机械余量后填写 `big_min`、`big_max`，保留 `allow_continuous: false`。核对三轴正方向、量程与限位后再确认 `calibrated`。

- `QDU-Robomaster/CMD@same-or-dev` provides manual commands, control mode and remote link events.
- `FHU-RoboMaster/Motor@same-or-dev` provides feedback, enable, release and torque interfaces for all three motors. The selected version must include `Motor::Feedback::rx_us`.
- LibXR provides PID, Topics, events, threads and the timebase.

The pitch and platform drivers use DM state codes. A value of 0 means disabled, 1 means enabled and other values indicate a fault. All three drivers must record frame reception time in `Motor::Feedback::rx_us` using the LibXR microsecond clock. Cached reads must retain the original timestamp so that old frames cannot satisfy the arming check.

The hardware consists of a GM6020 for small yaw, two DM motors and two independent IMUs. The BSP provides CAN and serial interfaces to the motor and IMU drivers. Both DM drivers in the example set `timeout_ms` to 50. Configure the motor-side communication protection separately.

1. Mount one IMU on the head and the other on the platform between the two yaw axes. Hold the platform still and turn the small yaw axis. Only the head IMU should register a heading change.
2. In `RELAX`, confirm valid feedback from all three drivers and measure the zeros using `raw_small`, `raw_big` and `raw_pit`. Use absolute readings at the negative and positive stops for all three axes.
3. Divide the magnitude of motor travel by the known joint travel to obtain `big_ratio`. Use 1 if feedback already reports joint angle. For wrapping feedback, the controller unwraps successive readings using the shortest angular displacement and applies the gear ratio. For wrapping feedback, start within half the feedback period of `big_zero`.
4. For bounded platform travel, leave mechanical clearance at `big_min` and `big_max` and keep `allow_continuous: false`. Verify directions, ranges and limits on all axes before setting `calibrated`.

<details>
<summary>主机测试 / Host Test</summary>

在 helm 工程根目录运行 `bash SysID/tests/run_synergetic_tests.sh`，执行控制算法、模拟电机下发和 CAN 反馈测试。下发测试使用真实的 LibXR Topic 和 Event，覆盖连续发布、时间戳保留、三轴下发中途停机、使能中断和遥控上下线。

From the helm project root, run `bash SysID/tests/run_synergetic_tests.sh` for controller, motor dispatch and CAN feedback tests. The dispatch test uses LibXR Topics and events to check consecutive publications, timestamp retention, stops during torque commands, arming and link changes.

在模块目录用 Linux Bash 运行 [`tests/control_test.cpp`](tests/control_test.cpp)。下面的路径以模块位于 `Modules/FHU-RoboMaster/SynergeticGimbal` 为例。测试使用 LibXR PID，覆盖时间戳边界、使能超时、重新使能、随动、半圈方向、自定义回绕周期、多圈行程保护、稳向和故障恢复。

Run [`tests/control_test.cpp`](tests/control_test.cpp) from the module directory in Bash on Linux. The paths below assume the module is under `Modules/FHU-RoboMaster/SynergeticGimbal`. The test uses LibXR PID and covers timestamp boundaries, arming timeouts, rearming, tracking, half-turn direction, custom encoder periods, multi-turn travel limits, heading hold and fault recovery.

```bash
LIBXR=../../../Middlewares/Third_Party/LibXR
MODULES=../..
c++ -std=c++20 -pthread -DLIBXR_DEFAULT_SCALAR=double -DLIBXR_LOG_LEVEL=0 \
  -DXR_LOG_MESSAGE_MAX_LEN=256 -DLIBXR_SYSTEM_linux=True \
  -I"$LIBXR"/{system/linux,lib/Eigen,src} \
  -I"$LIBXR"/src/{core,system,utils,structure,middleware,driver,structure/queue} \
  -I"$LIBXR"/src/core/{assert,print,rw} \
  -I"$LIBXR"/src/middleware/{database,logger,message,ramfs,terminal} \
  -I"$MODULES"/{QDU-Robomaster/CMD,QDU-Robomaster/DR16,FHU-RoboMaster/Motor} tests/control_test.cpp \
  -o /tmp/synergetic-test && /tmp/synergetic-test
```

</details>
