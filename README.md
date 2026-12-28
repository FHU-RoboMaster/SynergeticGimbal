# SynergeticGimbal

## 1. 模块作用 / Purpose

一个 1 kHz 线程独占大 YAW、小 YAW、Pitch。小轴用头部 IMU 稳定航向，大轴根据小轴实际机械偏角生成平台角速度目标，使用平台陀螺仪闭环。Pitch 独立控制。小轴和 Pitch 在机械坐标系限制目标，限幅后的目标写回积分起点。大轴在回中死区内保持零惯性角速度。角度单位为 rad，角速度为 rad/s，力矩为 N·m。

One 1 kHz task owns three motors. The head IMU closes the small yaw and pitch loops. The small encoder offset sets the platform rate, which the second IMU measures. Inside the center deadband the rate loop still brakes the platform. Limits constrain the integrated reference on each tick. The module accepts manual CMD input only.

## 2. 构造接口 / Constructor

```cpp
SynergeticGimbal(CMD& cmd, Motor& motor_pit, Motor& motor_small_yaw,
                 Motor& motor_big_yaw, LibXR::CAN& small_can, const Param& param = {});
```

- `cmd` 提供在线状态及 `CMD_OP_CTRL` 手动输入。The CMD instance owns link state and manual commands.
- `motor_pit` 和 `motor_big_yaw` 使用 DM 状态码，0 表示失能，1 表示可控。The pitch and platform drivers must report fresh feedback and support enable, relax and torque commands.
- `motor_small_yaw` 为 GM6020。`small_can` 和 `small_feedback_id` 与该电机的 CAN 总线和反馈 ID 必须一致。The observer timestamps standard eight-byte feedback frames on the same bus. Only the motor driver decodes them.
- `Param` 是 `SynergeticGimbalParam` 的别名，包含话题、任务参数与 `control`。Keep dependencies alive for the lifetime of the firmware. Each motor has a single control owner.

### 事件和故障 / Events and faults

| 输入 / Request | 行为 / Action | 就绪事件 / Ready edge |
| --- | --- | --- |
| `Mode::RELAX` | 三轴放松，清 PID 与可恢复故障 / Release and reset | `Signal::INACTIVE` on exit from active control |
| `Mode::FOLLOW` | 头部稳向，大轴随动 / Stabilize head and follow | `Signal::FOLLOW_READY` |
| `Mode::CONTINUOUS` | 同一控制律，要求允许大轴连续旋转 / Require unrestricted platform travel | `Signal::CONTINUOUS_READY` |

通过 `GetEvent()` 绑定输入和状态边沿。上电、遥控上线和掉线都先放松。只有两个 DM 和小轴均处于运行态才允许非零力矩。DM 使能等待上限为 100 ms。未标定、非手动、命令超时、任一 IMU 超时、反馈错误、温度过高或周期异常都会禁止输出。故障排除后先发 RELAX，再请求运行。运行中失效的输出会触发 INACTIVE。

Use `GetEvent()` for mode requests and readiness edges. Each link transition releases all motors. Feedback loss, invalid values, an invalid calibration, a disabled motor during tracking, or an overrun latch a stop. Clear the cause, request RELAX and select a running mode again. A lost turn count requires recovery at a known datum before restart.

## 3. Topic

| 参数及默认名 / Field and default | 方向 / Direction | 类型 / Type | 含义 / Meaning |
| --- | --- | --- | --- |
| `command_topic` → `gimbal_cmd` | Subscribe | `CMD::GimbalCMD` | 手动杆量 / Manual yaw and pitch sticks |
| `head_euler_topic` → `dmimu_euler` | Subscribe | `LibXR::EulerAngle<float>` | 头部姿态 / Head angles |
| `head_gyro_topic` → `dmimu_gyro` | Subscribe | `Eigen::Matrix<float,3,1>` | 头部 Y、Z 轴 / Head rates |
| `big_euler_topic` → `dmimu2_euler` | Subscribe | `LibXR::EulerAngle<float>` | 平台航向有效性 / Platform heading validity |
| `big_gyro_topic` → `dmimu2_gyro` | Subscribe | `Eigen::Matrix<float,3,1>` | 平台 Z 轴 / Platform yaw rate |
| `yaw_topic` → `yawmotor_angle` | Publish | `float` | 大轴相对安装座的机械角 / Platform joint angle |
| `pitch_topic` → `pitchmotor_angle` | Publish | `float` | 大轴平台固定俯仰为零 / Fixed platform pitch, zero |
| `status_topic` → `synergetic_status` | Publish | `Synergetic::Output` | 三轴读数、目标、输出、状态及故障 / Joint measurements, references, torque requests, state and fault |

先创建 CMD 和两路 IMU 的输入话题。平台角只在 ACTIVE 发布，真实 Pitch 相对角在 `status.pit`。停机时仍可用 `raw_small`、`raw_big`、`raw_pit` 观测驱动的最近读数。使用角度的下游任务应检查状态和时间戳。

Create all five input topics before this instance. Platform angle topics publish during ACTIVE only. Diagnostics publish on every tick. Use `status.pit` for actual head pitch travel. Check the state and timestamp before consuming cached measurements.

## 4. 配置示例 / Configuration Example

以下实例假定电机、命令源和两路 IMU 已创建。未标定占位值会禁止输出。This example assumes the named devices exist. It starts disarmed and requires measured geometry and tuning.

```yaml
modules:
  - module: xiaoshuaijie/SynergeticGimbal
    id: gimbal
    args:
      - cmd: cmd
      - motor_pit: motor_pit
      - motor_small_yaw: motor_small_yaw
      - motor_big_yaw: motor_big_yaw
      - small_can: can1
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
          small_feedback_id: 0x205
          command_topic: "gimbal_cmd"
          head_euler_topic: "dmimu_euler"
          head_gyro_topic: "dmimu_gyro"
          big_euler_topic: "dmimu2_euler"
          big_gyro_topic: "dmimu2_gyro"
          yaw_topic: "yawmotor_angle"
          pitch_topic: "pitchmotor_angle"
          status_topic: "synergetic_status"
          task_stack_depth: 4096
          thread_priority: LibXR::Thread::Priority::HIGH
```

- `small_zero` 为小轴对中时的编码器角，`small_min/max` 为相对该中心的有符号行程，需在 ±π 内并包住死区。Use signed small joint limits around the encoder datum.
- `big_zero` 和 `big_period` 使用驱动反馈侧单位，`big_ratio` 为电机转角除以关节转角。仅连续位置反馈使用周期 0。If feedback wraps, set its measured period. Start within half that period of the datum. Unwrap before dividing by the ratio. A feedback gap can lose an entire turn.
- `big_travel` 为对称单侧行程，0 仅用于能连续转动的机构。连续模式还要求 `allow_continuous`。For finite travel, choose a positive stop threshold with mechanical margin and keep continuous mode off.
- `pit_min/max/zero` 使用编码器绝对角，中心两侧按最短角差计算，跨度小于 π。`pit_sign` 表示俯仰电机与 IMU 的方向关系。Align signs before enabling the loops. The pitch range must straddle its datum.
- 六个 PID 按 LibXR 的 `{k,p,i,d,i_limit,out_limit,cycle}` 顺序填写。角度环限速，速度环限力矩。确认正方向、量程和限位后才设置 `calibrated`。Each PID requires a positive output limit. The GM6020 driver accepts at most 2.223 N·m equivalent. Set manual rates within the corresponding rate limits.

## 5. 依赖与硬件 / Dependencies and Hardware

- XRobot 1.0.1, LibXR C++20, `QDU-Robomaster/CMD@same-or-dev`, `QDU-Robomaster/Motor@same-or-dev`.
- 头部与大轴平台各一颗独立 IMU。小轴单独转动时平台读数应不变。Mount one IMU on the head and the other on the yaw-only platform. Configure both in their physical frames.
- 命令时限 100 ms，两路 IMU 四个话题与小轴 CAN 时限 50 ms，DM 超时由驱动配置。GM 温度超过 75 °C 或 DM 超过 90 °C 时放松。Set both DM driver timeouts to 50 ms. Configure motor-side communication protection independently.

主机测试使用实际 LibXR PID。在模块目录运行以下命令，`LIBXR` 指向 LibXR 根目录。Run the host regression with `LIBXR` pointing to the library checkout.

```sh
c++ -std=c++20 -DLIBXR_DEFAULT_SCALAR=double -I"$LIBXR/src/core" -I"$LIBXR/src/utils" tests/control_test.cpp -o /tmp/synergetic-test
/tmp/synergetic-test
```
