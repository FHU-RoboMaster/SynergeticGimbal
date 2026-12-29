#include <cassert>
#include <cstdio>
#include <cstdlib>

#include "thread.hpp"

// 手动推进控制周期，使用真实的 LibXR Topic、Event 和 CMD。
// Drive the control thread one tick at a time with real Topics, events and CMD.
class SynergeticGimbal;
template <>
void LibXR::Thread::Create<SynergeticGimbal*>(SynergeticGimbal*,
                                              void (*)(SynergeticGimbal*), const char*,
                                              size_t, Priority)
{
}

#include "fixture.hpp"

using namespace Synergetic;
using Signal = SynergeticGimbal::Signal;
static uint64_t now_us = 200000;

uint32_t LibXR::Thread::GetTime() { return now_us / 1000; }
void LibXR::Thread::Sleep(uint32_t) { std::abort(); }
void LibXR::Thread::SleepUntil(MillisecondTimestamp&, uint32_t) { std::abort(); }
LibXR::MicrosecondTimestamp LibXR::Timebase::GetMicroseconds() { return now_us; }
LibXR::MillisecondTimestamp LibXR::Timebase::GetMilliseconds()
{
  return static_cast<uint32_t>(now_us / 1000);
}
extern "C" void libxr_fatal_error(const char*, uint32_t, bool) { std::abort(); }

// 模拟电机调用期间的异步事件。 / Inject an event during a motor command.
struct TestMotor : Motor
{
  Feedback feedback{};
  LibXR::Event* stop = nullptr;
  int commands = 0;
  int enables = 0;
  bool relaxed = true;

  void Interrupt()
  {
    if (stop)
    {
      stop->Active(static_cast<uint32_t>(Mode::RELAX));
      stop = nullptr;
    }
  }

  void Enable() override
  {
    ++enables;
    relaxed = false;
    Interrupt();
  }
  void Disable() override { Relax(); }
  void Relax() override { relaxed = true; }
  LibXR::ErrorCode Update() override { return LibXR::ErrorCode::OK; }
  const Feedback& GetFeedback() override { return feedback; }
  void Control(const MotorCmd& cmd) override
  {
    if (cmd.torque != 0) ++commands;
    relaxed = false;
    Interrupt();
  }
  void ClearError() override {}
  void SaveZeroPoint() override {}
};

int main()
{
  CMD cmd;
  CMD::Data rc{};
  rc.chassis_online = rc.gimbal_online = true;
  rc.gimbal.yaw = rc.gimbal.pit = 1;
  using Euler = LibXR::EulerAngle<float>;
  using Gyro = Eigen::Matrix<float, 3, 1>;
  auto head = LibXR::Topic::CreateTopic<Euler>("dmimu_euler");
  auto gyro = LibXR::Topic::CreateTopic<Gyro>("dmimu_gyro");
  auto base = LibXR::Topic::CreateTopic<Euler>("dmimu2_euler");
  auto rate = LibXR::Topic::CreateTopic<Gyro>("dmimu2_gyro");
  TestMotor pit, small, big;
  pit.feedback.state = small.feedback.state = big.feedback.state = 1;
  small.feedback.abs_angle = 0.1f;
  SynergeticGimbal gimbal(cmd, pit, small, big, {.control = Calibration()});
  auto& events = gimbal.GetEvent();
  int ready_count = 0;
  auto on_ready = LibXR::Callback<uint32_t>::Create(
      [](bool, int* count, uint32_t) { ++*count; }, &ready_count);
  events.Register(static_cast<uint32_t>(Signal::FOLLOW_READY), on_ready);
  LibXR::Topic::ASyncSubscriber<Output> status("synergetic_status");
  LibXR::Topic::ASyncSubscriber<float> yaw("yawmotor_angle");
  yaw.StartWaiting();
  auto request = [&](Mode mode) { events.Active(static_cast<uint32_t>(mode)); };
  auto tick = [&]()
  {
    now_us += 1000;
    cmd.FeedRC(CMD::RCInputSource::RC_INPUT_DR16, rc);
    Euler attitude{};
    Gyro omega = Gyro::Zero();
    head.Publish(attitude);
    base.Publish(attitude);
    gyro.Publish(omega);
    rate.Publish(omega);
    pit.feedback.rx_us = small.feedback.rx_us = big.feedback.rx_us = now_us;
    status.StartWaiting();
    gimbal.Control(gimbal.Update());
    assert(status.Available() && status.GetTimestamp() == now_us);
    return status.GetData();
  };
  auto stopped = [&](const Output& out)
  {
    assert(out.state == State::RELAX && out.fault == Fault::NONE);
    assert(out.yaw_torque == 0 && out.pit_torque == 0 && out.big_torque == 0);
    assert(pit.relaxed && small.relaxed && big.relaxed);
  };

  stopped(tick());
  for (TestMotor* axis : {&pit, &small, &big})
  {
    request(Mode::FOLLOW);
    assert(tick().state == State::ENABLING);
    pit.commands = small.commands = big.commands = 0;
    axis->stop = &events;
    stopped(tick());
    assert(pit.commands == 1 && small.commands == (axis != &pit) &&
           big.commands == (axis == &big));
    assert(ready_count == 0 && !yaw.Available());
    stopped(tick());
  }

  // 发布角度时触发放松，不得再发出就绪信号。
  // A stop from an angle subscriber must suppress the subsequent ready event.
  LibXR::Event* angle_trigger = &events;
  auto on_angle = LibXR::Topic::Callback::Create(
      [](bool, LibXR::Event** trigger, const float&)
      {
        if (*trigger) (*trigger)->Active(static_cast<uint32_t>(Mode::RELAX));
      },
      &angle_trigger);
  LibXR::Topic::CreateTopic<float>("pitchmotor_angle").RegisterCallback(on_angle);
  request(Mode::FOLLOW);
  assert(tick().state == State::ENABLING);
  stopped(tick());
  angle_trigger = nullptr;
  assert(ready_count == 0 && yaw.Available());
  yaw.GetData();
  yaw.StartWaiting();
  stopped(tick());

  // 使能期间停机，后一台电机不能再收到使能请求。
  // A stop during arming must block the remaining enable request.
  pit.feedback.state = big.feedback.state = 0;
  pit.stop = &events;
  request(Mode::FOLLOW);
  stopped(tick());
  assert(pit.enables == 1 && big.enables == 0);
  pit.feedback.state = big.feedback.state = 1;

  // 同一拍内的后续模式不能覆盖放松请求。
  // A later mode request must not consume a pending stop.
  request(Mode::RELAX);
  request(Mode::FOLLOW);
  stopped(tick());
  assert(tick().state == State::ENABLING);
  assert(tick().state == State::ACTIVE);
  assert(yaw.Available() && ready_count == 1);
  assert(tick().state == State::ACTIVE && ready_count == 1);
  rc.chassis_online = rc.gimbal_online = false;
  stopped(tick());
  rc.chassis_online = rc.gimbal_online = true;
  stopped(tick());
  stopped(tick());
  std::puts("SynergeticGimbal: motor interleaving, arming, events and link loss passed");
}
