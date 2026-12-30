#pragma once

#include "SynergeticGimbalGuard.hpp"
#include "mutex.hpp"
#include "timebase.hpp"

namespace Synergetic
{
// Only thread-context publishers. No motor, event or Topic calls under this lock.
class Inbox
{
 public:
  explicit Inbox(uint32_t timeout) : timeout_(timeout) {}

  void Receive(AutoFrame f, uint64_t now)
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    const auto& old = data_.frame;
    if (session_ && f.source_epoch != epoch_) return Reject(Reason::EPOCH);
    if (!f.valid || !Fresh(now, f.rx_us, timeout_)) return Reject(Reason::INVALID);
    if (old.valid &&
        (!Forward(f.seq, old.seq) ||
         ElapsedUs(f.rx_us, old.rx_us) > LibXR::Detail::TimebaseMaxValidUs() / 2))
      return Reject(Reason::SEQUENCE);
    if (!Guard::FiniteTarget(f))
    {
      data_.malformed = true;
      return Reject(Reason::INVALID);
    }
    if (old.valid && !Fresh(now, old.rx_us, timeout_))
    {
      data_.gap = true;
      data_.admission = pending_ = Reason::STALE;
    }
    session_ = true;
    epoch_ = f.source_epoch;
    if (!f.has_target)
      f.yaw = f.pit = f.yaw_dot = f.pit_dot = f.yaw_ddot = f.pit_ddot = 0;
    data_.frame = f;
    received_ = now;
    ++version_;
  }

  void ResetSession(uint32_t epoch)
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    if (session_ && epoch_ == epoch) return;
    data_.gap |= data_.frame.valid;
    data_.frame = {};
    session_ = true;
    epoch_ = epoch;
    data_.admission = pending_ = Reason::NO_FRAME;
  }

  void Reconnect()
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    ClearEdges();
    data_.rc = {};
    top_seen_ = false;
    left_ = right_ = 0;
  }

  // Record proof at the switch event, before FeedRC and the complete snapshot.
  void Edge(bool left, uint8_t position, uint64_t now)
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    (left ? left_ : right_) = position;
    pending_ = Admission(now);
    pending_version_ = version_;
    event_rx_ = received_;
  }

  void Remote(const RemoteFrame& rc, uint64_t now)
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    const auto prev = data_.rc;
    if (!Fresh(now, rc.rx_us, Guard::COMMAND_MAX_AGE_US) || !rc.left || rc.left > 3 ||
        !rc.right || rc.right > 3 || (prev.rx_us && !Forward(rc.seq, prev.seq)))
      return;
    if (prev.rx_us && (rc.seq - prev.seq != 1 ||
                       !Fresh(rc.rx_us, prev.rx_us, Guard::COMMAND_MAX_AGE_US)))
    {
      ClearEdges();
      top_seen_ = false;
      data_.stop = true;
      data_.rc = rc;
      left_ = right_ = 0;
      return;
    }
    // A later neutral sample can complete takeover but cannot authorize an older
    // arm edge that arrived with the sticks displaced.
    if (!prev.centered || prev.motion) data_.left_edge = false;
    data_.rc = rc;
    data_.new_rc = true;
    const bool l = prev.rx_us && prev.left != rc.left;
    const bool r = prev.rx_us && prev.right != rc.right;
    if (l && rc.left == 1)
    {
      top_seen_ = left_ == 1 && rc.right == 1 && prev.right == 1;
      data_.top_seq = rc.seq;
    }
    if (rc.right != 1) top_seen_ = false;
    if (l || r)
    {
      if (l)
      {
        data_.left_edge = left_ == rc.left;
        data_.from_top = top_seen_ && prev.left == 1 && prev.right == 1;
      }
      if (r)
      {
        data_.right_edge = right_ == rc.right && ((prev.right == 1) != (rc.right == 1));
        data_.right_was_top = prev.right == 1;
      }
      if (l || data_.right_edge)
      {
        data_.admission = pending_;
        data_.request_version = pending_version_;
        if (pending_ == Reason::NONE &&
            (event_rx_ == rc.rx_us || !Fresh(rc.rx_us, event_rx_, timeout_)))
          data_.admission = Reason::ORDER;
      }
    }
    left_ = right_ = 0;
  }

  OperatorInput Take(bool stop)
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    auto result = data_;
    result.local = true;
    result.stop |= stop;
    data_.stop = false;
    data_.gap = data_.malformed = false;
    // Only a complete manual TOP -> MID can survive a pending stop for one tick.
    if (!stop || !data_.left_edge || !data_.from_top || data_.rc.left != 3 ||
        data_.rc.right != 1)
      ClearEdges();
    return result;
  }

 private:
  static bool Forward(uint32_t next, uint32_t prev)
  {
    return next != prev && next - prev < 0x80000000u;
  }
  void Reject(Reason reason) { data_.rejected = reason; }
  Reason Admission(uint64_t now) const
  {
    if (!data_.frame.valid) return Reason::NO_FRAME;
    if (received_ == now || now == data_.frame.rx_us) return Reason::ORDER;
    return Fresh(now, data_.frame.rx_us, timeout_) ? Reason::NONE : Reason::STALE;
  }
  void ClearEdges()
  {
    data_.left_edge = data_.right_edge = data_.new_rc = false;
    data_.from_top = data_.right_was_top = false;
  }
  LibXR::Mutex mutex_;
  const uint32_t timeout_;
  OperatorInput data_{};
  Reason pending_ = Reason::NO_FRAME;
  uint32_t version_{}, pending_version_{}, epoch_{};
  uint64_t received_{}, event_rx_{};
  uint8_t left_{}, right_{};
  bool session_{}, top_seen_{};
};
}  // namespace Synergetic
