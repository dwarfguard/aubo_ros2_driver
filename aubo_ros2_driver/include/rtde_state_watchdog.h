#ifndef RTDE_STATE_WATCHDOG_H
#define RTDE_STATE_WATCHDOG_H

#include <atomic>
#include <chrono>
#include <cstdint>
#include <limits>

namespace aubo_driver {

// Tracks the age of the last source RTDE packet. ros2_control may call read()
// repeatedly between packets, so refreshing this watchdog anywhere except the
// RTDE callback would allow cached state to masquerade as live feedback.
  class RtdeStateWatchdog
  {
public:
    using Clock = std::chrono::steady_clock;

    explicit RtdeStateWatchdog(Clock::duration max_age)
    : max_age_(max_age) {
    }

    void setMaxAge(Clock::duration max_age) {max_age_ = max_age;}

    void markSample() {markSample(Clock::now());}

    void markSample(Clock::time_point received_at)
    {
      last_sample_ns_.store(
        toNanoseconds(received_at),
        std::memory_order_release);
    }

    bool hasSample() const
    {
      return last_sample_ns_.load(std::memory_order_acquire) != kNoSample;
    }

    Clock::duration age() const {return age(Clock::now());}

    Clock::duration age(Clock::time_point now) const
    {
      const std::int64_t last =
        last_sample_ns_.load(std::memory_order_acquire);
      if (last == kNoSample) {
        return Clock::duration::max();
      }
      return std::chrono::duration_cast < Clock::duration > (
        std::chrono::nanoseconds(toNanoseconds(now) - last));
    }

    bool isFresh() const {return isFresh(Clock::now());}

    bool isFresh(Clock::time_point now) const
    {
      if (!hasSample()) {
        return false;
      }
      const auto sample_age = age(now);
      return sample_age >= Clock::duration::zero() && sample_age <= max_age_;
    }

    void reset()
    {
      last_sample_ns_.store(kNoSample, std::memory_order_release);
    }

private:
    static std::int64_t toNanoseconds(Clock::time_point time)
    {
      return std::chrono::duration_cast < std::chrono::nanoseconds > (
        time.time_since_epoch())
             .count();
    }

    static constexpr std::int64_t kNoSample =
      std::numeric_limits < std::int64_t > ::min();
    Clock::duration max_age_;
    std::atomic < std::int64_t > last_sample_ns_ {kNoSample};
  };

}  // namespace aubo_driver

#endif
