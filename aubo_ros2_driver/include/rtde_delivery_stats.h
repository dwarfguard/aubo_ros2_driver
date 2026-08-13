#ifndef AUBO_DRIVER_RTDE_DELIVERY_STATS_H
#define AUBO_DRIVER_RTDE_DELIVERY_STATS_H

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace aubo_driver {

// ROS/SDK-independent RTDE delivery accounting. The record methods are
// allocation-free; percentile sorting is deferred until snapshot time.
  class RtdeDeliveryStats
  {
public:
    using Clock = std::chrono::steady_clock;
    using Duration = std::chrono::nanoseconds;

    static constexpr std::size_t kRecentIntervalCapacity = 256;
    static constexpr Duration kUnavailableAge = Duration::max();

    enum class MalformedField
    {
      Position,
      Velocity
    };

    struct Snapshot
    {
      std::uint64_t callback_count {0};
      std::uint64_t valid_sample_count {0};
      std::uint64_t malformed_position_count {0};
      std::uint64_t malformed_velocity_count {0};
      std::uint64_t parser_exception_count {0};

      std::uint64_t interval_count {0};
      Duration interval_sum {Duration::zero()};
      Duration interval_mean {Duration::zero()};
      Duration interval_p95 {Duration::zero()};
      Duration interval_p99 {Duration::zero()};
      Duration lifetime_max_interval {Duration::zero()};
      std::uint64_t intervals_over_10ms {0};
      std::uint64_t intervals_over_20ms {0};
      std::uint64_t intervals_over_50ms {0};
      std::uint64_t intervals_over_100ms {0};
      double observed_rate_hz {0.0};

      bool has_callback {false};
      bool has_valid_sample {false};
      Duration callback_age {kUnavailableAge};
      Duration valid_sample_age {kUnavailableAge};

      // Chronological, oldest to newest. Percentiles are computed from this
      // retained window; lifetime counters and interval_sum include all data.
      std::size_t recent_interval_count {0};
      std::array < Duration, kRecentIntervalCapacity > recent_intervals {};
    };

    void recordCallback() {recordCallback(Clock::now());}

    void recordCallback(Clock::time_point received_at)
    {
      ++callback_count_;
      if (has_callback_) {
        const Duration interval = std::chrono::duration_cast < Duration > (
          received_at - last_callback_);
        recordInterval(interval);
      }
      last_callback_ = received_at;
      has_callback_ = true;
    }

    void recordValidSample() {recordValidSample(Clock::now());}

    void recordValidSample(Clock::time_point received_at)
    {
      ++valid_sample_count_;
      last_valid_sample_ = received_at;
      has_valid_sample_ = true;
    }

    void recordMalformed(MalformedField field)
    {
      if (field == MalformedField::Position) {
        ++malformed_position_count_;
      } else {
        ++malformed_velocity_count_;
      }
    }

    // A callback may contain both malformed position and velocity fields.
    void recordMalformed(bool position, bool velocity)
    {
      malformed_position_count_ += position ? 1U : 0U;
      malformed_velocity_count_ += velocity ? 1U : 0U;
    }

    void recordException() {++parser_exception_count_;}

    Snapshot rawSnapshot() const {return rawSnapshot(Clock::now());}

    Snapshot rawSnapshot(Clock::time_point now) const
    {
      Snapshot out;
      out.callback_count = callback_count_;
      out.valid_sample_count = valid_sample_count_;
      out.malformed_position_count = malformed_position_count_;
      out.malformed_velocity_count = malformed_velocity_count_;
      out.parser_exception_count = parser_exception_count_;

      out.interval_count = interval_count_;
      out.interval_sum = interval_sum_;
      out.interval_mean = interval_count_ == 0 ?
        Duration::zero() :
        Duration(
        interval_sum_.count() /
        static_cast < Duration::rep > (interval_count_));
      out.lifetime_max_interval = lifetime_max_interval_;
      out.intervals_over_10ms = intervals_over_10ms_;
      out.intervals_over_20ms = intervals_over_20ms_;
      out.intervals_over_50ms = intervals_over_50ms_;
      out.intervals_over_100ms = intervals_over_100ms_;
      const double interval_seconds =
        std::chrono::duration < double > (interval_sum_).count();
      if (interval_seconds > 0.0) {
        out.observed_rate_hz =
          static_cast < double > (interval_count_) / interval_seconds;
      }

      out.has_callback = has_callback_;
      out.has_valid_sample = has_valid_sample_;
      if (has_callback_) {
        out.callback_age = nonnegativeAge(now, last_callback_);
      }
      if (has_valid_sample_) {
        out.valid_sample_age = nonnegativeAge(now, last_valid_sample_);
      }

      out.recent_interval_count = recent_interval_size_;
      const std::size_t start =
        recent_interval_size_ < kRecentIntervalCapacity ? 0 : recent_interval_head_;
      for (std::size_t i = 0; i < recent_interval_size_; ++i) {
        out.recent_intervals[i] =
          recent_intervals_[(start + i) % kRecentIntervalCapacity];
      }

      return out;
    }

    static Snapshot finalizeSnapshot(Snapshot snapshot)
    {
      auto sorted = snapshot.recent_intervals;
      std::sort(sorted.begin(), sorted.begin() + snapshot.recent_interval_count);
      snapshot.interval_p95 =
        percentile(sorted, snapshot.recent_interval_count, 0.95);
      snapshot.interval_p99 =
        percentile(sorted, snapshot.recent_interval_count, 0.99);
      return snapshot;
    }

    Snapshot snapshot() const {return snapshot(Clock::now());}

    Snapshot snapshot(Clock::time_point now) const
    {
      return finalizeSnapshot(rawSnapshot(now));
    }

    Snapshot snapshotAndReset()
    {
      return snapshotAndReset(Clock::now());
    }

    Snapshot snapshotAndReset(Clock::time_point now)
    {
      const Snapshot out = snapshot(now);
      reset();
      return out;
    }

    void reset()
    {
      callback_count_ = 0;
      valid_sample_count_ = 0;
      malformed_position_count_ = 0;
      malformed_velocity_count_ = 0;
      parser_exception_count_ = 0;
      interval_count_ = 0;
      interval_sum_ = Duration::zero();
      lifetime_max_interval_ = Duration::zero();
      intervals_over_10ms_ = 0;
      intervals_over_20ms_ = 0;
      intervals_over_50ms_ = 0;
      intervals_over_100ms_ = 0;
      has_callback_ = false;
      has_valid_sample_ = false;
      last_callback_ = Clock::time_point {};
      last_valid_sample_ = Clock::time_point {};
      recent_intervals_.fill(Duration::zero());
      recent_interval_head_ = 0;
      recent_interval_size_ = 0;
    }

private:
    void recordInterval(Duration interval)
    {
      ++interval_count_;
      interval_sum_ += interval;
      lifetime_max_interval_ = std::max(lifetime_max_interval_, interval);
      intervals_over_10ms_ += interval > std::chrono::milliseconds(10) ? 1U : 0U;
      intervals_over_20ms_ += interval > std::chrono::milliseconds(20) ? 1U : 0U;
      intervals_over_50ms_ += interval > std::chrono::milliseconds(50) ? 1U : 0U;
      intervals_over_100ms_ += interval > std::chrono::milliseconds(100) ? 1U : 0U;

      recent_intervals_[recent_interval_head_] = interval;
      recent_interval_head_ =
        (recent_interval_head_ + 1) % kRecentIntervalCapacity;
      if (recent_interval_size_ < kRecentIntervalCapacity) {
        ++recent_interval_size_;
      }
    }

    static Duration nonnegativeAge(
      Clock::time_point now,
      Clock::time_point recorded_at)
    {
      if (now <= recorded_at) {
        return Duration::zero();
      }
      return std::chrono::duration_cast < Duration > (now - recorded_at);
    }

    static Duration percentile(
      const std::array < Duration, kRecentIntervalCapacity > & sorted,
      std::size_t count, double quantile)
    {
      if (count == 0) {
        return Duration::zero();
      }
      const std::size_t rank = static_cast < std::size_t > (
        std::ceil(quantile * static_cast < double > (count)));
      return sorted[std::max < std::size_t > (rank, 1) - 1];
    }

    std::uint64_t callback_count_ {0};
    std::uint64_t valid_sample_count_ {0};
    std::uint64_t malformed_position_count_ {0};
    std::uint64_t malformed_velocity_count_ {0};
    std::uint64_t parser_exception_count_ {0};
    std::uint64_t interval_count_ {0};
    Duration interval_sum_ {Duration::zero()};
    Duration lifetime_max_interval_ {Duration::zero()};
    std::uint64_t intervals_over_10ms_ {0};
    std::uint64_t intervals_over_20ms_ {0};
    std::uint64_t intervals_over_50ms_ {0};
    std::uint64_t intervals_over_100ms_ {0};
    bool has_callback_ {false};
    bool has_valid_sample_ {false};
    Clock::time_point last_callback_ {};
    Clock::time_point last_valid_sample_ {};
    std::array < Duration, kRecentIntervalCapacity > recent_intervals_ {};
    std::size_t recent_interval_head_ {0};
    std::size_t recent_interval_size_ {0};
  };

}  // namespace aubo_driver

#endif  // AUBO_DRIVER_RTDE_DELIVERY_STATS_H
