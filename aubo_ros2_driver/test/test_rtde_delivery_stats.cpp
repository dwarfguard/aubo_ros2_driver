#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>

#include "rtde_delivery_stats.h"

namespace
{

using namespace std::chrono_literals;
using aubo_driver::RtdeDeliveryStats;

using TimePoint = RtdeDeliveryStats::Clock::time_point;

TEST(RtdeDeliveryStats, EmptySnapshotIsDeterministicallyZeroed)
{
  RtdeDeliveryStats stats;
  const auto snapshot = stats.snapshot(TimePoint(500ms));

  EXPECT_EQ(snapshot.callback_count, 0u);
  EXPECT_EQ(snapshot.valid_sample_count, 0u);
  EXPECT_EQ(snapshot.interval_count, 0u);
  EXPECT_EQ(snapshot.interval_sum, 0ns);
  EXPECT_EQ(snapshot.interval_mean, 0ns);
  EXPECT_EQ(snapshot.interval_p95, 0ns);
  EXPECT_EQ(snapshot.interval_p99, 0ns);
  EXPECT_DOUBLE_EQ(snapshot.observed_rate_hz, 0.0);
  EXPECT_FALSE(snapshot.has_callback);
  EXPECT_FALSE(snapshot.has_valid_sample);
  EXPECT_EQ(snapshot.callback_age, RtdeDeliveryStats::kUnavailableAge);
  EXPECT_EQ(snapshot.valid_sample_age, RtdeDeliveryStats::kUnavailableAge);
  EXPECT_EQ(snapshot.recent_interval_count, 0u);
  for (const auto interval : snapshot.recent_intervals) {
    EXPECT_EQ(interval, 0ns);
  }
}

TEST(RtdeDeliveryStats, TracksCallbacksValidSamplesAndIndependentAges)
{
  RtdeDeliveryStats stats;
  stats.recordCallback(TimePoint(100ms));
  stats.recordValidSample(TimePoint(103ms));
  stats.recordCallback(TimePoint(110ms));
  stats.recordCallback(TimePoint(125ms));
  stats.recordValidSample(TimePoint(120ms));

  const auto snapshot = stats.snapshot(TimePoint(130ms));
  EXPECT_EQ(snapshot.callback_count, 3u);
  EXPECT_EQ(snapshot.valid_sample_count, 2u);
  EXPECT_EQ(snapshot.interval_count, 2u);
  EXPECT_TRUE(snapshot.has_callback);
  EXPECT_TRUE(snapshot.has_valid_sample);
  EXPECT_EQ(snapshot.callback_age, 5ms);
  EXPECT_EQ(snapshot.valid_sample_age, 10ms);
}

TEST(RtdeDeliveryStats, ComputesLifetimeIntervalsAndObservedRate)
{
  RtdeDeliveryStats stats;
  stats.recordCallback(TimePoint(100ms));
  stats.recordCallback(TimePoint(110ms));
  stats.recordCallback(TimePoint(130ms));
  stats.recordCallback(TimePoint(180ms));
  stats.recordCallback(TimePoint(280ms));

  const auto snapshot = stats.snapshot(TimePoint(280ms));
  EXPECT_EQ(snapshot.interval_count, 4u);
  EXPECT_EQ(snapshot.interval_sum, 180ms);
  EXPECT_EQ(snapshot.interval_mean, 45ms);
  EXPECT_EQ(snapshot.lifetime_max_interval, 100ms);
  EXPECT_NEAR(snapshot.observed_rate_hz, 4.0 / 0.18, 1e-12);
}

TEST(RtdeDeliveryStats, ThresholdCountsAreStrictlyOverBoundary)
{
  RtdeDeliveryStats stats;
  TimePoint now(0ms);
  stats.recordCallback(now);
  for (const auto interval : {10ms, 11ms, 20ms, 21ms, 50ms, 51ms, 100ms,
      101ms})
  {
    now += interval;
    stats.recordCallback(now);
  }

  const auto snapshot = stats.snapshot(now);
  EXPECT_EQ(snapshot.intervals_over_10ms, 7u);
  EXPECT_EQ(snapshot.intervals_over_20ms, 5u);
  EXPECT_EQ(snapshot.intervals_over_50ms, 3u);
  EXPECT_EQ(snapshot.intervals_over_100ms, 1u);
}

TEST(RtdeDeliveryStats, PercentilesUseNearestRank)
{
  RtdeDeliveryStats stats;
  TimePoint now(0ms);
  stats.recordCallback(now);
  for (int milliseconds = 1; milliseconds <= 100; ++milliseconds) {
    now += std::chrono::milliseconds(milliseconds);
    stats.recordCallback(now);
  }

  const auto snapshot = stats.snapshot(now);
  EXPECT_EQ(snapshot.interval_p95, 95ms);
  EXPECT_EQ(snapshot.interval_p99, 99ms);
}

TEST(RtdeDeliveryStats, MalformedAndExceptionCountsAreIndependent)
{
  RtdeDeliveryStats stats;
  stats.recordMalformed(RtdeDeliveryStats::MalformedField::Position);
  stats.recordMalformed(RtdeDeliveryStats::MalformedField::Velocity);
  stats.recordMalformed(true, true);
  stats.recordMalformed(false, true);
  stats.recordException();
  stats.recordException();

  const auto snapshot = stats.snapshot(TimePoint{});
  EXPECT_EQ(snapshot.malformed_position_count, 2u);
  EXPECT_EQ(snapshot.malformed_velocity_count, 3u);
  EXPECT_EQ(snapshot.parser_exception_count, 2u);
}

TEST(RtdeDeliveryStats, RecentHistoryIsBoundedAndChronological)
{
  RtdeDeliveryStats stats;
  TimePoint now(0ns);
  stats.recordCallback(now);
  const std::size_t total = RtdeDeliveryStats::kRecentIntervalCapacity + 7;
  for (std::size_t i = 1; i <= total; ++i) {
    now += std::chrono::nanoseconds(i);
    stats.recordCallback(now);
  }

  const auto snapshot = stats.snapshot(now);
  EXPECT_EQ(snapshot.interval_count, total);
  ASSERT_EQ(
    snapshot.recent_interval_count,
    RtdeDeliveryStats::kRecentIntervalCapacity);
  EXPECT_EQ(snapshot.recent_intervals.front(), 8ns);
  EXPECT_EQ(
    snapshot.recent_intervals[snapshot.recent_interval_count - 1],
    std::chrono::nanoseconds(total));
}

TEST(RtdeDeliveryStats, LifetimeMetricsSurviveRecentHistoryOverflow)
{
  RtdeDeliveryStats stats;
  TimePoint now(0ms);
  stats.recordCallback(now);
  now += 1s;
  stats.recordCallback(now);
  for (std::size_t i = 0; i < RtdeDeliveryStats::kRecentIntervalCapacity; ++i) {
    now += 1ms;
    stats.recordCallback(now);
  }

  const auto snapshot = stats.snapshot(now);
  EXPECT_EQ(
    snapshot.interval_count,
    RtdeDeliveryStats::kRecentIntervalCapacity + 1);
  EXPECT_EQ(
    snapshot.interval_sum,
    1s + RtdeDeliveryStats::kRecentIntervalCapacity * 1ms);
  EXPECT_EQ(snapshot.lifetime_max_interval, 1s);
  EXPECT_EQ(snapshot.interval_p99, 1ms);
  EXPECT_EQ(snapshot.intervals_over_100ms, 1u);
}

TEST(RtdeDeliveryStats, SnapshotDoesNotMutateAndResetIsComplete)
{
  RtdeDeliveryStats stats;
  stats.recordCallback(TimePoint(10ms));
  stats.recordCallback(TimePoint(22ms));
  stats.recordValidSample(TimePoint(20ms));
  stats.recordMalformed(true, false);
  stats.recordException();

  const auto first = stats.snapshot(TimePoint(30ms));
  const auto second = stats.snapshot(TimePoint(30ms));
  EXPECT_EQ(first.callback_count, second.callback_count);
  EXPECT_EQ(first.interval_sum, second.interval_sum);
  EXPECT_EQ(first.recent_intervals, second.recent_intervals);

  stats.reset();
  const auto empty = stats.snapshot(TimePoint(30ms));
  EXPECT_EQ(empty.callback_count, 0u);
  EXPECT_EQ(empty.valid_sample_count, 0u);
  EXPECT_EQ(empty.malformed_position_count, 0u);
  EXPECT_EQ(empty.parser_exception_count, 0u);
  EXPECT_EQ(empty.interval_count, 0u);
  EXPECT_FALSE(empty.has_callback);
  EXPECT_FALSE(empty.has_valid_sample);
  EXPECT_EQ(empty.recent_interval_count, 0u);
}

TEST(RtdeDeliveryStats, SnapshotAndResetReturnsPreResetAges)
{
  RtdeDeliveryStats stats;
  stats.recordCallback(TimePoint(100ms));
  stats.recordValidSample(TimePoint(105ms));

  const auto captured = stats.snapshotAndReset(TimePoint(120ms));
  EXPECT_EQ(captured.callback_age, 20ms);
  EXPECT_EQ(captured.valid_sample_age, 15ms);
  EXPECT_EQ(captured.callback_count, 1u);

  const auto empty = stats.snapshot(TimePoint(120ms));
  EXPECT_EQ(empty.callback_count, 0u);
  EXPECT_EQ(empty.valid_sample_count, 0u);
  EXPECT_EQ(empty.callback_age, RtdeDeliveryStats::kUnavailableAge);
  EXPECT_EQ(empty.valid_sample_age, RtdeDeliveryStats::kUnavailableAge);
}

TEST(RtdeDeliveryStats, SnapshotAgesClampAtZeroForInjectedFutureTimes)
{
  RtdeDeliveryStats stats;
  stats.recordCallback(TimePoint(100ms));
  stats.recordValidSample(TimePoint(110ms));

  const auto snapshot = stats.snapshot(TimePoint(90ms));
  EXPECT_EQ(snapshot.callback_age, 0ns);
  EXPECT_EQ(snapshot.valid_sample_age, 0ns);
}

}  // namespace
