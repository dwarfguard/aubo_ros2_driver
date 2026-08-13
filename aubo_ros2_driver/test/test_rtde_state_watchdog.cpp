#include <gtest/gtest.h>

#include <chrono>

#include "rtde_state_watchdog.h"

namespace
{

using namespace std::chrono_literals;
using aubo_driver::RtdeStateWatchdog;

TEST(RtdeStateWatchdog, RequiresSourceSample)
{
  RtdeStateWatchdog watchdog(20ms);
  EXPECT_FALSE(watchdog.hasSample());
  EXPECT_EQ(
    watchdog.age(RtdeStateWatchdog::Clock::time_point(100ms)),
    RtdeStateWatchdog::Clock::duration::max());
  EXPECT_FALSE(watchdog.isFresh(RtdeStateWatchdog::Clock::time_point(100ms)));
}

TEST(RtdeStateWatchdog, CachedReadsDoNotRefreshSourceAge)
{
  RtdeStateWatchdog watchdog(20ms);
  watchdog.markSample(RtdeStateWatchdog::Clock::time_point(100ms));

  EXPECT_TRUE(watchdog.hasSample());
  EXPECT_EQ(watchdog.age(RtdeStateWatchdog::Clock::time_point(120ms)), 20ms);
  EXPECT_TRUE(watchdog.isFresh(RtdeStateWatchdog::Clock::time_point(120ms)));
  EXPECT_FALSE(watchdog.isFresh(RtdeStateWatchdog::Clock::time_point(121ms)));
  EXPECT_FALSE(watchdog.isFresh(RtdeStateWatchdog::Clock::time_point(140ms)));
}

TEST(RtdeStateWatchdog, NewSourceSampleRestoresFreshness)
{
  RtdeStateWatchdog watchdog(20ms);
  watchdog.markSample(RtdeStateWatchdog::Clock::time_point(100ms));
  EXPECT_FALSE(watchdog.isFresh(RtdeStateWatchdog::Clock::time_point(121ms)));

  watchdog.markSample(RtdeStateWatchdog::Clock::time_point(122ms));
  EXPECT_TRUE(watchdog.isFresh(RtdeStateWatchdog::Clock::time_point(123ms)));
  watchdog.reset();
  EXPECT_FALSE(watchdog.hasSample());
  EXPECT_EQ(
    watchdog.age(RtdeStateWatchdog::Clock::time_point(123ms)),
    RtdeStateWatchdog::Clock::duration::max());
  EXPECT_FALSE(watchdog.isFresh(RtdeStateWatchdog::Clock::time_point(123ms)));
}

TEST(RtdeStateWatchdog, ConfiguredMaxAgeChangesFreshnessBoundary)
{
  RtdeStateWatchdog watchdog(20ms);
  watchdog.markSample(RtdeStateWatchdog::Clock::time_point(100ms));
  EXPECT_FALSE(watchdog.isFresh(RtdeStateWatchdog::Clock::time_point(150ms)));

  watchdog.setMaxAge(50ms);
  EXPECT_TRUE(watchdog.isFresh(RtdeStateWatchdog::Clock::time_point(150ms)));
  EXPECT_FALSE(watchdog.isFresh(RtdeStateWatchdog::Clock::time_point(151ms)));
}

TEST(RtdeStateWatchdog, FutureSampleHasNegativeAgeAndIsNotFresh)
{
  RtdeStateWatchdog watchdog(20ms);
  watchdog.markSample(RtdeStateWatchdog::Clock::time_point(100ms));

  EXPECT_EQ(watchdog.age(RtdeStateWatchdog::Clock::time_point(99ms)), -1ms);
  EXPECT_FALSE(watchdog.isFresh(RtdeStateWatchdog::Clock::time_point(99ms)));
}

}  // namespace
