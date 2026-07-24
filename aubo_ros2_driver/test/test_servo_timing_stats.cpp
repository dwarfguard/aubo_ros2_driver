// Unit tests for aubo_driver::ServoTimingStats.
//
// The class is intentionally free of ROS/SDK dependencies, so these tests link
// nothing but gtest and exercise pure accumulation/reporting logic.

#include "servo_timing_stats.h"

#include <cmath>
#include <map>
#include <sstream>
#include <string>

#include <gtest/gtest.h>

using aubo_driver::ServojCallResult;
using aubo_driver::ServoTimingStats;

namespace {

ServojCallResult cycle(int rc, double rpc_s, double total_s = 0.0,
                       int retries = 0, bool dropped = false)
{
    ServojCallResult r;
    r.return_code = rc;
    r.rpc_duration_s = rpc_s;
    r.total_duration_s = (total_s > 0.0) ? total_s : rpc_s;
    r.queue_full_retries = retries;
    r.queue_full_encountered = (retries > 0) || dropped || (rc == 2);
    r.queue_full_dropped = dropped;
    return r;
}

// Parse a "servoj_stats a=1 b=x,y" line into a flat key->value map, where
// nested "k=sub:v,sub2:v2" groups become "k.sub" entries.
std::map<std::string, std::string> parseReport(const std::string &line)
{
    std::map<std::string, std::string> out;
    std::istringstream iss(line);
    std::string token;
    while (iss >> token) {
        const auto eq = token.find('=');
        if (eq == std::string::npos) {
            continue; // e.g. the leading "servoj_stats" tag
        }
        const std::string key = token.substr(0, eq);
        const std::string val = token.substr(eq + 1);
        if (val.find(':') == std::string::npos) {
            out[key] = val;
            continue;
        }
        std::istringstream vs(val);
        std::string pair;
        while (std::getline(vs, pair, ',')) {
            const auto colon = pair.find(':');
            if (colon != std::string::npos) {
                out[key + "." + pair.substr(0, colon)] = pair.substr(colon + 1);
            }
        }
    }
    return out;
}

} // namespace

// 1. Empty report: no cycles, all zero, no NaN.
TEST(ServoTimingStats, EmptyReportIsZeroed)
{
    ServoTimingStats stats(64, 0.005);
    const auto rep = stats.snapshotAndReset();
    EXPECT_EQ(rep.cycles, 0u);
    EXPECT_DOUBLE_EQ(rep.period_min_s, 0.0);
    EXPECT_DOUBLE_EQ(rep.period_mean_s, 0.0);
    EXPECT_DOUBLE_EQ(rep.period_max_s, 0.0);
    EXPECT_DOUBLE_EQ(rep.period_p95_s, 0.0);
    EXPECT_FALSE(std::isnan(rep.period_mean_s));
    EXPECT_EQ(rep.rc_ok, 0u);
}

// 2. Exact min/mean/max over a known period sequence.
TEST(ServoTimingStats, PeriodMinMeanMax)
{
    ServoTimingStats stats(64, 0.005);
    const double periods[] = { 0.004, 0.006, 0.005, 0.008, 0.007 };
    for (double p : periods) {
        stats.recordCycle(p, cycle(0, 0.001));
    }
    const auto rep = stats.snapshotAndReset();
    EXPECT_EQ(rep.cycles, 5u);
    EXPECT_DOUBLE_EQ(rep.period_min_s, 0.004);
    EXPECT_DOUBLE_EQ(rep.period_max_s, 0.008);
    EXPECT_NEAR(rep.period_mean_s, 0.006, 1e-12);
}

// 3. Nearest-rank p95/p99 on 100 known samples (1..100 ms).
TEST(ServoTimingStats, PercentilesNearestRank)
{
    ServoTimingStats stats(128, 0.005);
    for (int i = 1; i <= 100; ++i) {
        stats.recordCycle(i * 0.001, cycle(0, i * 0.001));
    }
    const auto rep = stats.snapshotAndReset();
    // nearest-rank: rank = ceil(p/100 * n); p95 -> 95th, p99 -> 99th.
    EXPECT_NEAR(rep.period_p95_s, 0.095, 1e-12);
    EXPECT_NEAR(rep.period_p99_s, 0.099, 1e-12);
    EXPECT_NEAR(rep.rpc_p95_s, 0.095, 1e-12);
}

// 4. Return-code bucketing; unexpected codes land in rc_other/last_other_rc.
TEST(ServoTimingStats, ReturnCodeBuckets)
{
    ServoTimingStats stats(64, 0.005);
    stats.recordCycle(0.005, cycle(0, 0.001));
    stats.recordCycle(0.005, cycle(0, 0.001));
    stats.recordCycle(0.005, cycle(3, 0.001));   // busy
    stats.recordCycle(0.005, cycle(-1, 0.001));  // bad state
    stats.recordCycle(0.005, cycle(-5, 0.001));  // invalid arg
    stats.recordCycle(0.005, cycle(-13, 0.001)); // request ignore
    stats.recordCycle(0.005, cycle(-99, 0.001)); // unexpected
    const auto rep = stats.snapshotAndReset();
    EXPECT_EQ(rep.rc_ok, 2u);
    EXPECT_EQ(rep.rc_busy, 1u);
    EXPECT_EQ(rep.rc_bad_state, 1u);
    EXPECT_EQ(rep.rc_invl_arg, 1u);
    EXPECT_EQ(rep.rc_request_ignore, 1u);
    EXPECT_EQ(rep.rc_other, 1u);
    EXPECT_EQ(rep.last_other_rc, -99);
}

// 5. Queue-full accounting: events, retry sum, blocked-time sum.
TEST(ServoTimingStats, QueueFullAccounting)
{
    ServoTimingStats stats(64, 0.005);
    stats.recordCycle(0.005, cycle(0, 0.001, 0.001, 0)); // no retry
    stats.recordCycle(0.010, cycle(0, 0.001, 0.010, 2)); // 2 retries, 10ms
    stats.recordCycle(0.020, cycle(0, 0.001, 0.020, 3)); // 3 retries, 20ms
    const auto rep = stats.snapshotAndReset();
    EXPECT_EQ(rep.queue_full_events, 2u);
    EXPECT_EQ(rep.queue_full_retries, 5u);
    EXPECT_NEAR(rep.queue_full_blocked_s, 0.030, 1e-12);
}

// 5b. Bounded queue-full policy: dropped cycles are counted, their consecutive
// run is tracked, and a delivered cycle resets the run.
TEST(ServoTimingStats, QueueFullDropsAndRuns)
{
    ServoTimingStats stats(64, 0.005);
    stats.recordCycle(0.005, cycle(0, 0.001));                    // delivered
    stats.recordCycle(0.005, cycle(2, 0.001, 0.001, 0, true));    // drop (run 1)
    stats.recordCycle(0.005, cycle(2, 0.001, 0.001, 0, true));    // drop (run 2)
    stats.recordCycle(0.005, cycle(2, 0.001, 0.001, 0, true));    // drop (run 3)
    stats.recordCycle(0.005, cycle(0, 0.001));                    // delivered, resets
    stats.recordCycle(0.005, cycle(2, 0.001, 0.001, 0, true));    // drop (run 1)
    const auto rep = stats.snapshotAndReset();
    EXPECT_EQ(rep.queue_full_events, 4u);           // every dropped cycle hit full
    EXPECT_EQ(rep.queue_full_drops, 4u);
    EXPECT_EQ(rep.max_consecutive_queue_full, 3u);
    EXPECT_EQ(rep.rc_ok, 2u);
}

// A dropped cycle carries rc 2; it must NOT be bucketed as an unexpected code.
TEST(ServoTimingStats, QueueFullNotCountedAsOtherRc)
{
    ServoTimingStats stats(16, 0.005);
    stats.recordCycle(0.005, cycle(2, 0.001, 0.001, 0, true));
    const auto rep = stats.snapshotAndReset();
    EXPECT_EQ(rep.rc_other, 0u);
    EXPECT_EQ(rep.last_other_rc, 0);
    EXPECT_EQ(rep.rc_ok, 0u);        // the command was not delivered
    EXPECT_EQ(rep.queue_full_drops, 1u);
}

// A bounded retry that eventually succeeds counts an event + its retries, but
// no drop, and reports the blocked wall time.
TEST(ServoTimingStats, QueueFullRetryThenDeliver)
{
    ServoTimingStats stats(16, 0.005);
    stats.recordCycle(0.011, cycle(0, 0.001, 0.011, 2)); // 2 retries then ok
    const auto rep = stats.snapshotAndReset();
    EXPECT_EQ(rep.queue_full_events, 1u);
    EXPECT_EQ(rep.queue_full_retries, 2u);
    EXPECT_EQ(rep.queue_full_drops, 0u);
    EXPECT_NEAR(rep.queue_full_blocked_s, 0.011, 1e-12);
    EXPECT_EQ(rep.rc_ok, 1u);
}

// formatReport exposes the new qf_drops / qf_run_max fields.
TEST(ServoTimingStats, FormatReportHasQueueFullDropFields)
{
    ServoTimingStats stats(16, 0.005);
    stats.recordCycle(0.005, cycle(2, 0.001, 0.001, 0, true));
    stats.recordCycle(0.005, cycle(0, 0.001));
    const std::string line =
        ServoTimingStats::formatReport(stats.snapshotAndReset());
    EXPECT_NE(line.find("qf_drops=1"), std::string::npos);
    EXPECT_NE(line.find("qf_run_max=1"), std::string::npos);
}

// 6. Late-cycle detection and consecutive-run tracking.
TEST(ServoTimingStats, LateCycleRuns)
{
    ServoTimingStats stats(64, 0.005, 1.25); // late if period > 6.25 ms
    const double periods[] = {
        0.005, 0.007, 0.007, 0.005, 0.008, 0.008, 0.008, 0.005
    };
    for (double p : periods) {
        stats.recordCycle(p, cycle(0, 0.001));
    }
    const auto rep = stats.snapshotAndReset();
    EXPECT_EQ(rep.late_cycles, 5u);           // 0.007,0.007,0.008,0.008,0.008
    EXPECT_EQ(rep.max_consecutive_late, 3u);  // the trailing 0.008 run
    EXPECT_EQ(rep.current_consecutive_late, 0u); // reset by final on-time cycle
}

// 7. snapshotAndReset clears state.
TEST(ServoTimingStats, SnapshotResets)
{
    ServoTimingStats stats(64, 0.005);
    stats.recordCycle(0.005, cycle(0, 0.001));
    stats.recordCycle(0.005, cycle(3, 0.001));
    (void)stats.snapshotAndReset();
    const auto rep = stats.snapshotAndReset();
    EXPECT_EQ(rep.cycles, 0u);
    EXPECT_EQ(rep.rc_ok, 0u);
    EXPECT_EQ(rep.rc_busy, 0u);
}

// 8. Overflow beyond capacity: window stats reflect retained samples, but the
//    cycle counter still counts every recorded cycle.
TEST(ServoTimingStats, WindowOverflow)
{
    ServoTimingStats stats(4, 0.005); // tiny window
    for (int i = 0; i < 10; ++i) {
        stats.recordCycle(0.005, cycle(0, 0.001));
    }
    EXPECT_EQ(stats.cycleCount(), 10u);
    const auto rep = stats.snapshotAndReset();
    EXPECT_EQ(rep.cycles, 10u);
    // Percentiles/min/max are computed from the last 4 retained samples only.
    EXPECT_DOUBLE_EQ(rep.period_min_s, 0.005);
    EXPECT_DOUBLE_EQ(rep.period_max_s, 0.005);
}

// 9. rollingMeanPeriod over the last n samples, incl. n > recorded.
TEST(ServoTimingStats, RollingMeanPeriod)
{
    ServoTimingStats stats(64, 0.005);
    stats.recordCycle(0.004, cycle(0, 0.001));
    stats.recordCycle(0.006, cycle(0, 0.001));
    stats.recordCycle(0.008, cycle(0, 0.001));
    EXPECT_NEAR(stats.rollingMeanPeriod(2), 0.007, 1e-12); // last two
    EXPECT_NEAR(stats.rollingMeanPeriod(100), 0.006, 1e-12); // all three
}

// 10. formatReport round-trip: required keys present and numeric.
TEST(ServoTimingStats, FormatReportRoundTrip)
{
    ServoTimingStats stats(64, 0.005);
    for (int i = 1; i <= 10; ++i) {
        stats.recordCycle(i * 0.001, cycle(0, i * 0.0005));
    }
    stats.recordCycle(0.010, cycle(3, 0.001)); // one busy
    const auto rep = stats.snapshotAndReset();
    const std::string line = ServoTimingStats::formatReport(rep);
    EXPECT_NE(line.find("servoj_stats"), std::string::npos);

    const auto kv = parseReport(line);
    ASSERT_TRUE(kv.count("cycles"));
    EXPECT_EQ(kv.at("cycles"), "11");
    ASSERT_TRUE(kv.count("period_ms.mean"));
    ASSERT_TRUE(kv.count("period_ms.p95"));
    ASSERT_TRUE(kv.count("rpc_ms.max"));
    ASSERT_TRUE(kv.count("rc.ok"));
    ASSERT_TRUE(kv.count("rc.busy"));
    EXPECT_EQ(kv.at("rc.busy"), "1");
    // mean period should parse to a positive number of ms.
    EXPECT_GT(std::stod(kv.at("period_ms.mean")), 0.0);
}

int main(int argc, char **argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
