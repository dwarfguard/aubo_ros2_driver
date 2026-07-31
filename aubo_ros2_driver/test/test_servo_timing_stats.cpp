// Unit tests for aubo_driver::ServoTimingStats.
//
// The class is intentionally free of ROS/SDK dependencies, so these tests link
// nothing but gtest and exercise pure accumulation/reporting logic.

#include "servo_timing_stats.h"
#include "telemetry_file_utils.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>

#include <boost/lockfree/spsc_queue.hpp>
#include <gtest/gtest.h>

using aubo_driver::formatServojSampleRow;
using aubo_driver::invokeTimedServoJoint;
using aubo_driver::removeTelemetryFileIfExists;
using aubo_driver::ServojCallResult;
using aubo_driver::ServojSample;
using aubo_driver::servojSampleCsvHeader;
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

namespace {
std::ptrdiff_t count_fields(const std::string &line)
{
    return std::count(line.begin(), line.end(), ',') + 1;
}
} // namespace

// 5c. Full-rate per-call telemetry CSV formatting (findings 2.1/2.3/2.5).  The
// header column count must match the row field count, `seq` must be first and
// `exc` last, and values must round-trip.
TEST(ServojSampleCsv, HeaderAndRowColumnsMatch)
{
    ServojSample s;
    s.seq = 7;
    s.t_ros_s = 12.5;
    s.t_wall_s = 3.25;
    s.t_call_ros_s = 7.75;
    for (int i = 0; i < 6; ++i) {
        s.cmd[i] = 0.1 * (i + 1);
    }
    s.servoj_t_s = 0.008;
    s.rpc_duration_s = 0.0021; // -> 2.1000 ms
    s.return_code = 2;
    s.queue_full_retries = 0;
    s.queue_full_dropped = true;
    s.servoj_exception = false;

    const std::string header = servojSampleCsvHeader();
    const std::string row = formatServojSampleRow(s);

    EXPECT_EQ(count_fields(header), count_fields(row));
    EXPECT_EQ(count_fields(header), 16); // +seq, +t_call_ros_s, +exc vs original 13

    // seq is the first column (its gaps are how drops are detected).
    EXPECT_EQ(header.rfind("seq,", 0), 0u);
    EXPECT_EQ(row.rfind("7,", 0), 0u);
    // exc is the last column.
    EXPECT_EQ(header.substr(header.size() - 4), ",exc");
    // t_call_ros_s sits between t_wall_s and cmd0.
    EXPECT_NE(header.find("t_wall_s,t_call_ros_s,cmd0"), std::string::npos);

    // Spot-check the interior columns.
    EXPECT_NE(row.find("12.500000000"), std::string::npos); // t_ros_s
    EXPECT_NE(row.find("7.750000000"), std::string::npos);  // t_call_ros_s
    EXPECT_NE(row.find("0.100000000"), std::string::npos);  // cmd0
    EXPECT_NE(row.find("2.1000"), std::string::npos);       // rpc_ms
    // ...,rc,qf_retries,dropped,exc are the final four columns.
    EXPECT_EQ(row.substr(row.size() - 8), ",2,0,1,0");
}

// 5d. Exception cycles are still represented explicitly (finding 2.3): exc=1,
// and the sentinel return code round-trips as the rc column.
TEST(ServojSampleCsv, ExceptionRowIsMarked)
{
    ServojSample ok;
    ok.seq = 100;
    ok.return_code = 0;
    ok.servoj_exception = false;
    const std::string ok_row = formatServojSampleRow(ok);
    EXPECT_EQ(ok_row.substr(ok_row.size() - 2), ",0"); // exc=0

    ServojSample bad;
    bad.seq = 101;
    bad.return_code = -1000; // kServojExceptionRc sentinel
    bad.servoj_exception = true;
    const std::string bad_row = formatServojSampleRow(bad);
    EXPECT_EQ(bad_row.rfind("101,", 0), 0u);           // seq preserved
    EXPECT_NE(bad_row.find(",-1000,"), std::string::npos); // rc sentinel
    EXPECT_EQ(bad_row.substr(bad_row.size() - 2), ",1");   // exc=1
    EXPECT_EQ(count_fields(bad_row), 16);
}

TEST(ServojCallTimestamp, CapturesBothClocksAtInvocation)
{
    const auto system_before = std::chrono::system_clock::now();
    const auto steady_before = std::chrono::steady_clock::now();
    bool called = false;
    ServojCallResult result;

    const int rc = invokeTimedServoJoint(
        [&] {
            called = true;
            return 17;
        },
        result);

    const auto steady_after = std::chrono::steady_clock::now();
    const auto system_after = std::chrono::system_clock::now();
    const double system_before_s =
        std::chrono::duration<double>(system_before.time_since_epoch()).count();
    const double system_after_s =
        std::chrono::duration<double>(system_after.time_since_epoch()).count();
    const double steady_before_s =
        std::chrono::duration<double>(steady_before.time_since_epoch()).count();
    const double steady_after_s =
        std::chrono::duration<double>(steady_after.time_since_epoch()).count();

    EXPECT_TRUE(called);
    EXPECT_EQ(rc, 17);
    EXPECT_GE(result.rpc_call_ros_s, system_before_s);
    EXPECT_LE(result.rpc_call_ros_s, system_after_s);
    EXPECT_GE(result.rpc_call_wall_s, steady_before_s);
    EXPECT_LE(result.rpc_call_wall_s, steady_after_s);
    EXPECT_GE(result.rpc_duration_s, 0.0);
}

TEST(ServojCallTimestamp, ExceptionAttemptRetainsTimestampAndDuration)
{
    ServojCallResult result;
    EXPECT_THROW(
        invokeTimedServoJoint(
            []() -> int { throw std::runtime_error("SDK failure"); }, result),
        std::runtime_error);
    EXPECT_GT(result.rpc_call_ros_s, 0.0);
    EXPECT_GT(result.rpc_call_wall_s, 0.0);
    EXPECT_GE(result.rpc_duration_s, 0.0);
}

TEST(ServojCallTimestamp, LaterAttemptReplacesEarlierTimestamp)
{
    ServojCallResult result;
    EXPECT_EQ(invokeTimedServoJoint([] { return 2; }, result), 2);
    const double first_ros = result.rpc_call_ros_s;
    const double first_steady = result.rpc_call_wall_s;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    EXPECT_EQ(invokeTimedServoJoint([] { return 0; }, result), 0);
    EXPECT_GT(result.rpc_call_ros_s, first_ros);
    EXPECT_GT(result.rpc_call_wall_s, first_steady);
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

// 11. RT->worker handoff contract (finding 2.1).  ServojSample must be a legal
// element type for the wait-free ring the driver uses, and once the ring is
// full further pushes must fail (so the RT thread counts a drop instead of
// blocking).  This mirrors write()'s push()/drop-count logic without the SDK.
TEST(ServojSampleSpscQueue, FullQueuePushFailsAndDropsAreCountable)
{
    constexpr std::size_t kCap = 8;
    boost::lockfree::spsc_queue<ServojSample,
                                boost::lockfree::capacity<kCap>>
        q;

    std::size_t dropped = 0;
    // Push more than the capacity without draining: the surplus must be dropped.
    const std::size_t attempts = kCap + 5;
    for (std::size_t i = 0; i < attempts; ++i) {
        ServojSample s;
        s.seq = i;
        if (!q.push(s)) {
            ++dropped;
        }
    }
    EXPECT_GT(dropped, 0u); // the ring is bounded; surplus was rejected

    // Drain and confirm the retained samples are a contiguous prefix by seq,
    // so a downstream reader sees a detectable gap where drops began.
    std::uint64_t expected = 0;
    std::size_t drained = 0;
    q.consume_all([&](const ServojSample &s) {
        EXPECT_EQ(s.seq, expected++);
        ++drained;
    });
    EXPECT_EQ(drained + dropped, attempts);
}

// 12. Raw-snapshot / finalize split (follow-up finding: percentile sort moved
// off the RT thread).  finalizeReport() must sort an unsorted raw window and
// compute the same statistics the RT thread would otherwise have produced.
TEST(ServoTimingStats, FinalizeReportSortsRawWindow)
{
    ServoTimingStats::RawReport raw; // POD; only [0,count) is read
    raw.cycles = 5;
    raw.rc_ok = 5;
    raw.total_mean_s = 0.01;
    raw.total_max_s = 0.02;

    const double periods[5] = { 0.005, 0.001, 0.004, 0.002, 0.003 }; // unsorted
    raw.period_count = 5;
    for (int i = 0; i < 5; ++i) {
        raw.periods[i] = periods[i];
    }
    const double rpc[4] = { 0.0008, 0.0002, 0.0006, 0.0004 }; // unsorted
    raw.rpc_count = 4;
    for (int i = 0; i < 4; ++i) {
        raw.rpc[i] = rpc[i];
    }

    const auto rep = ServoTimingStats::finalizeReport(raw);
    EXPECT_EQ(rep.cycles, 5u);
    EXPECT_DOUBLE_EQ(rep.period_min_s, 0.001);
    EXPECT_DOUBLE_EQ(rep.period_max_s, 0.005);
    EXPECT_DOUBLE_EQ(rep.period_mean_s, 0.003);
    // nearest-rank p95/p99 of 5 sorted samples -> ceil(0.95*5)=5th -> 0.005.
    EXPECT_DOUBLE_EQ(rep.period_p95_s, 0.005);
    EXPECT_DOUBLE_EQ(rep.period_p99_s, 0.005);
    EXPECT_DOUBLE_EQ(rep.rpc_min_s, 0.0002);
    EXPECT_DOUBLE_EQ(rep.rpc_max_s, 0.0008);
    EXPECT_EQ(rep.rc_ok, 5u);
    EXPECT_DOUBLE_EQ(rep.total_max_s, 0.02);
}

// 13. snapshotAndReset() is the raw-snapshot + finalize composition, so it must
// still match a directly recorded window (guards the split against drift).
TEST(ServoTimingStats, RawSnapshotFinalizeMatchesSnapshotAndReset)
{
    ServoTimingStats a(64, 0.005);
    ServoTimingStats b(64, 0.005);
    for (int i = 1; i <= 10; ++i) {
        const auto c = cycle(0, i * 0.0005);
        a.recordCycle(i * 0.001, c);
        b.recordCycle(i * 0.001, c);
    }
    ServoTimingStats::RawReport raw;
    a.snapshotRawAndReset(raw);
    const auto via_raw = ServoTimingStats::finalizeReport(raw);
    const auto direct = b.snapshotAndReset();

    EXPECT_EQ(via_raw.cycles, direct.cycles);
    EXPECT_DOUBLE_EQ(via_raw.period_mean_s, direct.period_mean_s);
    EXPECT_DOUBLE_EQ(via_raw.period_p95_s, direct.period_p95_s);
    EXPECT_DOUBLE_EQ(via_raw.period_p99_s, direct.period_p99_s);
    EXPECT_DOUBLE_EQ(via_raw.rpc_p95_s, direct.rpc_p95_s);
    EXPECT_DOUBLE_EQ(via_raw.rpc_max_s, direct.rpc_max_s);

    // a was reset by the raw snapshot; a fresh snapshot has zero cycles.
    ServoTimingStats::RawReport empty;
    a.snapshotRawAndReset(empty);
    EXPECT_EQ(empty.cycles, 0u);
    EXPECT_EQ(empty.period_count, 0u);
}

// 14. RawReport is fully initialized before its buffers are exposed to the RT
// producer. The unused array tail must remain defined across reuse or any
// incidental whole-object copy.
TEST(ServoTimingStats, RawReportDefaultInitializedForReuse)
{
    ServoTimingStats::RawReport raw; // default construction, no prefix filled
    EXPECT_EQ(raw.period_count, 0u);
    EXPECT_EQ(raw.rpc_count, 0u);
    // Every element, including the tail the RT thread never writes, is defined.
    for (std::size_t i = 0; i < ServoTimingStats::kMaxWindow; ++i) {
        EXPECT_DOUBLE_EQ(raw.periods[i], 0.0);
        EXPECT_DOUBLE_EQ(raw.rpc[i], 0.0);
    }

    // A whole-object copy remains well-defined even though production transfers
    // only buffer indices.
    boost::lockfree::spsc_queue<ServoTimingStats::RawReport,
                                boost::lockfree::capacity<2>>
        q;
    ServoTimingStats::RawReport in;
    in.cycles = 3;
    in.period_count = 1;
    in.periods[0] = 0.005;
    ASSERT_TRUE(q.push(in));
    ServoTimingStats::RawReport out;
    ASSERT_TRUE(q.pop(out));
    EXPECT_EQ(out.cycles, 3u);
    EXPECT_EQ(out.period_count, 1u);
    EXPECT_DOUBLE_EQ(out.periods[0], 0.005);
    EXPECT_DOUBLE_EQ(out.periods[ServoTimingStats::kMaxWindow - 1], 0.0);
}

TEST(ServoTimingStats, PreallocatedRawReportCanBeSafelyReused)
{
    ServoTimingStats stats(8, 0.005);
    ServoTimingStats::RawReport buffer;
    for (int i = 1; i <= 8; ++i) {
        stats.recordCycle(i * 0.001, cycle(0, i * 0.0001));
    }
    stats.snapshotRawAndReset(buffer);
    ASSERT_EQ(buffer.period_count, 8u);

    stats.recordCycle(0.004, cycle(0, 0.0004));
    stats.recordCycle(0.006, cycle(0, 0.0006));
    stats.snapshotRawAndReset(buffer);
    ASSERT_EQ(buffer.period_count, 2u);
    const auto report = ServoTimingStats::finalizeReport(buffer);
    EXPECT_DOUBLE_EQ(report.period_min_s, 0.004);
    EXPECT_DOUBLE_EQ(report.period_max_s, 0.006);
    EXPECT_EQ(report.cycles, 2u);
}

TEST(ServoTimingStats, PreallocatedReportBuffersTransferByIndex)
{
    constexpr std::size_t kBuffers = 3;
    using Index = std::uint8_t;
    std::array<ServoTimingStats::RawReport, kBuffers> buffers{};
    boost::lockfree::spsc_queue<Index, boost::lockfree::capacity<kBuffers>> free;
    boost::lockfree::spsc_queue<Index, boost::lockfree::capacity<kBuffers>> ready;
    for (std::size_t i = 0; i < kBuffers; ++i) {
        ASSERT_TRUE(free.push(static_cast<Index>(i)));
    }

    ServoTimingStats stats(8, 0.005);
    stats.recordCycle(0.005, cycle(0, 0.0005));
    Index producer_index = 0;
    ASSERT_TRUE(free.pop(producer_index));
    stats.snapshotRawAndReset(buffers[producer_index]);
    ASSERT_TRUE(ready.push(producer_index));

    Index consumer_index = 0;
    ASSERT_TRUE(ready.pop(consumer_index));
    const auto report =
        ServoTimingStats::finalizeReport(buffers[consumer_index]);
    EXPECT_EQ(report.cycles, 1u);
    EXPECT_DOUBLE_EQ(report.period_mean_s, 0.005);
    EXPECT_TRUE(free.push(consumer_index));
    EXPECT_EQ(free.read_available(), kBuffers);
    EXPECT_EQ(sizeof(Index), 1u);
}

TEST(ServoTimingStats, ReportBufferPoolExhaustionDropsAndResetsWindow)
{
    constexpr std::size_t kBuffers = 3;
    using Index = std::uint8_t;
    std::array<ServoTimingStats::RawReport, kBuffers> buffers{};
    boost::lockfree::spsc_queue<Index, boost::lockfree::capacity<kBuffers>> free;
    boost::lockfree::spsc_queue<Index, boost::lockfree::capacity<kBuffers>> ready;
    for (std::size_t i = 0; i < kBuffers; ++i) {
        ASSERT_TRUE(free.push(static_cast<Index>(i)));
    }

    ServoTimingStats stats(8, 0.005);
    for (std::size_t i = 0; i < kBuffers; ++i) {
        stats.recordCycle(0.005, cycle(0, 0.0005));
        Index index = 0;
        ASSERT_TRUE(free.pop(index));
        stats.snapshotRawAndReset(buffers[index]);
        ASSERT_TRUE(ready.push(index));
    }
    Index unavailable = 0;
    EXPECT_FALSE(free.pop(unavailable));
    stats.recordCycle(0.006, cycle(0, 0.0006));
    stats.discardAndReset();
    EXPECT_EQ(stats.cycleCount(), 0u);

    for (int round = 0; round < 100; ++round) {
        Index index = 0;
        ASSERT_TRUE(ready.pop(index));
        EXPECT_EQ(ServoTimingStats::finalizeReport(buffers[index]).cycles, 1u);
        ASSERT_TRUE(free.push(index));
        ASSERT_TRUE(free.pop(index));
        stats.recordCycle(0.005, cycle(0, 0.0005));
        stats.snapshotRawAndReset(buffers[index]);
        ASSERT_TRUE(ready.push(index));
    }
}

TEST(TelemetryFileUtils, MissingAndRegularFilesAreRemovable)
{
    const auto base = std::filesystem::temp_directory_path() /
                      "aubo_telemetry_file_utils_test";
    std::filesystem::remove_all(base);
    std::filesystem::create_directories(base);
    const auto file = base / "capture.csv";
    std::error_code error;

    EXPECT_TRUE(removeTelemetryFileIfExists(file.string(), error));
    {
        std::ofstream stream(file);
        ASSERT_TRUE(stream.is_open());
        stream << "data\n";
    }
    EXPECT_TRUE(removeTelemetryFileIfExists(file.string(), error));
    EXPECT_FALSE(std::filesystem::exists(file));
    std::filesystem::remove_all(base);
}

TEST(TelemetryFileUtils, RealRemovalErrorIsReported)
{
    const auto base = std::filesystem::temp_directory_path() /
                      "aubo_telemetry_file_utils_error_test";
    std::filesystem::remove_all(base);
    const auto nonempty_directory = base / "capture.csv";
    std::filesystem::create_directories(nonempty_directory);
    {
        std::ofstream child(nonempty_directory / "child");
        ASSERT_TRUE(child.is_open());
    }
    std::error_code error;
    EXPECT_FALSE(
        removeTelemetryFileIfExists(nonempty_directory.string(), error));
    EXPECT_TRUE(static_cast<bool>(error));
    EXPECT_TRUE(std::filesystem::exists(nonempty_directory));
    std::filesystem::remove_all(base);
}

TEST(TelemetryFileUtils, EmptyDirectoryIsNotTreatedAsTelemetryFile)
{
    const auto directory = std::filesystem::temp_directory_path() /
                           "aubo_telemetry_empty_directory_test";
    std::filesystem::remove_all(directory);
    std::filesystem::create_directories(directory);
    std::error_code error;
    EXPECT_FALSE(removeTelemetryFileIfExists(directory.string(), error));
    EXPECT_EQ(error, std::make_error_code(std::errc::invalid_argument));
    EXPECT_TRUE(std::filesystem::is_directory(directory));
    std::filesystem::remove_all(directory);
}

int main(int argc, char **argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
