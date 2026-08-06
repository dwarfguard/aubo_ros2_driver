#ifndef AUBO_DRIVER_SERVO_TIMING_STATS_H
#define AUBO_DRIVER_SERVO_TIMING_STATS_H

// Standalone timing/diagnostics accumulator for the ServoJ streaming path.
//
// Deliberately free of ROS and Aubo-SDK includes so it can be unit-tested in
// isolation (see test/test_servo_timing_stats.cpp).  The hardware interface
// feeds one ServojCallResult per ros2_control write cycle via recordCycle() and
// emits a formatted key=value report line roughly every couple of seconds; that
// line is what lands on /rosout and, from there, in the diagnostic bags the
// Phase 0 analyzer reads.
//
// Phase 2A intent: measure, do not tune.  Nothing here changes robot motion.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <numeric>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace aubo_driver {

// Outcome of a single Servoj() invocation (one ros2_control write cycle).
struct ServojCallResult {
    int return_code{ 0 };           // final SDK servoJoint() code for the cycle
    int queue_full_retries{ 0 };    // count of rc == AUBO_QUEUE_FULL(2) retries
    double rpc_duration_s{ 0.0 };   // duration of the final servoJoint() RPC only
    double total_duration_s{ 0.0 }; // whole Servoj(): mode-check RPCs + retries
    double rpc_call_wall_s{ 0.0 };  // steady-clock epoch-s at the final servoJoint() attempt
    double rpc_call_ros_s{ 0.0 };   // system/ROS epoch-s at the final servoJoint() attempt
    bool queue_full_encountered{ false }; // >=1 attempt hit AUBO_QUEUE_FULL(2)
    bool queue_full_dropped{ false };     // gave up still-full; command not sent
    bool servoj_exception{ false };       // Servoj() hit an exception this cycle (finding 2.3)
};

// Timestamp and invoke exactly one servoJoint() attempt.  Physical hardware
// runs use ROS system time (use_sim_time=false), whose epoch matches
// system_clock.  The adjacent steady timestamp is retained for cadence and RPC
// duration measurements.  Duration is recorded even when the SDK call throws.
template <typename Call>
int invokeTimedServoJoint(Call &&call, ServojCallResult &result)
{
    const auto ros_call = std::chrono::system_clock::now();
    const auto steady_call = std::chrono::steady_clock::now();
    result.rpc_call_ros_s =
        std::chrono::duration<double>(ros_call.time_since_epoch()).count();
    result.rpc_call_wall_s =
        std::chrono::duration<double>(steady_call.time_since_epoch()).count();
    try {
        const int rc = std::forward<Call>(call)();
        result.rpc_duration_s =
            std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                          steady_call)
                .count();
        return rc;
    } catch (...) {
        result.rpc_duration_s =
            std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                          steady_call)
                .count();
        throw;
    }
}

// One full-rate per-ServoJ-call telemetry sample (remediation plan Phase 2A /
// finding 2.1).  Captured on the control thread for every write() cycle when
// telemetry is enabled, then written to CSV off the RT thread.  POD so it is
// cheap to copy through the sample buffer.  Kept here (ROS/SDK-free) so the CSV
// formatting is unit-testable in isolation.
struct ServojSample {
    std::uint64_t seq{ 0 };       // monotonic per-cycle counter; gaps reveal drops (finding 2.5)
    double t_ros_s{ 0.0 };        // ROS time of the write() cycle (control-cycle stamp)
    double t_wall_s{ 0.0 };       // monotonic steady-clock time of the actual servoJoint() call
    double t_call_ros_s{ 0.0 };   // servoJoint() call boundary in the ROS/feedback clock domain
    double cmd[6]{ 0, 0, 0, 0, 0, 0 }; // commanded joint positions (rad)
    double servoj_t_s{ 0.0 };     // `t` passed to servoJoint() this cycle
    double rpc_duration_s{ 0.0 }; // final servoJoint() RPC duration
    int return_code{ 0 };         // final SDK servoJoint() code
    int queue_full_retries{ 0 };
    bool queue_full_dropped{ false };
    bool servoj_exception{ false }; // this cycle's Servoj() failed (finding 2.3)
};

// CSV header matching formatServojSampleRow() column order.  `seq` is first so a
// gap in a monotonically increasing first column proves missing samples without
// consulting /rosout (finding 2.5); `exc` marks exception cycles (finding 2.3).
inline std::string servojSampleCsvHeader()
{
    return "seq,t_ros_s,t_wall_s,t_call_ros_s,cmd0,cmd1,cmd2,cmd3,cmd4,cmd5,"
           "servoj_t_s,rpc_ms,rc,qf_retries,dropped,exc";
}

// One CSV row for a sample.  Timestamps/positions at full precision; rpc in ms.
// t_wall_s is monotonic (steady-clock, for intervals); t_call_ros_s is the same
// call boundary expressed in the ROS/feedback clock domain (for correlation).
inline std::string formatServojSampleRow(const ServojSample &s)
{
    std::ostringstream o;
    o << s.seq << ',';
    o << std::fixed << std::setprecision(9) << s.t_ros_s << ',' << s.t_wall_s
      << ',' << s.t_call_ros_s;
    for (double c : s.cmd) {
        o << ',' << c;
    }
    o << ',' << s.servoj_t_s;
    o << std::setprecision(4) << ',' << (s.rpc_duration_s * 1000.0);
    o << ',' << s.return_code << ',' << s.queue_full_retries << ','
      << (s.queue_full_dropped ? 1 : 0) << ',' << (s.servoj_exception ? 1 : 0);
    return o.str();
}

// Fixed-capacity accumulator.  All storage is allocated at construction; the
// hot path (recordCycle/recordException) performs no allocation.  Percentiles
// are computed at report time (~0.5 Hz) by sorting a preallocated scratch copy.
class ServoTimingStats
{
public:
    // Upper bound on the retained timing window.  RawReport carries the window
    // in a fixed preallocated buffer; the ctor clamps requested capacity to it.
    static constexpr std::size_t kMaxWindow = 2048;

    struct Report
    {
        std::size_t cycles{ 0 };
        // Measured ros2_control period (seconds).
        double period_min_s{ 0.0 };
        double period_mean_s{ 0.0 };
        double period_max_s{ 0.0 };
        double period_p95_s{ 0.0 };
        double period_p99_s{ 0.0 };
        // servoJoint() RPC duration (seconds), final call of each cycle.
        double rpc_min_s{ 0.0 };
        double rpc_mean_s{ 0.0 };
        double rpc_max_s{ 0.0 };
        double rpc_p95_s{ 0.0 };
        // Whole-Servoj() duration (seconds).
        double total_mean_s{ 0.0 };
        double total_max_s{ 0.0 };
        // Late-cycle tracking (period > nominal * late_factor).
        std::size_t late_cycles{ 0 };
        std::size_t max_consecutive_late{ 0 };
        std::size_t current_consecutive_late{ 0 };
        // Queue-full tracking.
        std::size_t queue_full_events{ 0 };  // cycles that hit AUBO_QUEUE_FULL
        std::size_t queue_full_retries{ 0 }; // total bounded retries summed
        double queue_full_blocked_s{ 0.0 };  // wall time in cycles that retried
        std::size_t queue_full_drops{ 0 };   // cycles that dropped the command
        std::size_t max_consecutive_queue_full{ 0 }; // longest dropped-cycle run
        // servoJoint() return codes.
        std::size_t rc_ok{ 0 };
        std::size_t rc_busy{ 0 };          // 3  AUBO_BUSY
        std::size_t rc_bad_state{ 0 };     // -1 AUBO_BAD_STATE
        std::size_t rc_invl_arg{ 0 };      // -5 AUBO_INVL_ARGUMENT
        std::size_t rc_request_ignore{ 0 };// -13 AUBO_REQUEST_IGNORE
        std::size_t rc_other{ 0 };
        int last_other_rc{ 0 };
        // Swallowed Servoj() exceptions.
        std::size_t exceptions{ 0 };
    };

    // Sort-free snapshot produced on the RT (control) thread: it copies the raw
    // timing windows and every scalar counter, then resets, doing NO sorting.
    // The expensive sort + percentile computation happens in finalizeReport()
    // on the diagnostics worker.  Buffers are initialized before activation and
    // ownership moves through byte-sized indices, not RawReport copies.
    struct RawReport
    {
        std::size_t cycles{ 0 };
        std::size_t period_count{ 0 };
        std::size_t rpc_count{ 0 };
        // Value-initialized once before RT use. snapshotRawAndReset() fills only
        // [0, *_count); the defined tail makes buffer reuse and any incidental
        // whole-object copy safe.
        double periods[kMaxWindow]{};      // unsorted; [0, period_count)
        double rpc[kMaxWindow]{};          // unsorted; [0, rpc_count)
        double total_mean_s{ 0.0 };
        double total_max_s{ 0.0 };
        std::size_t late_cycles{ 0 };
        std::size_t max_consecutive_late{ 0 };
        std::size_t current_consecutive_late{ 0 };
        std::size_t queue_full_events{ 0 };
        std::size_t queue_full_retries{ 0 };
        double queue_full_blocked_s{ 0.0 };
        std::size_t queue_full_drops{ 0 };
        std::size_t max_consecutive_queue_full{ 0 };
        std::size_t rc_ok{ 0 };
        std::size_t rc_busy{ 0 };
        std::size_t rc_bad_state{ 0 };
        std::size_t rc_invl_arg{ 0 };
        std::size_t rc_request_ignore{ 0 };
        std::size_t rc_other{ 0 };
        int last_other_rc{ 0 };
        std::size_t exceptions{ 0 };
    };

    explicit ServoTimingStats(std::size_t window_capacity = 2048,
                              double nominal_period_s = 0.008,
                              double late_factor = 1.25)
        : periods_(clampCap(window_capacity)),
          rpc_(clampCap(window_capacity)),
          nominal_period_s_(nominal_period_s),
          late_factor_(late_factor)
    {
    }

    void setNominalPeriod(double s) { nominal_period_s_ = s; }

    // One completed control cycle whose Servoj() returned `r`.
    void recordCycle(double period_s, const ServojCallResult &r)
    {
        pushPeriod(period_s);
        rpc_.push(r.rpc_duration_s);

        total_sum_s_ += r.total_duration_s;
        if (r.total_duration_s > total_max_s_) {
            total_max_s_ = r.total_duration_s;
        }

        if (r.queue_full_encountered) {
            ++queue_full_events_;
            queue_full_retries_ +=
                static_cast<std::size_t>(r.queue_full_retries);
        }
        if (r.queue_full_retries > 0) {
            queue_full_blocked_s_ += r.total_duration_s;
        }
        if (r.queue_full_dropped) {
            ++queue_full_drops_;
            ++current_consecutive_queue_full_;
            if (current_consecutive_queue_full_ > max_consecutive_queue_full_) {
                max_consecutive_queue_full_ = current_consecutive_queue_full_;
            }
        } else {
            current_consecutive_queue_full_ = 0;
        }

        switch (r.return_code) {
        case 0:   ++rc_ok_; break;
        case 2:   break; // AUBO_QUEUE_FULL: accounted via queue_full_* above
        case 3:   ++rc_busy_; break;
        case -1:  ++rc_bad_state_; break;
        case -5:  ++rc_invl_arg_; break;
        case -13: ++rc_request_ignore_; break;
        default:  ++rc_other_; last_other_rc_ = r.return_code; break;
        }
    }

    // A control cycle whose Servoj() threw (no RPC outcome for this cycle).
    void recordException(double period_s)
    {
        pushPeriod(period_s);
        ++exceptions_;
    }

    std::size_t cycleCount() const { return cycles_; }

    // Mean measured period over the most recent `last_n` cycles (or fewer if
    // that many have not yet been recorded).  Used for the timing-mismatch
    // guard in the hardware interface.
    double rollingMeanPeriod(std::size_t last_n) const
    {
        return periods_.meanLast(last_n);
    }

    // RT-thread snapshot: copies the raw window + scalars into `out` and resets.
    // No sorting, no allocation — cheap and bounded so it does not perturb the
    // control loop.  The worker turns `out` into a Report via finalizeReport().
    void snapshotRawAndReset(RawReport &out)
    {
        out.cycles = cycles_;
        out.period_count = periods_.copyRawTo(out.periods, kMaxWindow);
        out.rpc_count = rpc_.copyRawTo(out.rpc, kMaxWindow);

        out.total_mean_s =
            cycles_ ? total_sum_s_ / static_cast<double>(cycles_) : 0.0;
        out.total_max_s = total_max_s_;

        out.late_cycles = late_cycles_;
        out.max_consecutive_late = max_consecutive_late_;
        out.current_consecutive_late = current_consecutive_late_;

        out.queue_full_events = queue_full_events_;
        out.queue_full_retries = queue_full_retries_;
        out.queue_full_blocked_s = queue_full_blocked_s_;
        out.queue_full_drops = queue_full_drops_;
        out.max_consecutive_queue_full = max_consecutive_queue_full_;

        out.rc_ok = rc_ok_;
        out.rc_busy = rc_busy_;
        out.rc_bad_state = rc_bad_state_;
        out.rc_invl_arg = rc_invl_arg_;
        out.rc_request_ignore = rc_request_ignore_;
        out.rc_other = rc_other_;
        out.last_other_rc = last_other_rc_;
        out.exceptions = exceptions_;

        reset();
    }

    // Drop the current report window when the off-RT worker owns every
    // preallocated report buffer.  This is scalar/ring-index reset work only;
    // the caller separately counts the lost report.
    void discardAndReset() { reset(); }

    // Worker-thread finalization: sorts copies of the raw windows and computes
    // min/mean/max/percentiles.  Runs off the RT thread, so allocation and
    // sorting here are fine.
    static Report finalizeReport(const RawReport &raw)
    {
        Report rep;
        rep.cycles = raw.cycles;

        std::vector<double> p(raw.periods, raw.periods + raw.period_count);
        std::sort(p.begin(), p.end());
        if (!p.empty()) {
            rep.period_min_s = p.front();
            rep.period_max_s = p.back();
            rep.period_mean_s =
                std::accumulate(p.begin(), p.end(), 0.0) /
                static_cast<double>(p.size());
            rep.period_p95_s = percentile(p, 95.0);
            rep.period_p99_s = percentile(p, 99.0);
        }

        std::vector<double> r(raw.rpc, raw.rpc + raw.rpc_count);
        std::sort(r.begin(), r.end());
        if (!r.empty()) {
            rep.rpc_min_s = r.front();
            rep.rpc_max_s = r.back();
            rep.rpc_mean_s =
                std::accumulate(r.begin(), r.end(), 0.0) /
                static_cast<double>(r.size());
            rep.rpc_p95_s = percentile(r, 95.0);
        }

        rep.total_mean_s = raw.total_mean_s;
        rep.total_max_s = raw.total_max_s;

        rep.late_cycles = raw.late_cycles;
        rep.max_consecutive_late = raw.max_consecutive_late;
        rep.current_consecutive_late = raw.current_consecutive_late;

        rep.queue_full_events = raw.queue_full_events;
        rep.queue_full_retries = raw.queue_full_retries;
        rep.queue_full_blocked_s = raw.queue_full_blocked_s;
        rep.queue_full_drops = raw.queue_full_drops;
        rep.max_consecutive_queue_full = raw.max_consecutive_queue_full;

        rep.rc_ok = raw.rc_ok;
        rep.rc_busy = raw.rc_busy;
        rep.rc_bad_state = raw.rc_bad_state;
        rep.rc_invl_arg = raw.rc_invl_arg;
        rep.rc_request_ignore = raw.rc_request_ignore;
        rep.rc_other = raw.rc_other;
        rep.last_other_rc = raw.last_other_rc;
        rep.exceptions = raw.exceptions;

        return rep;
    }

    // Convenience for non-RT callers (tests): raw snapshot + finalize in one.
    Report snapshotAndReset()
    {
        RawReport raw;
        snapshotRawAndReset(raw);
        return finalizeReport(raw);
    }

    // Single parseable key=value line; durations reported in milliseconds.
    static std::string formatReport(const Report &r)
    {
        std::ostringstream o;
        o << "servoj_stats"
          << " cycles=" << r.cycles
          << " period_ms=min:" << ms(r.period_min_s)
          << ",mean:" << ms(r.period_mean_s)
          << ",max:" << ms(r.period_max_s)
          << ",p95:" << ms(r.period_p95_s)
          << ",p99:" << ms(r.period_p99_s)
          << " rpc_ms=min:" << ms(r.rpc_min_s)
          << ",mean:" << ms(r.rpc_mean_s)
          << ",max:" << ms(r.rpc_max_s)
          << ",p95:" << ms(r.rpc_p95_s)
          << " total_ms=mean:" << ms(r.total_mean_s)
          << ",max:" << ms(r.total_max_s)
          << " late=" << r.late_cycles
          << ",late_run_max=" << r.max_consecutive_late
          << " qf_events=" << r.queue_full_events
          << ",qf_retries=" << r.queue_full_retries
          << ",qf_blocked_ms=" << ms(r.queue_full_blocked_s)
          << ",qf_drops=" << r.queue_full_drops
          << ",qf_run_max=" << r.max_consecutive_queue_full
          << " rc=ok:" << r.rc_ok
          << ",busy:" << r.rc_busy
          << ",bad:" << r.rc_bad_state
          << ",inval:" << r.rc_invl_arg
          << ",ign:" << r.rc_request_ignore
          << ",other:" << r.rc_other
          << " last_other_rc=" << r.last_other_rc
          << " exc=" << r.exceptions;
        return o.str();
    }

private:
    // Minimal fixed-capacity ring buffer of doubles (no allocation after ctor).
    class RingBuffer
    {
    public:
        explicit RingBuffer(std::size_t cap)
            : buf_(cap ? cap : 1, 0.0), cap_(cap ? cap : 1)
        {
        }
        void push(double v)
        {
            buf_[head_] = v;
            head_ = (head_ + 1) % cap_;
            if (size_ < cap_) {
                ++size_;
            }
        }
        void clear()
        {
            head_ = 0;
            size_ = 0;
        }
        std::size_t size() const { return size_; }
        // Copy the retained window (chronological, unsorted) into a fixed buffer
        // of capacity `out_cap`; returns the number of elements written.  No
        // allocation and no sort — safe to call on the RT thread.
        std::size_t copyRawTo(double *out, std::size_t out_cap) const
        {
            const std::size_t n = std::min(size_, out_cap);
            const std::size_t start = (size_ < cap_) ? 0 : head_;
            for (std::size_t i = 0; i < n; ++i) {
                out[i] = buf_[(start + i) % cap_];
            }
            return n;
        }
        double meanLast(std::size_t n) const
        {
            if (size_ == 0) {
                return 0.0;
            }
            const std::size_t m = std::min(n, size_);
            double sum = 0.0;
            for (std::size_t i = 0; i < m; ++i) {
                const std::size_t idx = (head_ + cap_ - 1 - i) % cap_;
                sum += buf_[idx];
            }
            return sum / static_cast<double>(m);
        }

    private:
        std::vector<double> buf_;
        std::size_t cap_;
        std::size_t head_{ 0 };
        std::size_t size_{ 0 };
    };

    void pushPeriod(double period_s)
    {
        ++cycles_;
        periods_.push(period_s);

        if (period_s > nominal_period_s_ * late_factor_) {
            ++late_cycles_;
            ++current_consecutive_late_;
            if (current_consecutive_late_ > max_consecutive_late_) {
                max_consecutive_late_ = current_consecutive_late_;
            }
        } else {
            current_consecutive_late_ = 0;
        }
    }

    void reset()
    {
        periods_.clear();
        rpc_.clear();
        cycles_ = 0;
        total_sum_s_ = 0.0;
        total_max_s_ = 0.0;
        late_cycles_ = 0;
        max_consecutive_late_ = 0;
        current_consecutive_late_ = 0;
        queue_full_events_ = 0;
        queue_full_retries_ = 0;
        queue_full_blocked_s_ = 0.0;
        queue_full_drops_ = 0;
        max_consecutive_queue_full_ = 0;
        current_consecutive_queue_full_ = 0;
        rc_ok_ = 0;
        rc_busy_ = 0;
        rc_bad_state_ = 0;
        rc_invl_arg_ = 0;
        rc_request_ignore_ = 0;
        rc_other_ = 0;
        last_other_rc_ = 0;
        exceptions_ = 0;
    }

    // Nearest-rank percentile of an ascending-sorted vector; 0 if empty.
    static double percentile(const std::vector<double> &sorted, double p)
    {
        if (sorted.empty()) {
            return 0.0;
        }
        const std::size_t n = sorted.size();
        std::size_t rank =
            static_cast<std::size_t>(std::ceil(p / 100.0 * static_cast<double>(n)));
        if (rank == 0) {
            rank = 1;
        }
        if (rank > n) {
            rank = n;
        }
        return sorted[rank - 1];
    }

    static std::string ms(double s)
    {
        std::ostringstream o;
        o << std::fixed << std::setprecision(2) << (s * 1000.0);
        return o.str();
    }

    // Requested window clamped to [1, kMaxWindow] so RawReport's fixed arrays
    // can always hold a full window without truncation.
    static std::size_t clampCap(std::size_t c)
    {
        return c == 0 ? 1 : std::min(c, kMaxWindow);
    }

    RingBuffer periods_;
    RingBuffer rpc_;
    double nominal_period_s_;
    double late_factor_;

    std::size_t cycles_{ 0 };
    double total_sum_s_{ 0.0 };
    double total_max_s_{ 0.0 };
    std::size_t late_cycles_{ 0 };
    std::size_t max_consecutive_late_{ 0 };
    std::size_t current_consecutive_late_{ 0 };
    std::size_t queue_full_events_{ 0 };
    std::size_t queue_full_retries_{ 0 };
    double queue_full_blocked_s_{ 0.0 };
    std::size_t queue_full_drops_{ 0 };
    std::size_t max_consecutive_queue_full_{ 0 };
    std::size_t current_consecutive_queue_full_{ 0 };
    std::size_t rc_ok_{ 0 };
    std::size_t rc_busy_{ 0 };
    std::size_t rc_bad_state_{ 0 };
    std::size_t rc_invl_arg_{ 0 };
    std::size_t rc_request_ignore_{ 0 };
    std::size_t rc_other_{ 0 };
    int last_other_rc_{ 0 };
    std::size_t exceptions_{ 0 };
};

} // namespace aubo_driver

#endif // AUBO_DRIVER_SERVO_TIMING_STATS_H
