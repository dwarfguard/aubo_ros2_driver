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
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>

namespace aubo_driver {

// Outcome of a single Servoj() invocation (one ros2_control write cycle).
struct ServojCallResult {
    int return_code{ 0 };           // final SDK servoJoint() code for the cycle
    int queue_full_retries{ 0 };    // count of rc == AUBO_QUEUE_FULL(2) retries
    double rpc_duration_s{ 0.0 };   // duration of the final servoJoint() RPC only
    double total_duration_s{ 0.0 }; // whole Servoj(): mode-check RPCs + retries
    bool queue_full_encountered{ false }; // >=1 attempt hit AUBO_QUEUE_FULL(2)
    bool queue_full_dropped{ false };     // gave up still-full; command not sent
};

// Fixed-capacity accumulator.  All storage is allocated at construction; the
// hot path (recordCycle/recordException) performs no allocation.  Percentiles
// are computed at report time (~0.5 Hz) by sorting a preallocated scratch copy.
class ServoTimingStats
{
public:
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

    explicit ServoTimingStats(std::size_t window_capacity = 2048,
                              double nominal_period_s = 0.005,
                              double late_factor = 1.25)
        : periods_(window_capacity ? window_capacity : 1),
          rpc_(window_capacity ? window_capacity : 1),
          scratch_(window_capacity ? window_capacity : 1),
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

    Report snapshotAndReset()
    {
        Report rep;
        rep.cycles = cycles_;

        periods_.copySorted(scratch_);
        if (!scratch_.empty()) {
            rep.period_min_s = scratch_.front();
            rep.period_max_s = scratch_.back();
            rep.period_mean_s =
                std::accumulate(scratch_.begin(), scratch_.end(), 0.0) /
                static_cast<double>(scratch_.size());
            rep.period_p95_s = percentile(scratch_, 95.0);
            rep.period_p99_s = percentile(scratch_, 99.0);
        }

        rpc_.copySorted(scratch_);
        if (!scratch_.empty()) {
            rep.rpc_min_s = scratch_.front();
            rep.rpc_max_s = scratch_.back();
            rep.rpc_mean_s =
                std::accumulate(scratch_.begin(), scratch_.end(), 0.0) /
                static_cast<double>(scratch_.size());
            rep.rpc_p95_s = percentile(scratch_, 95.0);
        }

        rep.total_mean_s =
            cycles_ ? total_sum_s_ / static_cast<double>(cycles_) : 0.0;
        rep.total_max_s = total_max_s_;

        rep.late_cycles = late_cycles_;
        rep.max_consecutive_late = max_consecutive_late_;
        rep.current_consecutive_late = current_consecutive_late_;

        rep.queue_full_events = queue_full_events_;
        rep.queue_full_retries = queue_full_retries_;
        rep.queue_full_blocked_s = queue_full_blocked_s_;
        rep.queue_full_drops = queue_full_drops_;
        rep.max_consecutive_queue_full = max_consecutive_queue_full_;

        rep.rc_ok = rc_ok_;
        rep.rc_busy = rc_busy_;
        rep.rc_bad_state = rc_bad_state_;
        rep.rc_invl_arg = rc_invl_arg_;
        rep.rc_request_ignore = rc_request_ignore_;
        rep.rc_other = rc_other_;
        rep.last_other_rc = last_other_rc_;
        rep.exceptions = exceptions_;

        reset();
        return rep;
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
        // Copy the retained window into `out` and sort it ascending.
        void copySorted(std::vector<double> &out) const
        {
            out.clear();
            const std::size_t start = (size_ < cap_) ? 0 : head_;
            for (std::size_t i = 0; i < size_; ++i) {
                out.push_back(buf_[(start + i) % cap_]);
            }
            std::sort(out.begin(), out.end());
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

    RingBuffer periods_;
    RingBuffer rpc_;
    std::vector<double> scratch_;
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
