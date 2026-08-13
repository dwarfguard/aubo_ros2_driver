#ifndef AUBO_HARDWARE_INTERFACE_H
#define AUBO_HARDWARE_INTERFACE_H

// System
#include <memory>
#include <string>
#include <vector>
#include <limits>

#include <algorithm>
#include <array>
#include <utility>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <shared_mutex>
#include <atomic>
#include <cstdint>
#include <fstream>

#include <boost/lockfree/spsc_queue.hpp>

// ros2_control hardware_interface
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/visibility_control.h"

// ROS
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

// ServoJ timing diagnostics (Phase 2A instrumentation)
#include "servo_timing_stats.h"
#include "rtde_delivery_stats.h"
#include "rtde_state_validation.h"
#include "rtde_state_watchdog.h"

#include <aubo_dashboard_msgs/msg/robot_mode.h>
#include <aubo_msgs/msg/driver_health.hpp>

#include <aubo/robot/robot_state.h>
#include "aubo_sdk/rtde.h"
#include "aubo_sdk/rpc.h"
#include "serviceinterface.h"
#include "thread"

using namespace arcs::common_interface;
using namespace arcs::aubo_sdk;
using RtdeRecipeMap =
    std::unordered_map<int, arcs::common_interface::RtdeRecipe>;

namespace aubo_driver {
class AuboHardwareInterface;

struct RtdeCallbackContext
{
    std::mutex mutex;
    std::condition_variable cv;
    AuboHardwareInterface *hardware{ nullptr };
    std::size_t in_flight{ 0 };
    bool enabled{ false };
};

class AuboHardwareInterface : public hardware_interface::SystemInterface
{
public:
    RCLCPP_SHARED_PTR_DEFINITIONS(AuboHardwareInterface);
    virtual ~AuboHardwareInterface();

    bool OnActive();
    hardware_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State &previous_state);
    hardware_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State &previous_state);
    hardware_interface::CallbackReturn on_init(
        const hardware_interface::HardwareInfo &system_info) final;
    std::vector<hardware_interface::StateInterface> export_state_interfaces()
        final;

    std::vector<hardware_interface::CommandInterface>
    export_command_interfaces() final;

    hardware_interface::return_type perform_command_mode_switch(
        const std::vector<std::string> &start_interfaces,
        const std::vector<std::string> &stop_interfaces) final;

    hardware_interface::return_type read(const rclcpp::Time &time,
                                         const rclcpp::Duration &period) final;
    hardware_interface::return_type write(const rclcpp::Time &time,
                                          const rclcpp::Duration &period) final;

    void readActualQ();

    bool setInput(RtdeClientPtr cli);

    bool isServoModeStart();

    bool ServoModeStart();

    int startServoMode();

    int stopServoMode();

    ServojCallResult Servoj(const std::array<double, 6> joint_position_command);

    bool configSubscribe(RtdeClientPtr cli);

private:
    enum class DriverHealthState : std::uint8_t
    {
        Starting = aubo_msgs::msg::DriverHealth::STARTING,
        Ready = aubo_msgs::msg::DriverHealth::READY,
        Faulted = aubo_msgs::msg::DriverHealth::FAULTED,
        Inactive = aubo_msgs::msg::DriverHealth::INACTIVE
    };

    enum class DriverFault : std::uint16_t
    {
        None = aubo_msgs::msg::DriverHealth::FAULT_NONE,
        RtdeStale = aubo_msgs::msg::DriverHealth::FAULT_RTDE_STALE,
        RtdeMalformedPosition =
            aubo_msgs::msg::DriverHealth::FAULT_RTDE_MALFORMED_POSITION,
        RtdeMalformedVelocity =
            aubo_msgs::msg::DriverHealth::FAULT_RTDE_MALFORMED_VELOCITY,
        RtdeParserException =
            aubo_msgs::msg::DriverHealth::FAULT_RTDE_PARSER_EXCEPTION,
        ServojTiming = aubo_msgs::msg::DriverHealth::FAULT_SERVOJ_TIMING,
        ServojQueueFull = aubo_msgs::msg::DriverHealth::FAULT_SERVOJ_QUEUE_FULL,
        DiagnosticsHandoff =
            aubo_msgs::msg::DriverHealth::FAULT_DIAGNOSTICS_HANDOFF,
        RobotMode = aubo_msgs::msg::DriverHealth::FAULT_ROBOT_MODE,
        ServojException = aubo_msgs::msg::DriverHealth::FAULT_SERVOJ_EXCEPTION,
        ServojReturnCode =
            aubo_msgs::msg::DriverHealth::FAULT_SERVOJ_RETURN_CODE,
        Startup = aubo_msgs::msg::DriverHealth::FAULT_STARTUP
    };

    std::shared_ptr<RpcClient> rpc_client_{ nullptr };
    std::shared_ptr<RtdeClient> rtde_client_{ nullptr };
    int rtde_state_topic_{ -1 };
    std::shared_ptr<RtdeCallbackContext> rtde_callback_context_;
    MotionControlPtr motion_control_{ nullptr };
    std::vector<std::string> joint_names_;
    std::mutex rtde_mtx_;
    std::string robot_ip_;
    std::string robot_name_;

    std::array<double, 6> aubo_position_commands_;
    std::array<double, 6> aubo_velocity_commands_;
    double speed_scaling_combined_;
    bool controllers_initialized_;
    bool servo_mode_start_{ false };
    static constexpr std::uint64_t kWriteEnabledBit = std::uint64_t{ 1 } << 63;
    static constexpr std::uint64_t kWriteCountMask = ~kWriteEnabledBit;
    std::atomic<std::uint64_t> write_state_{ 0 };
    std::shared_mutex motion_gate_mutex_;
    std::vector<double> servoj_trajectory_{ std::vector<double>(6, 0.0) };
    bool initialized_;

    std::atomic<bool> robot_program_running_;
    std::atomic<bool> controller_reset_necessary_{ false };
    //    uint32_t runtime_state_;
    std::atomic<bool> position_controller_running_;
    std::atomic<bool> velocity_controller_running_;
    std::atomic<bool> joint_forward_controller_running_;
    std::atomic<bool> cartesian_forward_controller_running_;
    std::atomic<bool> twist_controller_running_;
    std::atomic<bool> pose_controller_running_;

    // topic1
    int line_{ -1 };
    std::vector<double> actual_q_{ std::vector<double>(6, 0) };
    std::vector<double> joint_velocity_{ std::vector<double>(6, 0) };
    std::array<double, 6> actual_q_copy_;
    std::array<double, 6> joint_velocity_copy_;
    std::vector<double> actual_qd_{ std::vector<double>(6, 0) };
    std::vector<double> target_q_{ std::vector<double>(6, 0) };
    std::vector<double> target_qd_{ std::vector<double>(6, 0) };

    // RTDE source delivery health. The requested rate and source-age budget are
    // configured through
    // the hardware description and prevents ros2_control's cached read loop
    // from presenting repeated old values as live joint feedback.
    int rtde_state_rate_{ 200 };
    double rtde_state_max_age_{ 0.05 };
    RtdeStateWatchdog rtde_state_watchdog_{ std::chrono::milliseconds(50) };
    RtdeDeliveryStats rtde_delivery_stats_;
    std::mutex rtde_stats_mtx_;
    std::atomic<std::uint64_t> rtde_source_sequence_{ 0 };
    std::atomic<std::uint64_t> activation_sequence_{ 0 };
    std::atomic<std::int64_t> rtde_valid_sample_time_ns_{
        std::numeric_limits<std::int64_t>::min() };
    std::atomic<std::int64_t> rtde_max_source_age_ns_{ 0 };
    std::atomic<bool> rtde_state_monitoring_{ false };
    std::atomic<DriverHealthState> driver_health_state_{
        DriverHealthState::Inactive };
    std::atomic<DriverFault> driver_fault_{ DriverFault::None };
    RtdeDeliveryStats::Snapshot rtde_fault_snapshot_;
    std::atomic<bool> rtde_fault_snapshot_pending_{ false };

    std::vector<double> actual_current_{ std::vector<double>(6, 0.1) };
    std::vector<double> actual_current_e{ std::vector<double>(6, 0) };
    std::vector<double> actual_TCP_pose_{ std::vector<double>(6, 0.) };
    std::vector<double> actual_TCP_speed_{ std::vector<double>(6, 0.) };
    std::vector<double> actual_TCP_force_{ std::vector<double>(6, 0.) };
    std::vector<double> target_TCP_pose_{ std::vector<double>(6, 0.) };
    std::vector<double> target_TCP_speed_{ std::vector<double>(6, 0.) };

    RobotModeType robot_mode_ = RobotModeType::NoController;
    SafetyModeType safety_mode_ = SafetyModeType::Normal;
    RuntimeState runtime_state_ = RuntimeState::Stopped;
    RobotModeType robot_mode_copy_ = RobotModeType::NoController;
    SafetyModeType safety_mode_copy_ = SafetyModeType::Normal;

    // --- ServoJ timing (Phase 2A) --------------------------------------------
    // ServoJ interpolation time `t`, parsed from the `servoj_time` hardware
    // parameter in on_init().  Passed to servoJoint() and used as the reference
    // for the timing-mismatch guard.  Default matches the 125 Hz control loop.
    double servoj_time_{ 0.008 };

    // Fixed ServoJ parameters.  Named constexpr so they are reviewable but NOT
    // tuned this phase (remediation plan section 4 forbids touching lookahead /
    // gain before timing is matched and measured).
    static constexpr double kServojAcc = 0.2;       // rad/s^2
    static constexpr double kServojVel = 0.2;       // rad/s
    static constexpr double kServojLookahead = 0.1; // s
    static constexpr int kServojGain = 200;

    // Bounded queue-full policy (remediation plan section 7 "Queue-full
    // Policy").  On AUBO_QUEUE_FULL the command is retried at most this many
    // times and then dropped; the next control cycle resends a fresher command
    // (nothing stale is buffered).  Default 0 means the RT write thread never
    // sleeps on back-pressure — the unbounded blocking retry was the dominant
    // timing disturbance in the 2026-07-24 matched-timing trials.
    static constexpr int kServojMaxQueueFullRetries = 0;
    static constexpr int kServojQueueFullRetrySleepMs = 5;
    // Sentinel return_code recorded for a cycle where Servoj() threw (finding
    // 2.3); distinct from any real SDK code so an exception row is unambiguous
    // even without the CSV `exc` column.  Not an SDK value.
    static constexpr int kServojExceptionRc = -1000;

    // Timing/return-code accumulator; reported ~every report_window_cycles_.
    ServoTimingStats timing_stats_{ 2048 };
    std::size_t report_window_cycles_{ 250 }; // ~2 s at servoj_time_ = 8 ms

    // Timing-mismatch guard state.
    int mismatch_streak_{ 0 };
    // Consecutive control cycles whose command was dropped because the servo
    // queue stayed full.  A sustained run latches timing_fault_latched_ (same
    // transient-tolerant pattern as mismatch_streak_).
    int queue_full_drop_streak_{ 0 };
    bool timing_fault_latched_{ false };

    // Lightweight node used solely so diagnostics reach /rosout (it is never
    // spun; log calls publish synchronously).  steady_clock_ backs the
    // throttled log macros.
    rclcpp::Node::SharedPtr diag_node_;
    rclcpp::Publisher<aubo_msgs::msg::DriverHealth>::SharedPtr
        driver_health_pub_;
    std::atomic<std::uint64_t> driver_health_status_sequence_{ 0 };
    std::thread health_worker_;
    std::mutex health_mtx_;
    std::condition_variable health_cv_;
    bool health_worker_stop_{ false };
    std::atomic<bool> health_publish_requested_{ false };
    rclcpp::Clock steady_clock_{ RCL_STEADY_TIME };

    // Off-RT diagnostics worker.  RawReport storage is preallocated before the
    // RT loop starts; the two SPSC queues transfer byte-sized buffer indices,
    // never the ~33 KiB reports themselves.  The RT producer consumes a free
    // index and publishes it as ready; the worker finalizes the report and
    // returns the index.  diag_mtx_/diag_cv_ carry only the shutdown signal.
    static constexpr std::size_t kReportBufferCount = 3;
    using ReportBufferIndex = std::uint8_t;
    std::thread diag_worker_;
    std::mutex diag_mtx_;
    std::condition_variable diag_cv_;
    bool diag_worker_stop_{ false };
    std::array<ServoTimingStats::RawReport, kReportBufferCount> report_buffers_{};
    boost::lockfree::spsc_queue<ReportBufferIndex,
                                boost::lockfree::capacity<kReportBufferCount>>
        free_report_buffers_;
    boost::lockfree::spsc_queue<ReportBufferIndex,
                                boost::lockfree::capacity<kReportBufferCount>>
        ready_report_buffers_;
    std::atomic<std::size_t> report_dropped_{ 0 }; // reports lost if worker stalls
    std::atomic<bool> report_handoff_fault_{ false };

    // Full-rate per-ServoJ-call telemetry (remediation plan Phase 2A / finding
    // 2.1).  Opt-in via the AUBO_SERVOJ_TELEMETRY_CSV environment variable (or a
    // `servoj_telemetry_csv` hardware parameter); disabled by default so nothing
    // is captured and no file is written.  write() (the RT producer) pushes one
    // POD sample per cycle into a wait-free single-producer/single-consumer ring
    // (boost::lockfree::spsc_queue): the push is lock-free and never blocks the
    // control loop.  When the ring is full (worker starved) the sample is
    // dropped and counted instead.  The diagnostics worker (sole consumer)
    // drains the ring and appends CSV rows off the RT thread.
    static constexpr std::size_t kSampleBufCap = 4096;
    std::string telemetry_csv_path_;
    bool telemetry_enabled_{ false };
    // Producer = RT write() thread, consumer = diag worker.  Fixed capacity =>
    // all storage is preallocated; push()/pop() never allocate.
    boost::lockfree::spsc_queue<ServojSample,
                                boost::lockfree::capacity<kSampleBufCap>>
        sample_queue_;
    std::atomic<std::size_t> sample_dropped_{ 0 }; // producer ++, consumer reads
    std::uint64_t sample_seq_{ 0 };                // producer-only (finding 2.5)
    // CSV sink lifecycle (finding 2.4 + follow-up durability).  Capture is
    // written to `<path>.partial`, opened + header-verified at activation
    // (fail-fast); the worker is the sole writer afterwards.  On a clean stop
    // with zero drops the worker atomically renames `.partial` -> the requested
    // path, so the requested file existing is proof of a complete, valid trail.
    // Any write failure or dropped sample latches telemetry_error_ and suppresses
    // the rename, leaving only `.partial` — a durable "incomplete" signal that
    // needs nothing new written to the (possibly full) filesystem.  Control is
    // never affected.
    std::ofstream telemetry_csv_;
    std::atomic<bool> telemetry_error_{ false };

    bool openTelemetrySink(); // returns false if the CSV cannot be initialised
    void abortActivation();
    bool cleanupRobotConnection();
    void setWritesEnabled(bool enabled);
    bool tryEnterWrite();
    bool waitForWritesToFinish();
    void latchDriverFault(DriverFault fault);
    void publishDriverHealth();
    static const char *driverFaultReason(DriverFault fault);
    bool startHealthWorker();
    void stopHealthWorker();
    void requestHealthPublish();
    void failHealthWorker(const char *reason);

    bool startDiagWorker();
    bool stopDiagWorker();
    void diagWorkerLoop();
};
} // namespace aubo_driver

#endif
