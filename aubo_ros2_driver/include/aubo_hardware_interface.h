#ifndef AUBO_HARDWARE_INTERFACE_H
#define AUBO_HARDWARE_INTERFACE_H

// System
#include <memory>
#include <string>
#include <vector>
#include <limits>

#include <algorithm>
#include <utility>
#include <condition_variable>
#include <deque>
#include <mutex>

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

#include <aubo_dashboard_msgs/msg/robot_mode.h>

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
class AuboHardwareInterface : public hardware_interface::SystemInterface
{
public:
    RCLCPP_SHARED_PTR_DEFINITIONS(AuboHardwareInterface);
    virtual ~AuboHardwareInterface();

    bool OnActive();
    hardware_interface::CallbackReturn on_activate(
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

    void setInput(RtdeClientPtr cli);

    bool isServoModeStart();

    bool ServoModeStart();

    int startServoMode();

    int stopServoMode();

    ServojCallResult Servoj(const std::array<double, 6> joint_position_command);

    void configSubscribe(RtdeClientPtr cli);

private:
    std::shared_ptr<RpcClient> rpc_client_{ nullptr };
    std::shared_ptr<RtdeClient> rtde_client_{ nullptr };
    std::vector<std::string> joint_names_;
    std::mutex rtde_mtx_;
    std::string robot_ip_;
    std::string robot_name_;

    std::array<double, 6> aubo_position_commands_;
    std::array<double, 6> aubo_velocity_commands_;
    double speed_scaling_combined_;
    bool controllers_initialized_;
    bool servo_mode_start_{ false };
    bool position_command_active_{ false };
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

    // --- ServoJ timing (Phase 2A) --------------------------------------------
    // ServoJ interpolation time `t`, parsed from the `servoj_time` hardware
    // parameter in on_init().  Passed to servoJoint() and used as the reference
    // for the timing-mismatch guard.  Default matches the 200 Hz control loop.
    double servoj_time_{ 0.005 };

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

    // Timing/return-code accumulator; reported ~every report_window_cycles_.
    ServoTimingStats timing_stats_{ 2048 };
    std::size_t report_window_cycles_{ 400 }; // ~2 s at servoj_time_ = 5 ms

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
    rclcpp::Clock steady_clock_{ RCL_STEADY_TIME };

    // Off-RT diagnostics worker (remediation plan Phase 2A: diagnostics must not
    // add timing load to the control thread).  write() hands the POD timing
    // Report to this worker via diag_reports_; the worker does the string
    // formatting and the /rosout publish.  The RT thread only ever does a brief
    // POD push under diag_mtx_ and a notify — never formatting or I/O.
    std::thread diag_worker_;
    std::mutex diag_mtx_;
    std::condition_variable diag_cv_;
    std::deque<ServoTimingStats::Report> diag_reports_;
    bool diag_worker_stop_{ false };
    static constexpr std::size_t kMaxPendingReports = 32;

    void startDiagWorker();
    void stopDiagWorker();
    void diagWorkerLoop();
};
} // namespace aubo_driver

#endif
