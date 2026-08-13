#include "aubo_hardware_interface.h"
#include "telemetry_file_utils.h"
#include <pluginlib/class_list_macros.hpp>
#include "rclcpp/rclcpp.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <sstream>
namespace aubo_driver {

namespace {
class InFlightWriteGuard
{
public:
    explicit InFlightWriteGuard(std::atomic<std::uint64_t> &state) : state_(state) {}
    ~InFlightWriteGuard()
    {
        state_.fetch_sub(1, std::memory_order_release);
    }

private:
    std::atomic<std::uint64_t> &state_;
};

class InFlightCallbackGuard
{
public:
    explicit InFlightCallbackGuard(std::shared_ptr<RtdeCallbackContext> context)
        : context_(std::move(context))
    {
    }
    ~InFlightCallbackGuard()
    {
        std::lock_guard<std::mutex> lock(context_->mutex);
        --context_->in_flight;
        context_->cv.notify_all();
    }

private:
    std::shared_ptr<RtdeCallbackContext> context_;
};
} // namespace

AuboHardwareInterface::~AuboHardwareInterface()
{
    setWritesEnabled(false);
    waitForWritesToFinish();
    try {
        if (servo_mode_start_) {
            stopServoMode();
        }
        stopDiagWorker();
        stopHealthWorker();
    } catch (...) {
        // Destructors must not propagate failures from vendor or thread APIs.
    }
    try {
        cleanupRobotConnection();
    } catch (...) {
    }
}
bool AuboHardwareInterface::OnActive()
{
    rtde_state_monitoring_.store(false, std::memory_order_release);
    if (driver_fault_.load(std::memory_order_acquire) != DriverFault::None) {
        RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                     "Driver fault remains latched; restart the process before "
                     "reactivating hardware");
        return false;
    }
    driver_health_state_.store(DriverHealthState::Starting,
                               std::memory_order_release);
    activation_sequence_.fetch_add(1, std::memory_order_relaxed);
    requestHealthPublish();
    rtde_state_watchdog_.reset();
    // Never reuse callback admission across activations: a delayed callback
    // owned by an old SDK client must remain permanently disabled.
    rtde_callback_context_ = std::make_shared<RtdeCallbackContext>();
    {
        std::lock_guard<std::mutex> lock(rtde_callback_context_->mutex);
        rtde_callback_context_->hardware = this;
        rtde_callback_context_->enabled = true;
    }
    rtde_source_sequence_.store(0, std::memory_order_release);
    rtde_valid_sample_time_ns_.store(
        std::numeric_limits<std::int64_t>::min(), std::memory_order_release);
    rtde_max_source_age_ns_.store(0, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lock(rtde_stats_mtx_);
        rtde_delivery_stats_.reset();
    }
    const std::string robot_ip_ = info_.hardware_parameters["robot_ip"];
    rpc_client_ = std::make_shared<RpcClient>();

    auto logger = diag_node_ ? diag_node_->get_logger()
                             : rclcpp::get_logger("AuboHardwareInterface");
    auto require_zero = [&](const char *operation, int rc) {
        if (rc == 0) {
            return true;
        }
        RCLCPP_ERROR(logger, "%s failed with SDK code %d", operation, rc);
        return false;
    };

    if (!require_zero("RPC request-timeout setup",
                      rpc_client_->setRequestTimeout(1000))) {
        return false;
    }
    // 接口调用: 连接到 RPC 服务
    if (!require_zero("RPC connect", rpc_client_->connect(robot_ip_, 30004))) {
        return false;
    }
    // 接口调用: 登录
    if (!require_zero("RPC login", rpc_client_->login("aubo", "123456"))) {
        return false;
    }

    rtde_client_ = std::make_shared<RtdeClient>();
    // 接口调用: 连接到 RTDE 服务
    if (!require_zero("RTDE connect", rtde_client_->connect(robot_ip_, 30010))) {
        return false;
    }
    // 接口调用: 登录
    if (!require_zero("RTDE login", rtde_client_->login("aubo", "123456"))) {
        return false;
    }
    int topic = rtde_client_->setTopic(false, { "R1_message" }, 200, 0);
    if (topic < 0 || topic > 99) {
        RCLCPP_ERROR(logger,
                     "RTD topic setup returned invalid channel %d",
                     topic);
        return false;
    }
    const int subscribe_rc = rtde_client_->subscribe(topic, [](InputParser &parser) {
        (void)parser.popRobotMsgVector();
    });
    if (!require_zero("RTDE message subscription", subscribe_rc)) {
        return false;
    }

    const auto robot_names = rpc_client_->getRobotNames();
    if (robot_names.empty()) {
        RCLCPP_ERROR(logger, "RPC returned no robot names after login");
        return false;
    }
    robot_name_ = robot_names.front();
    motion_control_ =
        rpc_client_->getRobotInterface(robot_name_)->getMotionControl();
    if (!motion_control_) {
        RCLCPP_ERROR(logger, "RPC returned no motion-control interface");
        return false;
    }

    const int config_rc = rpc_client_->getRobotInterface(robot_name_)
                              ->getRobotConfig()
                              ->setHardwareCustomParameters(
                                  "[joint_func] \n vff_enable = false\n");
    if (!require_zero("Robot custom-parameter setup", config_rc)) {
        return false;
    }

    std::cout << "vff_enable = false" << std::endl;

    // 设置rtde输入
    if (!setInput(rtde_client_)) {
        return false;
    }

    // 配置输出
    if (!configSubscribe(rtde_client_)) {
        return false;
    }

    return true;
}

hardware_interface::CallbackReturn AuboHardwareInterface::on_init(
    const hardware_interface::HardwareInfo &system_info)
{
    if (hardware_interface::SystemInterface::on_init(system_info) !=
        hardware_interface::CallbackReturn::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    info_ = system_info;
    initialized_ = false;

    // ServoJ interpolation time `t`.  Parsed here so an obviously wrong value
    // is rejected before any streaming begins (remediation plan Phase 2:
    // "reject an obvious configuration mismatch rather than silently using
    // 0.01 s with a 5 ms target loop").
    servoj_time_ = 0.008; // default matches the 125 Hz control loop
    auto servoj_time_it = info_.hardware_parameters.find("servoj_time");
    if (servoj_time_it != info_.hardware_parameters.end() &&
        !servoj_time_it->second.empty()) {
        const std::string &raw = servoj_time_it->second;
        std::size_t consumed = 0;
        double parsed = 0.0;
        try {
            parsed = std::stod(raw, &consumed);
        } catch (const std::exception &e) {
            RCLCPP_FATAL(rclcpp::get_logger("AuboHardwareInterface"),
                         "Invalid servoj_time hardware parameter '%s': %s",
                         raw.c_str(), e.what());
            return hardware_interface::CallbackReturn::ERROR;
        }
        // Require the whole string to be consumed.  std::stod stops at the
        // first non-numeric character, so "0.005junk" would otherwise be
        // silently accepted as 0.005.  Only trailing whitespace is tolerated.
        if (raw.find_first_not_of(" \t\r\n", consumed) != std::string::npos) {
            RCLCPP_FATAL(
                rclcpp::get_logger("AuboHardwareInterface"),
                "servoj_time hardware parameter '%s' has trailing characters "
                "after the number",
                raw.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        // Reject non-finite values.  "nan"/"inf" parse cleanly and would slip
        // through the range comparison below (NaN compares false to both
        // bounds), then reach std::lround and the Aubo SDK.
        if (!std::isfinite(parsed)) {
            RCLCPP_FATAL(
                rclcpp::get_logger("AuboHardwareInterface"),
                "servoj_time hardware parameter '%s' is not a finite number",
                raw.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        servoj_time_ = parsed;
    } else {
        RCLCPP_INFO(
            rclcpp::get_logger("AuboHardwareInterface"),
            "servoj_time hardware parameter not set; defaulting to %.4f s",
            servoj_time_);
    }
    if (servoj_time_ < 0.002 || servoj_time_ > 0.02) {
        RCLCPP_FATAL(
            rclcpp::get_logger("AuboHardwareInterface"),
            "servoj_time %.4f s is outside the allowed range [0.002, 0.02] s",
            servoj_time_);
        return hardware_interface::CallbackReturn::ERROR;
    }
    timing_stats_.setNominalPeriod(servoj_time_);
    report_window_cycles_ =
        static_cast<std::size_t>(std::lround(2.0 / servoj_time_));

    rtde_state_max_age_ = 0.05;
    auto rtde_age_it =
        info_.hardware_parameters.find("rtde_state_max_age");
    if (rtde_age_it != info_.hardware_parameters.end() &&
        !rtde_age_it->second.empty()) {
        const std::string &raw = rtde_age_it->second;
        std::size_t consumed = 0;
        double parsed = 0.0;
        try {
            parsed = std::stod(raw, &consumed);
        } catch (const std::exception &e) {
            RCLCPP_FATAL(
                rclcpp::get_logger("AuboHardwareInterface"),
                "Invalid rtde_state_max_age hardware parameter '%s': %s",
                raw.c_str(), e.what());
            return hardware_interface::CallbackReturn::ERROR;
        }
        if (raw.find_first_not_of(" \t\r\n", consumed) != std::string::npos) {
            RCLCPP_FATAL(
                rclcpp::get_logger("AuboHardwareInterface"),
                "rtde_state_max_age hardware parameter '%s' has trailing "
                "characters after the number",
                raw.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        if (!std::isfinite(parsed)) {
            RCLCPP_FATAL(
                rclcpp::get_logger("AuboHardwareInterface"),
                "rtde_state_max_age hardware parameter '%s' is not finite",
                raw.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        rtde_state_max_age_ = parsed;
    } else {
        RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"),
                    "rtde_state_max_age hardware parameter not set; "
                    "defaulting to %.3f s",
                    rtde_state_max_age_);
    }
    if (rtde_state_max_age_ < 0.005 || rtde_state_max_age_ > 0.1) {
        RCLCPP_FATAL(
            rclcpp::get_logger("AuboHardwareInterface"),
            "rtde_state_max_age %.3f s is outside the allowed range "
            "[0.005, 0.100] s",
            rtde_state_max_age_);
        return hardware_interface::CallbackReturn::ERROR;
    }
    rtde_state_watchdog_.setMaxAge(
        std::chrono::duration_cast<RtdeStateWatchdog::Clock::duration>(
            std::chrono::duration<double>(rtde_state_max_age_)));

    rtde_state_rate_ = 200;
    auto rtde_rate_it = info_.hardware_parameters.find("rtde_state_rate");
    if (rtde_rate_it != info_.hardware_parameters.end() &&
        !rtde_rate_it->second.empty()) {
        const std::string &raw = rtde_rate_it->second;
        std::size_t consumed = 0;
        try {
            rtde_state_rate_ = std::stoi(raw, &consumed);
        } catch (const std::exception &e) {
            RCLCPP_FATAL(rclcpp::get_logger("AuboHardwareInterface"),
                         "Invalid rtde_state_rate hardware parameter '%s': %s",
                         raw.c_str(), e.what());
            return hardware_interface::CallbackReturn::ERROR;
        }
        if (raw.find_first_not_of(" \t\r\n", consumed) != std::string::npos) {
            RCLCPP_FATAL(rclcpp::get_logger("AuboHardwareInterface"),
                         "rtde_state_rate hardware parameter '%s' has trailing "
                         "characters after the number",
                         raw.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
    }
    if (rtde_state_rate_ < 1 || rtde_state_rate_ > 500) {
        RCLCPP_FATAL(rclcpp::get_logger("AuboHardwareInterface"),
                     "rtde_state_rate %d Hz is outside the allowed range "
                     "[1, 500] Hz",
                     rtde_state_rate_);
        return hardware_interface::CallbackReturn::ERROR;
    }

    // Full-rate ServoJ telemetry sink (finding 2.1): opt-in, off by default.
    // Prefer an explicit `servoj_telemetry_csv` hardware parameter; otherwise
    // fall back to the AUBO_SERVOJ_TELEMETRY_CSV environment variable so the
    // capture can be enabled without a description/launch change.
    telemetry_csv_path_.clear();
    auto tel_it = info_.hardware_parameters.find("servoj_telemetry_csv");
    if (tel_it != info_.hardware_parameters.end() && !tel_it->second.empty()) {
        telemetry_csv_path_ = tel_it->second;
    } else if (const char *env = std::getenv("AUBO_SERVOJ_TELEMETRY_CSV")) {
        telemetry_csv_path_ = env;
    }
    // The sink is opened (and reported) at activation by openTelemetrySink();
    // here we only resolve whether it was requested.
    telemetry_enabled_ = !telemetry_csv_path_.empty();

    for (const hardware_interface::ComponentInfo &joint : info_.joints) {
        // RRBotSystemPositionOnly has exactly one state and command interface
        // on each joint
        if (joint.command_interfaces.size() != 2) {
            RCLCPP_FATAL(
                rclcpp::get_logger("RRBotSystemPositionOnlyHardware"),
                "Joint '%s' has %zu command interfaces found. 1 expected.",
                joint.name.c_str(), joint.command_interfaces.size());
            return hardware_interface::CallbackReturn::ERROR;
        }

        if (joint.command_interfaces[0].name !=
            hardware_interface::HW_IF_POSITION) {
            RCLCPP_FATAL(
                rclcpp::get_logger("RRBotSystemPositionOnlyHardware"),
                "Joint '%s' have %s command interfaces found. '%s' expected.",
                joint.name.c_str(), joint.command_interfaces[0].name.c_str(),
                hardware_interface::HW_IF_POSITION);
            return hardware_interface::CallbackReturn::ERROR;
        }

        if (joint.state_interfaces.size() != 2) {
            RCLCPP_FATAL(rclcpp::get_logger("RRBotSystemPositionOnlyHardware"),
                         "Joint '%s' has %zu state interface. 1 expected.",
                         joint.name.c_str(), joint.state_interfaces.size());
            return hardware_interface::CallbackReturn::ERROR;
        }

        if (joint.state_interfaces[0].name !=
            hardware_interface::HW_IF_POSITION) {
            RCLCPP_FATAL(rclcpp::get_logger("RRBotSystemPositionOnlyHardware"),
                         "Joint '%s' have %s state interface. '%s' expected.",
                         joint.name.c_str(),
                         joint.state_interfaces[0].name.c_str(),
                         hardware_interface::HW_IF_POSITION);
            return hardware_interface::CallbackReturn::ERROR;
        }
    }

    return hardware_interface::CallbackReturn::SUCCESS;
}
hardware_interface::CallbackReturn AuboHardwareInterface::on_activate(
    const rclcpp_lifecycle::State &previous_state)
{
    RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"),
                "Starting ...please wait...");

    // Create the diagnostics node once so ServoJ timing reports reach /rosout.
    // It is never added to an executor; log calls publish synchronously, which
    // is all rosout needs.  (The rclcpp context is already initialised by the
    // aubo_ros2_control_node process.)
    if (!diag_node_) {
        rclcpp::NodeOptions opts;
        opts.start_parameter_services(false);
        opts.start_parameter_event_publisher(false);
        diag_node_ = std::make_shared<rclcpp::Node>("aubo_servoj_diag", opts);
    }
    if (!driver_health_pub_) {
        auto qos = rclcpp::QoS(rclcpp::KeepLast(1));
        qos.reliable().transient_local();
        driver_health_pub_ =
            diag_node_->create_publisher<aubo_msgs::msg::DriverHealth>(
                "/aubo_driver/health", qos);
    }
    if (!startHealthWorker()) {
        return hardware_interface::CallbackReturn::ERROR;
    }
    RCLCPP_INFO(
        diag_node_->get_logger(),
        "servoj_config t=%.4f a=%.3f v=%.3f lookahead=%.3f gain=%d window=%zu",
        servoj_time_, kServojAcc, kServojVel, kServojLookahead, kServojGain,
        report_window_cycles_);

    try {
        // Sink creation, worker startup, and robot bring-up form one transaction.
        // abortActivation() handles failures before or after worker ownership of
        // the stream, including std::thread construction failure.
        if (!openTelemetrySink() || !startDiagWorker()) {
            latchDriverFault(DriverFault::Startup);
            abortActivation();
            return hardware_interface::CallbackReturn::ERROR;
        }
        if (!OnActive()) {
            latchDriverFault(DriverFault::Startup);
            RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                         "Robot bring-up failed; aborting activation.");
            abortActivation();
            return hardware_interface::CallbackReturn::ERROR;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        readActualQ();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

        const auto activation_now = RtdeStateWatchdog::Clock::now();
        const auto activation_now_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                activation_now.time_since_epoch())
                .count();
        const std::int64_t activation_sample_ns =
            rtde_valid_sample_time_ns_.load(std::memory_order_acquire);
        if (activation_sample_ns == std::numeric_limits<std::int64_t>::min() ||
            activation_now_ns < activation_sample_ns ||
            static_cast<double>(activation_now_ns - activation_sample_ns) /
                    1.0e9 >
                rtde_state_max_age_) {
            RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                         "No fresh RTDE joint-state packet during activation");
            latchDriverFault(DriverFault::RtdeStale);
            abortActivation();
            return hardware_interface::CallbackReturn::ERROR;
        }
        rtde_state_monitoring_.store(true, std::memory_order_release);
        {
            std::unique_lock<std::shared_mutex> motion_gate(motion_gate_mutex_);
            if (driver_fault_.load(std::memory_order_acquire) !=
                DriverFault::None) {
                RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                             "Driver faulted during activation");
                motion_gate.unlock();
                abortActivation();
                return hardware_interface::CallbackReturn::ERROR;
            }
            driver_health_state_.store(DriverHealthState::Ready,
                                       std::memory_order_release);
        }
        requestHealthPublish();

        if (!initialized_) {
            //获取初始状态
            aubo_position_commands_ = actual_q_copy_;
            initialized_ = true;
        }
    } catch (const std::exception &e) {
        latchDriverFault(DriverFault::Startup);
        RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                     "Exception during robot bring-up: %s; aborting activation.",
                     e.what());
        abortActivation();
        return hardware_interface::CallbackReturn::ERROR;
    } catch (...) {
        latchDriverFault(DriverFault::Startup);
        RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                     "Unknown exception during robot bring-up; aborting activation.");
        abortActivation();
        return hardware_interface::CallbackReturn::ERROR;
    }

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn AuboHardwareInterface::on_deactivate(
    const rclcpp_lifecycle::State & /*previous_state*/)
{
    rtde_state_monitoring_.store(false, std::memory_order_release);
    // Prevent new writes and wait for an already-running SDK call/sample push to
    // finish before stopping the sole telemetry consumer or resetting clients.
    setWritesEnabled(false);
    if (!waitForWritesToFinish()) {
        RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                     "Timed out waiting for the active ServoJ write to finish");
        return hardware_interface::CallbackReturn::ERROR;
    }
    if (driver_fault_.load(std::memory_order_acquire) == DriverFault::None) {
        driver_health_state_.store(DriverHealthState::Inactive,
                                   std::memory_order_release);
    }
    requestHealthPublish();
    try {
        if (servo_mode_start_ && stopServoMode() != 0) {
            RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                         "Could not disable Servo mode during deactivation");
            return hardware_interface::CallbackReturn::ERROR;
        }
    } catch (const std::exception &e) {
        RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                     "Exception disabling Servo mode during deactivation: %s",
                     e.what());
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (!stopDiagWorker()) {
        return hardware_interface::CallbackReturn::ERROR;
    }
    const bool cleanup_ok = cleanupRobotConnection();
    initialized_ = false;
    return cleanup_ok ? hardware_interface::CallbackReturn::SUCCESS
                      : hardware_interface::CallbackReturn::ERROR;
}

std::vector<hardware_interface::StateInterface>
AuboHardwareInterface::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> state_interfaces;
    for (std::size_t i = 0; i < info_.joints.size(); ++i) {
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            info_.joints[i].name, hardware_interface::HW_IF_POSITION,
            &actual_q_copy_[i]));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            info_.joints[i].name, hardware_interface::HW_IF_VELOCITY,
            &joint_velocity_copy_[i]));
    }

    return state_interfaces;
}
std::vector<hardware_interface::CommandInterface>
AuboHardwareInterface::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> command_interfaces;
    for (std::size_t i = 0; i < info_.joints.size(); ++i) {
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            info_.joints[i].name, hardware_interface::HW_IF_POSITION,
            &aubo_position_commands_[i]));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            info_.joints[i].name, hardware_interface::HW_IF_VELOCITY,
            &aubo_velocity_commands_[i]));
    }

    return command_interfaces;
}

hardware_interface::return_type
AuboHardwareInterface::perform_command_mode_switch(
    const std::vector<std::string> &start_interfaces,
    const std::vector<std::string> &stop_interfaces)
{
    const auto contains_position_interface = [this](
        const std::vector<std::string> &interfaces) {
        return std::any_of(
            info_.joints.begin(), info_.joints.end(),
            [&interfaces](const hardware_interface::ComponentInfo &joint) {
                const std::string interface_name =
                    joint.name + "/" + hardware_interface::HW_IF_POSITION;
                return std::find(interfaces.begin(), interfaces.end(),
                                 interface_name) != interfaces.end();
            });
    };

    const bool starts_position = contains_position_interface(start_interfaces);
    const bool stops_position = contains_position_interface(stop_interfaces);

    if (stops_position && !starts_position) {
        setWritesEnabled(false);
        if (!waitForWritesToFinish()) {
            RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                         "Timed out waiting for ServoJ write before mode switch");
            return hardware_interface::return_type::ERROR;
        }
        if (stopServoMode() != 0) {
            RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                         "Failed to release Aubo servo mode");
            return hardware_interface::return_type::ERROR;
        }
        RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"),
                    "Position controller released servo mode; state feedback remains active");
    }

    if (starts_position) {
        std::unique_lock<std::shared_mutex> motion_gate(motion_gate_mutex_);
        if (driver_fault_.load(std::memory_order_acquire) != DriverFault::None) {
            RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                         "Refusing position controller activation while driver "
                         "health is faulted");
            return hardware_interface::return_type::ERROR;
        }
        auto robot = rpc_client_->getRobotInterface(robot_name_);
        if (robot->getRobotManage()->isFreedriveEnabled()) {
            RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                         "Disable freedrive before activating a position controller");
            return hardware_interface::return_type::ERROR;
        }

        // Resume from the measured pose instead of the last pre-teach command.
        aubo_position_commands_ = actual_q_copy_;
        if (startServoMode() != 0) {
            RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                         "Failed to acquire Aubo servo mode");
            return hardware_interface::return_type::ERROR;
        }
        if (driver_fault_.load(std::memory_order_acquire) != DriverFault::None) {
            stopServoMode();
            return hardware_interface::return_type::ERROR;
        }
        setWritesEnabled(true);
        RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"),
                    "Position controller acquired servo mode at the measured joint pose");
    }

    return hardware_interface::return_type::OK;
}

hardware_interface::return_type AuboHardwareInterface::read(
    const rclcpp::Time &time, const rclcpp::Duration &period)
{
    const auto now = RtdeStateWatchdog::Clock::now();
    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                            now.time_since_epoch())
                            .count();
    const std::int64_t valid_sample_ns =
        rtde_valid_sample_time_ns_.load(std::memory_order_acquire);
    const bool has_source_sample = valid_sample_ns !=
        std::numeric_limits<std::int64_t>::min();
    const std::int64_t source_age_ns =
        has_source_sample ? now_ns - valid_sample_ns
                          : std::numeric_limits<std::int64_t>::max();
    if (has_source_sample && source_age_ns >= 0) {
        const auto age_ns = source_age_ns;
        std::int64_t previous = rtde_max_source_age_ns_.load(
            std::memory_order_relaxed);
        while (age_ns > previous &&
               !rtde_max_source_age_ns_.compare_exchange_weak(
                   previous, age_ns, std::memory_order_relaxed)) {
        }
    }
    if (rtde_state_monitoring_.load(std::memory_order_acquire) &&
        (!has_source_sample || source_age_ns < 0 ||
         static_cast<double>(source_age_ns) / 1.0e9 >
             rtde_state_max_age_)) {
        latchDriverFault(DriverFault::RtdeStale);
    }
    if (driver_fault_.load(std::memory_order_acquire) != DriverFault::None) {
        joint_velocity_copy_.fill(
            std::numeric_limits<double>::quiet_NaN());
        RCLCPP_ERROR_THROTTLE(
            diag_node_ ? diag_node_->get_logger()
                       : rclcpp::get_logger("AuboHardwareInterface"),
            steady_clock_, 1000,
            "Driver health is faulted (%s); invalidating velocity feedback "
            "and refusing hardware reads and ServoJ writes until process "
            "restart",
            driverFaultReason(driver_fault_.load(std::memory_order_acquire)));
        return hardware_interface::return_type::ERROR;
    }
    readActualQ();
    if (driver_fault_.load(std::memory_order_acquire) != DriverFault::None) {
        joint_velocity_copy_.fill(
            std::numeric_limits<double>::quiet_NaN());
        return hardware_interface::return_type::ERROR;
    }
    if (!initialized_) {
        //获取初始状态
        aubo_position_commands_ = actual_q_copy_;
        initialized_ = true;
    }

    return hardware_interface::return_type::OK;
}
hardware_interface::return_type AuboHardwareInterface::write(
    const rclcpp::Time &time, const rclcpp::Duration &period)
{
    if (driver_fault_.load(std::memory_order_acquire) != DriverFault::None) {
        return hardware_interface::return_type::ERROR;
    }
    if (!tryEnterWrite()) {
        return hardware_interface::return_type::OK;
    }
    InFlightWriteGuard write_guard(write_state_);
    if (driver_fault_.load(std::memory_order_acquire) != DriverFault::None) {
        return hardware_interface::return_type::ERROR;
    }

    if (timing_fault_latched_) {
        latchDriverFault(DriverFault::ServojTiming);
        RCLCPP_ERROR_THROTTLE(
            diag_node_ ? diag_node_->get_logger()
                       : rclcpp::get_logger("AuboHardwareInterface"),
            steady_clock_, 1000,
            "ServoJ timing fault latched; refusing to stream. Fix "
            "update_rate/servoj_time and restart the driver.");
        return hardware_interface::return_type::ERROR;
    }
    if (report_handoff_fault_.load(std::memory_order_acquire)) {
        latchDriverFault(DriverFault::DiagnosticsHandoff);
        RCLCPP_ERROR_THROTTLE(
            diag_node_ ? diag_node_->get_logger()
                       : rclcpp::get_logger("AuboHardwareInterface"),
            steady_clock_, 1000,
            "ServoJ diagnostics buffer ownership fault; refusing to stream");
        return hardware_interface::return_type::ERROR;
    }

    if (robot_mode_copy_ == RobotModeType::Running && (safety_mode_copy_ ==
        SafetyModeType::Normal ||
        safety_mode_copy_ == SafetyModeType::ReducedMode)) {
        ServojCallResult res;
        // Servoj() no longer throws — it flags res.servoj_exception instead, so
        // every cycle (including a failed one) is represented.  This catch is
        // belt-and-braces for anything outside that contract.
        try {
            std::shared_lock<std::shared_mutex> motion_gate(motion_gate_mutex_);
            if (driver_fault_.load(std::memory_order_acquire) !=
                DriverFault::None) {
                return hardware_interface::return_type::ERROR;
            }
            res = Servoj(aubo_position_commands_);
        } catch (const std::exception &e) {
            res.servoj_exception = true;
            res.return_code = kServojExceptionRc;
            if (diag_node_) {
                RCLCPP_ERROR_THROTTLE(diag_node_->get_logger(), steady_clock_,
                                      1000, "servoj exception: %s", e.what());
            }
        }

        // Full-rate per-call telemetry (findings 2.1/2.3/2.5).  One POD sample
        // per cycle — success OR exception — handed to the off-RT worker via a
        // wait-free SPSC ring.  seq advances every cycle regardless of push
        // success, so a dropped push leaves a detectable gap in the CSV.  The
        // push is lock-free and never blocks this control thread; on a full ring
        // (worker starved) the sample is dropped and counted.  Skipped once the
        // sink has failed (finding 2.4) and zero cost when disabled.
        if (telemetry_enabled_ &&
            !telemetry_error_.load(std::memory_order_relaxed)) {
            ServojSample s;
            s.seq = sample_seq_++;
            s.t_ros_s = time.seconds();         // control-cycle stamp (ROS)
            s.t_wall_s = res.rpc_call_wall_s;   // monotonic servoJoint() call time
            s.t_call_ros_s = res.rpc_call_ros_s; // system/ROS time at SDK boundary
            for (int i = 0; i < 6; ++i) {
                s.cmd[i] = aubo_position_commands_[i];
            }
            s.servoj_t_s = servoj_time_;
            s.rpc_duration_s = res.rpc_duration_s;
            s.return_code = res.return_code;
            s.queue_full_retries = res.queue_full_retries;
            s.queue_full_dropped = res.queue_full_dropped;
            s.servoj_exception = res.servoj_exception;
            if (!sample_queue_.push(s)) {
                sample_dropped_.fetch_add(1, std::memory_order_relaxed);
            }
        }

        if (!res.servoj_exception) {
            timing_stats_.recordCycle(period.seconds(), res);

            // Queue-full escalation (remediation plan section 7).  A dropped
            // cycle means the newest command was not delivered because the
            // robot servo queue stayed full even after the bounded retry.
            // Transient bursts are tolerated; sustained saturation for a full
            // report window latches a control fault and stops streaming — the
            // same transient-tolerant pattern as the timing-mismatch latch.
            if (res.queue_full_dropped) {
                if (++queue_full_drop_streak_ >
                    static_cast<int>(report_window_cycles_)) {
                    timing_fault_latched_ = true;
                    latchDriverFault(DriverFault::ServojQueueFull);
                    RCLCPP_ERROR(
                        diag_node_ ? diag_node_->get_logger()
                                   : rclcpp::get_logger("AuboHardwareInterface"),
                        "ServoJ queue persistently full: %d consecutive "
                        "commands dropped; latching fault and stopping stream.",
                        queue_full_drop_streak_);
                    return hardware_interface::return_type::ERROR;
                }
            } else {
                queue_full_drop_streak_ = 0;
            }

            // Genuine SDK error codes are surfaced here; queue-full (rc 2) is
            // expected back-pressure, accounted via the qf_* stats instead.
            if (res.return_code != 0 && res.return_code != 2 && diag_node_) {
                RCLCPP_WARN_THROTTLE(diag_node_->get_logger(), steady_clock_,
                                     1000, "servoj_rc code=%d retries=%d",
                                     res.return_code, res.queue_full_retries);
            }
            if (res.return_code != 0 && res.return_code != 2) {
                latchDriverFault(DriverFault::ServojReturnCode);
                return hardware_interface::return_type::ERROR;
            }
        } else {
            timing_stats_.recordException(period.seconds());
            latchDriverFault(DriverFault::ServojException);
            return hardware_interface::return_type::ERROR;
        }

        // Timing-mismatch guard (two tiers).  Compare the recent measured
        // control period against the configured ServoJ `t`.  A wrong `t`
        // corrupts tracking, so a large, sustained mismatch latches a fault and
        // stops streaming; a mild mismatch only warns.  Bands are deliberately
        // wide so the currently observed ~6.4 ms/5 ms (ratio 1.28) instruments
        // rather than trips, while a genuine profile mismatch (e.g. 8 ms loop
        // with t=5 ms) is rejected.
        if (timing_stats_.cycleCount() >= 64) {
            const double mean_period = timing_stats_.rollingMeanPeriod(64);
            const double ratio = mean_period / servoj_time_;
            if (ratio < 0.70 || ratio > 1.45) {
                ++mismatch_streak_;
            } else {
                mismatch_streak_ = 0;
            }
            if ((ratio < 0.75 || ratio > 1.25) && diag_node_) {
                // Mild mismatch: informative only, motion continues.
                RCLCPP_WARN_THROTTLE(
                    diag_node_->get_logger(), steady_clock_, 2000,
                    "servoj_mismatch ratio=%.3f measured_ms=%.2f t_ms=%.2f",
                    ratio, mean_period * 1000.0, servoj_time_ * 1000.0);
            }
            if (mismatch_streak_ > static_cast<int>(report_window_cycles_)) {
                timing_fault_latched_ = true;
                latchDriverFault(DriverFault::ServojTiming);
                RCLCPP_ERROR(
                    diag_node_ ? diag_node_->get_logger()
                               : rclcpp::get_logger("AuboHardwareInterface"),
                    "ServoJ timing mismatch: measured %.2f ms vs t=%.2f ms "
                    "sustained; latching fault and stopping stream.",
                    mean_period * 1000.0, servoj_time_ * 1000.0);
                return hardware_interface::return_type::ERROR;
            }
        }

        // Throttled report (self-gating on cycle count, resets on emit).  The RT
        // thread copies the active window into an already initialized member
        // buffer and queues only its index.  There is no stack-sized RawReport,
        // full-object queue copy, allocation, sorting, mutex, formatting, or I/O.
        if (diag_node_ &&
            timing_stats_.cycleCount() >= report_window_cycles_) {
            ReportBufferIndex index = 0;
            if (!free_report_buffers_.pop(index)) {
                timing_stats_.discardAndReset();
                report_dropped_.fetch_add(1, std::memory_order_relaxed);
            } else {
                timing_stats_.snapshotRawAndReset(report_buffers_[index]);
                if (!ready_report_buffers_.push(index)) {
                    report_dropped_.fetch_add(1, std::memory_order_relaxed);
                    report_handoff_fault_.store(true, std::memory_order_release);
                    latchDriverFault(DriverFault::DiagnosticsHandoff);
                    return hardware_interface::return_type::ERROR;
                }
            }
        }
    }else{
        latchDriverFault(DriverFault::RobotMode);
        // 机器人状态异常
        RCLCPP_WARN_STREAM(
            rclcpp::get_logger("AuboHardwareInterface"),
            "Robot not in valid state for motion command. Plz check&fix robot status firstly then restart driver"
            << "robot_mode_: " << static_cast<int>(robot_mode_copy_)
            << ", safety_mode_: " << static_cast<int>(safety_mode_copy_));

        return hardware_interface::return_type::ERROR;
    }

    return hardware_interface::return_type::OK;
}

void AuboHardwareInterface::readActualQ()
{
    // 使用 actual_q_copy_
    // 固定该时间戳下read到的位姿，否则读取到的关节状态不稳定
    // actual_q_copy_必须用 array 否则会 bad_alloc
    {
        std::unique_lock<std::mutex> lck(rtde_mtx_);
        actual_q_copy_[0] = actual_q_[0];
        actual_q_copy_[1] = actual_q_[1];
        actual_q_copy_[2] = actual_q_[2];
        actual_q_copy_[3] = actual_q_[3];
        actual_q_copy_[4] = actual_q_[4];
        actual_q_copy_[5] = actual_q_[5];

    //获取机械臂关节速度

        joint_velocity_copy_[0] = joint_velocity_[0];
        joint_velocity_copy_[1] = joint_velocity_[1];
        joint_velocity_copy_[2] = joint_velocity_[2];
        joint_velocity_copy_[3] = joint_velocity_[3];
        joint_velocity_copy_[4] = joint_velocity_[4];
        joint_velocity_copy_[5] = joint_velocity_[5];
        robot_mode_copy_ = robot_mode_;
        safety_mode_copy_ = safety_mode_;
    }
}
// 设置rtde输入

bool AuboHardwareInterface::isServoModeStart()
{
    return servo_mode_start_;
}
int AuboHardwareInterface::startServoMode()
{
    if (servo_mode_start_) {
        return 0;
    }
    //开启servo模式
    if (!motion_control_ || motion_control_->setServoMode(true) != 0) {
        return -1;
    }
    int i = 0;
    while (!motion_control_->isServoModeEnabled()) {
        if (i++ > 5) {
            std::cout << "Servo Mode enable fail! Servo Mode is "
                      << motion_control_->isServoModeEnabled()
                      << std::endl;
            return -1;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    servo_mode_start_ = true;
    return 0;
}

int AuboHardwareInterface::stopServoMode()
{
    if (!servo_mode_start_) {
        return 0;
    }
    if (!motion_control_ || !rpc_client_) {
        return -1;
    }
    auto robot = rpc_client_->getRobotInterface(robot_name_);
    constexpr int kSteadyWaitAttempts = 400;
    int steady_attempt = 0;
    while (!robot->getRobotState()->isSteady()) {
        if (++steady_attempt >= kSteadyWaitAttempts) {
            RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                         "Timed out waiting for robot to become steady before disabling Servo mode");
            return -1;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    // 关闭servo模式
    int i = 0;
    if (motion_control_->setServoMode(false) != 0) {
        return -1;
    }
    while (motion_control_->isServoModeEnabled()) {
        if (i++ > 5) {
            std::cout << "Servo Mode disable fail! Servo Mode is "
                      << motion_control_->isServoModeEnabled()
                      << std::endl;
            return -1;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    std::cout << "Servoj end" << std::endl;
    servo_mode_start_ = false;
    return 0;
}

ServojCallResult AuboHardwareInterface::Servoj(
    const std::array<double, 6> joint_position_command)
{
    ServojCallResult result;
    const auto t_start = std::chrono::steady_clock::now();

    // Instrument at the SDK-call boundary (findings 2.2/2.3): capture the actual
    // servoJoint() invocation time, and never let an exception escape.  Every
    // control cycle is therefore represented — including a failed one — with the
    // timing that is available.  write() inspects result.servoj_exception
    // instead of catching, so the anomalous cycle still produces a telemetry
    // row rather than silently disappearing.
    try {
        if (!motion_control_) {
            throw std::runtime_error("motion-control interface is unavailable");
        }
        for (size_t i = 0; i < servoj_trajectory_.size(); i++) {
            servoj_trajectory_[i] = joint_position_command[i];
        }

        // 接口调用: servoJoint —— `t` 使用配置的 servoj_time_, 与控制周期匹配.
        // Bounded queue-full policy (remediation plan section 7): on AUBO_QUEUE_FULL
        // the command is retried at most kServojMaxQueueFullRetries times and then
        // dropped, instead of blocking this RT write thread in an unbounded retry
        // loop.  Dropping is safe because the newest position command is resent on
        // the very next control cycle; nothing stale is buffered.  With the default
        // of 0 retries the write thread never sleeps on back-pressure.
        int servoJoint_num = 0;
        const int max_attempts = 1 + kServojMaxQueueFullRetries;
        for (int attempt = 0;; ++attempt) {
            // Both clock domains are sampled immediately before the SDK call.
            // A retry overwrites them, so telemetry always identifies the final
            // attempt.  The helper also records duration when the call throws.
            servoJoint_num = invokeTimedServoJoint(
                [&] {
                    return motion_control_->servoJoint(
                        servoj_trajectory_, kServojAcc, kServojVel, servoj_time_,
                        kServojLookahead, kServojGain);
                },
                result);
            if (servoJoint_num != 2) { // 2 == AUBO_QUEUE_FULL: accepted or real error
                break;
            }
            result.queue_full_encountered = true;
            if (attempt + 1 >= max_attempts) {
                // Bound reached: drop this cycle, keep the newest command for the
                // next one.  write() latches a fault if this persists.
                result.queue_full_dropped = true;
                break;
            }
            ++result.queue_full_retries;
            if (diag_node_) {
                RCLCPP_WARN_THROTTLE(
                    diag_node_->get_logger(), steady_clock_, 1000,
                    "servoj queue-full retrying (retries=%d)",
                    result.queue_full_retries);
            }
            std::this_thread::sleep_for(
                std::chrono::milliseconds(kServojQueueFullRetrySleepMs));
        }

        result.return_code = servoJoint_num;
    } catch (const std::exception &e) {
        result.servoj_exception = true;
        result.return_code = kServojExceptionRc;
        if (diag_node_) {
            RCLCPP_ERROR_THROTTLE(diag_node_->get_logger(), steady_clock_, 1000,
                                  "servoj exception: %s", e.what());
        }
    }

    result.total_duration_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      t_start)
            .count();
    return result;
}

bool AuboHardwareInterface::openTelemetrySink()
{
    // Called from on_activate() before the worker starts.  Capture is written to
    // <path>.partial and only renamed to the requested path after a clean,
    // complete finalize (follow-up finding: durable validity/invalidity — the
    // requested file existing means a complete, valid trail).  Opening + header-
    // writing here means an explicitly requested capture that cannot be
    // initialised fails activation (return false) rather than silently capturing
    // nothing.  on_deactivate() stops the worker, so every activation reaches
    // here with no worker running and opens a fresh, verified sink; the diag
    // worker is the sole writer afterwards.
    telemetry_error_.store(false, std::memory_order_relaxed);
    if (!telemetry_enabled_) {
        return true; // nothing requested; nothing to fail
    }
    if (telemetry_csv_.is_open()) {
        telemetry_csv_.close(); // defensive: fresh stream on each activation
    }

    auto logger = diag_node_ ? diag_node_->get_logger()
                             : rclcpp::get_logger("AuboHardwareInterface");
    const std::string partial = telemetry_csv_path_ + ".partial";

    // Open + verify the partial file first, so a failed activation leaves any
    // previous output untouched.
    telemetry_csv_.open(partial, std::ios::out | std::ios::trunc);
    if (!telemetry_csv_.is_open()) {
        RCLCPP_ERROR(logger,
                     "ServoJ telemetry: could not open '%s' for writing; "
                     "refusing to activate (capture was explicitly requested).",
                     partial.c_str());
        return false;
    }
    telemetry_csv_ << servojSampleCsvHeader() << '\n';
    telemetry_csv_.flush();
    if (!telemetry_csv_.good()) {
        RCLCPP_ERROR(logger,
                     "ServoJ telemetry: failed writing header to '%s'; refusing "
                     "to activate.",
                     partial.c_str());
        telemetry_csv_.close();
        return false;
    }

    // Partial is ready.  Remove a stale final file from a previous capture to
    // the same path (it would otherwise look "complete" during this run) and any
    // legacy .INVALID marker; only a clean finalize rename recreates the final.
    // The removal result is checked (follow-up finding: unchecked removal could
    // leave stale, complete-looking output visible if this run's final rename
    // never happens): anything other than "already absent" (ENOENT) fails
    // activation, and we drop the just-created partial so a failed activation
    // leaves nothing behind.
    auto remove_stale = [&](const std::string &p) -> bool {
        std::error_code error;
        if (!removeTelemetryFileIfExists(p, error)) {
            RCLCPP_ERROR(logger,
                         "ServoJ telemetry: could not remove stale '%s' (%s); "
                         "refusing to activate.",
                         p.c_str(), error.message().c_str());
            return false;
        }
        return true;
    };
    if (!remove_stale(telemetry_csv_path_) ||
        !remove_stale(telemetry_csv_path_ + ".INVALID")) {
        telemetry_csv_.close();
        std::error_code ignored;
        removeTelemetryFileIfExists(partial, ignored);
        return false;
    }

    RCLCPP_INFO(logger,
                "ServoJ per-call telemetry -> %s (finalized to %s on clean stop)",
                partial.c_str(), telemetry_csv_path_.c_str());
    return true;
}

void AuboHardwareInterface::abortActivation()
{
    rtde_state_monitoring_.store(false, std::memory_order_release);
    setWritesEnabled(false);
    if (driver_fault_.load(std::memory_order_acquire) == DriverFault::None) {
        driver_health_state_.store(DriverHealthState::Inactive,
                                   std::memory_order_release);
    }
    requestHealthPublish();
    waitForWritesToFinish();
    telemetry_error_.store(true, std::memory_order_relaxed);
    try {
        if (!stopDiagWorker()) {
            return;
        }
    } catch (const std::exception &e) {
        RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                     "Could not stop diagnostics worker during rollback: %s",
                     e.what());
        return;
    }
    if (telemetry_csv_.is_open()) {
        telemetry_csv_.close();
    }
    if (telemetry_enabled_) {
        const std::string partial = telemetry_csv_path_ + ".partial";
        std::error_code error;
        if (!removeTelemetryFileIfExists(partial, error)) {
            RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                         "Could not remove failed activation telemetry '%s' (%s)",
                         partial.c_str(), error.message().c_str());
        }
    }
    cleanupRobotConnection();
    initialized_ = false;
    setWritesEnabled(false);
}

bool AuboHardwareInterface::cleanupRobotConnection()
{
    rtde_state_monitoring_.store(false, std::memory_order_release);
    rtde_state_watchdog_.reset();
    bool clean = true;
    if (rtde_client_) {
        auto rtde = std::move(rtde_client_);
        const auto callback_context = rtde_callback_context_;
        {
            std::lock_guard<std::mutex> lock(callback_context->mutex);
            callback_context->enabled = false;
            callback_context->hardware = nullptr;
        }
        for (const int topic : { rtde_state_topic_ }) {
            if (topic >= 0) {
                try {
                    if (rtde->removeTopic(false, topic) != 0) {
                        clean = false;
                    }
                } catch (...) {
                    clean = false;
                }
            }
        }
        rtde_state_topic_ = -1;
        {
            std::unique_lock<std::mutex> lock(callback_context->mutex);
            callback_context->cv.wait(
                lock, [&callback_context]() {
                    return callback_context->in_flight == 0;
                });
        }
        try {
            if (rtde->hasLogined()) {
                const int rc = rtde->logout();
                if (rc != 0) {
                    clean = false;
                    RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                                 "RTDE logout failed with SDK code %d", rc);
                }
            }
        } catch (const std::exception &e) {
            clean = false;
            RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                         "RTDE logout failed: %s", e.what());
        } catch (...) {
            clean = false;
            RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                         "RTDE logout failed with an unknown exception");
        }
        try {
            if (rtde->hasConnected()) {
                const int rc = rtde->disconnect();
                if (rc != 0) {
                    clean = false;
                    RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                                 "RTDE disconnect failed with SDK code %d", rc);
                }
            }
        } catch (const std::exception &e) {
            clean = false;
            RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                         "RTDE disconnect failed: %s", e.what());
        } catch (...) {
            clean = false;
            RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                         "RTDE disconnect failed with an unknown exception");
        }
    }
    if (rpc_client_) {
        try {
            if (rpc_client_->hasLogined()) {
                const int rc = rpc_client_->logout();
                if (rc != 0) {
                    clean = false;
                    RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                                 "RPC logout failed with SDK code %d", rc);
                }
            }
        } catch (const std::exception &e) {
            clean = false;
            RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                         "RPC logout failed: %s", e.what());
        } catch (...) {
            clean = false;
            RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                         "RPC logout failed with an unknown exception");
        }
        try {
            if (rpc_client_->hasConnected()) {
                const int rc = rpc_client_->disconnect();
                if (rc != 0) {
                    clean = false;
                    RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                                 "RPC disconnect failed with SDK code %d", rc);
                }
            }
        } catch (const std::exception &e) {
            clean = false;
            RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                         "RPC disconnect failed: %s", e.what());
        } catch (...) {
            clean = false;
            RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                         "RPC disconnect failed with an unknown exception");
        }
        rpc_client_.reset();
    }
    motion_control_.reset();
    robot_name_.clear();
    servo_mode_start_ = false;
    return clean;
}

void AuboHardwareInterface::setWritesEnabled(bool enabled)
{
    if (enabled) {
        write_state_.fetch_or(kWriteEnabledBit, std::memory_order_release);
    } else {
        write_state_.fetch_and(kWriteCountMask, std::memory_order_acq_rel);
    }
}

bool AuboHardwareInterface::tryEnterWrite()
{
    std::uint64_t state = write_state_.load(std::memory_order_acquire);
    while ((state & kWriteEnabledBit) != 0) {
        if ((state & kWriteCountMask) == kWriteCountMask) {
            return false;
        }
        if (write_state_.compare_exchange_weak(
                state, state + 1, std::memory_order_acq_rel,
                std::memory_order_acquire)) {
            return true;
        }
    }
    return false;
}

bool AuboHardwareInterface::waitForWritesToFinish()
{
    constexpr int kWaitAttempts = 2000;
    for (int attempt = 0; attempt < kWaitAttempts; ++attempt) {
        if ((write_state_.load(std::memory_order_acquire) & kWriteCountMask) == 0) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return (write_state_.load(std::memory_order_acquire) & kWriteCountMask) == 0;
}

const char *AuboHardwareInterface::driverFaultReason(DriverFault fault)
{
    switch (fault) {
    case DriverFault::None:
        return "none";
    case DriverFault::RtdeStale:
        return "RTDE valid joint state became stale";
    case DriverFault::RtdeMalformedPosition:
        return "RTDE position vector is malformed or non-finite";
    case DriverFault::RtdeMalformedVelocity:
        return "RTDE velocity vector is malformed or non-finite";
    case DriverFault::RtdeParserException:
        return "RTDE state callback parser exception";
    case DriverFault::ServojTiming:
        return "ServoJ timing mismatch";
    case DriverFault::ServojQueueFull:
        return "ServoJ queue remained full";
    case DriverFault::DiagnosticsHandoff:
        return "ServoJ diagnostics handoff failed";
    case DriverFault::RobotMode:
        return "robot or safety mode does not permit motion";
    case DriverFault::ServojException:
        return "ServoJ SDK call threw an exception";
    case DriverFault::ServojReturnCode:
        return "ServoJ SDK call returned a non-OK code";
    case DriverFault::Startup:
        return "driver activation or robot connection failed";
    }
    return "unknown driver fault";
}

void AuboHardwareInterface::latchDriverFault(DriverFault fault)
{
    setWritesEnabled(false);
    DriverFault expected = DriverFault::None;
    if (!driver_fault_.compare_exchange_strong(
            expected, fault, std::memory_order_acq_rel,
            std::memory_order_acquire)) {
        return;
    }
    // Publish the fault before waiting for the motion gate. A concurrent
    // controller activation holds this gate and checks driver_fault_ before it
    // enables writes, so it must observe this first-fault latch.
    std::unique_lock<std::shared_mutex> motion_gate(motion_gate_mutex_);
    setWritesEnabled(false);
    std::lock_guard<std::mutex> rtde_lock(rtde_mtx_);
    {
        std::lock_guard<std::mutex> stats_lock(rtde_stats_mtx_);
        rtde_fault_snapshot_ = rtde_delivery_stats_.rawSnapshot();
    }

    driver_health_state_.store(DriverHealthState::Faulted,
                               std::memory_order_release);
    motion_gate.unlock();
    RCLCPP_ERROR(diag_node_ ? diag_node_->get_logger()
                            : rclcpp::get_logger("AuboHardwareInterface"),
                 "Driver health fault latched: %s; writes disabled until "
                 "process restart",
                 driverFaultReason(fault));
    if (rtde_fault_snapshot_.valid_sample_age !=
        RtdeDeliveryStats::kUnavailableAge) {
        const auto age_ns = rtde_fault_snapshot_.valid_sample_age.count();
        std::int64_t previous = rtde_max_source_age_ns_.load(
            std::memory_order_relaxed);
        while (age_ns > previous &&
               !rtde_max_source_age_ns_.compare_exchange_weak(
                   previous, age_ns, std::memory_order_relaxed)) {
        }
    }
    rtde_fault_snapshot_pending_.store(true, std::memory_order_release);
    requestHealthPublish();
}

void AuboHardwareInterface::publishDriverHealth()
{
    if (!driver_health_pub_) {
        return;
    }

    RtdeDeliveryStats::Snapshot stats;
    {
        std::lock_guard<std::mutex> lock(rtde_stats_mtx_);
        stats = rtde_delivery_stats_.rawSnapshot();
    }
    stats = RtdeDeliveryStats::finalizeSnapshot(std::move(stats));
    const auto seconds = [](RtdeDeliveryStats::Duration duration) {
        return duration == RtdeDeliveryStats::kUnavailableAge
                   ? std::numeric_limits<double>::infinity()
                   : std::chrono::duration<double>(duration).count();
    };
    const auto milliseconds = [](RtdeDeliveryStats::Duration duration) {
        return std::chrono::duration<double, std::milli>(duration).count();
    };

    aubo_msgs::msg::DriverHealth message;
    message.stamp = diag_node_->now();
    message.status_sequence = driver_health_status_sequence_.fetch_add(
        1, std::memory_order_relaxed);
    message.activation_sequence =
        activation_sequence_.load(std::memory_order_acquire);
    const DriverFault fault = driver_fault_.load(std::memory_order_acquire);
    message.state = static_cast<std::uint8_t>(
        fault == DriverFault::None
            ? driver_health_state_.load(std::memory_order_acquire)
            : DriverHealthState::Faulted);
    message.fault_code = static_cast<std::uint16_t>(fault);
    message.fault_reason = driverFaultReason(fault);
    message.writes_enabled =
        (write_state_.load(std::memory_order_acquire) & kWriteEnabledBit) != 0;
    message.source_sequence =
        rtde_source_sequence_.load(std::memory_order_acquire);
    message.callback_count = stats.callback_count;
    message.valid_sample_count = stats.valid_sample_count;
    message.source_age_sec = seconds(stats.valid_sample_age);
    if (stats.valid_sample_age != RtdeDeliveryStats::kUnavailableAge) {
        const auto age_ns = stats.valid_sample_age.count();
        std::int64_t previous = rtde_max_source_age_ns_.load(
            std::memory_order_relaxed);
        while (age_ns > previous &&
               !rtde_max_source_age_ns_.compare_exchange_weak(
                   previous, age_ns, std::memory_order_relaxed)) {
        }
    }
    message.max_source_age_sec = static_cast<double>(
        rtde_max_source_age_ns_.load(std::memory_order_relaxed)) /
                                 1.0e9;
    message.callback_age_sec = seconds(stats.callback_age);
    message.requested_rate_hz = static_cast<std::uint32_t>(rtde_state_rate_);
    message.observed_rate_hz = stats.observed_rate_hz;
    message.interval_mean_ms = milliseconds(stats.interval_mean);
    message.interval_p95_ms = milliseconds(stats.interval_p95);
    message.interval_p99_ms = milliseconds(stats.interval_p99);
    message.interval_max_ms = milliseconds(stats.lifetime_max_interval);
    message.intervals_over_10ms = stats.intervals_over_10ms;
    message.intervals_over_20ms = stats.intervals_over_20ms;
    message.intervals_over_50ms = stats.intervals_over_50ms;
    message.intervals_over_100ms = stats.intervals_over_100ms;
    message.malformed_position_count = stats.malformed_position_count;
    message.malformed_velocity_count = stats.malformed_velocity_count;
    message.parser_exception_count = stats.parser_exception_count;
    message.percentile_window_count = static_cast<std::uint32_t>(
        stats.recent_interval_count);
    driver_health_pub_->publish(message);
}

bool AuboHardwareInterface::startHealthWorker()
{
    if (health_worker_.joinable()) {
        return true;
    }
    health_publish_requested_.store(false, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lock(health_mtx_);
        health_worker_stop_ = false;
    }
    try {
        health_worker_ = std::thread([this]() {
            try {
                for (;;) {
                    {
                        std::unique_lock<std::mutex> lock(health_mtx_);
                        health_cv_.wait_for(
                            lock, std::chrono::milliseconds(100), [this]() {
                                return health_worker_stop_ ||
                                       health_publish_requested_.load(
                                           std::memory_order_acquire);
                            });
                        if (health_worker_stop_) {
                            break;
                        }
                        health_publish_requested_.store(
                            false, std::memory_order_release);
                    }
                    publishDriverHealth();
                }
            } catch (const std::exception &exception) {
                failHealthWorker(exception.what());
            } catch (...) {
                failHealthWorker("unknown exception");
            }
        });
    } catch (const std::exception &exception) {
        RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                     "Could not start driver health worker: %s",
                     exception.what());
        return false;
    }
    return true;
}

void AuboHardwareInterface::stopHealthWorker()
{
    {
        std::lock_guard<std::mutex> lock(health_mtx_);
        health_worker_stop_ = true;
    }
    health_cv_.notify_all();
    if (health_worker_.joinable()) {
        health_worker_.join();
    }
}

void AuboHardwareInterface::requestHealthPublish()
{
    health_publish_requested_.store(true, std::memory_order_release);
    health_cv_.notify_all();
}

void AuboHardwareInterface::failHealthWorker(const char *reason)
{
    latchDriverFault(DriverFault::DiagnosticsHandoff);
    RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                 "Driver health publisher failed: %s; writes disabled",
                 reason);
}

bool AuboHardwareInterface::startDiagWorker()
{
    if (diag_worker_.joinable()) {
        return true; // already running (on_activate may be entered more than once)
    }
    {
        std::lock_guard<std::mutex> lk(diag_mtx_);
        diag_worker_stop_ = false;
    }
    // Start clean and seed the preallocated report-buffer free list.  No worker
    // or RT producer is active here.
    free_report_buffers_.consume_all([](ReportBufferIndex) {});
    ready_report_buffers_.consume_all([](ReportBufferIndex) {});
    for (std::size_t i = 0; i < kReportBufferCount; ++i) {
        free_report_buffers_.push(static_cast<ReportBufferIndex>(i));
    }
    report_dropped_.store(0, std::memory_order_relaxed);
    report_handoff_fault_.store(false, std::memory_order_relaxed);
    timing_stats_.discardAndReset();
    mismatch_streak_ = 0;
    queue_full_drop_streak_ = 0;
    if (telemetry_enabled_) {
        sample_queue_.consume_all([](const ServojSample &) {});
        sample_dropped_.store(0, std::memory_order_relaxed);
        sample_seq_ = 0;
    }
    try {
        diag_worker_ = std::thread([this] {
            try {
                diagWorkerLoop();
            } catch (const std::exception &e) {
                latchDriverFault(DriverFault::DiagnosticsHandoff);
                telemetry_error_.store(true, std::memory_order_relaxed);
                if (telemetry_csv_.is_open()) {
                    telemetry_csv_.close();
                }
                RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                             "Diagnostics worker failed: %s", e.what());
            } catch (...) {
                latchDriverFault(DriverFault::DiagnosticsHandoff);
                telemetry_error_.store(true, std::memory_order_relaxed);
                if (telemetry_csv_.is_open()) {
                    telemetry_csv_.close();
                }
                RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                             "Diagnostics worker failed with an unknown exception");
            }
        });
    } catch (const std::exception &e) {
        RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                     "Could not start diagnostics worker: %s", e.what());
        return false;
    }
    return true;
}

bool AuboHardwareInterface::stopDiagWorker()
{
    {
        std::lock_guard<std::mutex> lk(diag_mtx_);
        diag_worker_stop_ = true;
    }
    diag_cv_.notify_all();
    if (diag_worker_.joinable()) {
        try {
            diag_worker_.join();
        } catch (const std::system_error &e) {
            RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                         "Could not join diagnostics worker: %s", e.what());
            return false;
        }
    }
    return true;
}

void AuboHardwareInterface::diagWorkerLoop()
{
    // Sole writer of the telemetry sink, which openTelemetrySink() opened as
    // <path>.partial with a header.  Drains two wait-free rings the RT thread
    // produces into — periodic report-buffer indices and full-rate samples — and
    // on a clean, complete stop atomically renames the partial to the requested
    // path.
    const std::string partial_path = telemetry_csv_path_ + ".partial";
    std::size_t reported_sample_drops = 0;
    std::size_t reported_report_drops = 0;
    std::uint64_t last_written_seq = 0;
    std::uint64_t rows_written = 0;
    std::size_t health_tick = 0;

    auto logger = [&]() {
        return diag_node_ ? diag_node_->get_logger()
                          : rclcpp::get_logger("AuboHardwareInterface");
    };

    // Latch a durable failure and stop writing.  Durability needs NOTHING new
    // written to the (possibly full) filesystem: the trail is invalid simply
    // because .partial is never renamed to the requested path at finalize, so
    // the requested file never appears for an incomplete/failed capture.
    auto fail_sink = [&](const char *reason) {
        if (!telemetry_error_.exchange(true, std::memory_order_relaxed)) {
            RCLCPP_ERROR(logger(),
                         "ServoJ telemetry: %s; '%s' will NOT be finalized (data "
                         "stays in '%s'). Control is unaffected.",
                         reason, telemetry_csv_path_.c_str(),
                         partial_path.c_str());
        }
        if (telemetry_csv_.is_open()) {
            telemetry_csv_.close();
        }
    };

    auto drain_samples = [&]() {
        if (!telemetry_enabled_) {
            return;
        }
        if (telemetry_csv_.is_open() &&
            !telemetry_error_.load(std::memory_order_relaxed)) {
            bool wrote = false;
            sample_queue_.consume_all([&](const ServojSample &s) {
                telemetry_csv_ << formatServojSampleRow(s) << '\n';
                last_written_seq = s.seq;
                ++rows_written;
                wrote = true;
            });
            if (wrote) {
                telemetry_csv_.flush();
                if (!telemetry_csv_.good()) {
                    fail_sink("CSV write/flush failed");
                }
            }
        } else {
            // Sink failed/closed: discard enqueued samples so the ring can't
            // back up.
            sample_queue_.consume_all([](const ServojSample &) {});
        }

        const std::size_t drops =
            sample_dropped_.load(std::memory_order_relaxed);
        if (drops != reported_sample_drops) {
            // A dropped full-rate sample means the trail is incomplete — a
            // completeness-sensitive trial must not be finalized (follow-up
            // finding: trailing drops otherwise leave an apparently complete CSV).
            fail_sink("full-rate samples were dropped (worker starved)");
            RCLCPP_WARN(logger(),
                        "ServoJ telemetry: %zu samples dropped (worker starved)",
                        drops);
            reported_sample_drops = drops;
        }
    };

    auto drain_reports = [&]() {
        ready_report_buffers_.consume_all([&](ReportBufferIndex index) {
            if (diag_node_) {
                // Percentile sort + string formatting happen HERE, off the RT
                // thread (follow-up finding: no diagnostics load on the RT path).
                const auto rep =
                    ServoTimingStats::finalizeReport(report_buffers_[index]);
                RCLCPP_INFO(diag_node_->get_logger(), "%s",
                            ServoTimingStats::formatReport(rep).c_str());
            }
            if (!free_report_buffers_.push(index)) {
                report_dropped_.fetch_add(1, std::memory_order_relaxed);
                report_handoff_fault_.store(true, std::memory_order_release);
                if (diag_node_) {
                    RCLCPP_ERROR(diag_node_->get_logger(),
                                 "Diagnostics free queue rejected a returned buffer");
                }
            }
        });
        const std::size_t rdrops =
            report_dropped_.load(std::memory_order_relaxed);
        if (rdrops != reported_report_drops && diag_node_) {
            RCLCPP_WARN(diag_node_->get_logger(),
                        "ServoJ diagnostics: %zu periodic reports dropped "
                        "(worker stalled)",
                        rdrops);
            reported_report_drops = rdrops;
        }
    };

    for (;;) {
        bool stopping = false;
        {
            std::unique_lock<std::mutex> lk(diag_mtx_);
            // Periodic tick drives draining; the stop flag + cv give a prompt
            // shutdown.  No per-report data crosses this mutex anymore, so the RT
            // thread never contends on it.
            diag_cv_.wait_for(lk, std::chrono::milliseconds(100),
                              [this] { return diag_worker_stop_; });
            stopping = diag_worker_stop_;
        }

        drain_reports();
        drain_samples();
        if (++health_tick % 10 == 0 && diag_node_) {
            RtdeDeliveryStats::Snapshot stats;
            {
                std::lock_guard<std::mutex> lock(rtde_stats_mtx_);
                stats = rtde_delivery_stats_.rawSnapshot();
            }
            stats = RtdeDeliveryStats::finalizeSnapshot(std::move(stats));
            const auto ms = [](RtdeDeliveryStats::Duration duration) {
                return std::chrono::duration<double, std::milli>(duration)
                    .count();
            };
            RCLCPP_INFO(
                diag_node_->get_logger(),
                "rtde_stats requested_hz=%d observed_hz=%.1f callbacks=%llu "
                "valid=%llu interval_ms=mean:%.3f,p95:%.3f,p99:%.3f,max:%.3f "
                "over_10=%llu over_20=%llu over_50=%llu over_100=%llu "
                "malformed_q=%llu malformed_qd=%llu exceptions=%llu",
                rtde_state_rate_, stats.observed_rate_hz,
                static_cast<unsigned long long>(stats.callback_count),
                static_cast<unsigned long long>(stats.valid_sample_count),
                ms(stats.interval_mean), ms(stats.interval_p95),
                ms(stats.interval_p99), ms(stats.lifetime_max_interval),
                static_cast<unsigned long long>(stats.intervals_over_10ms),
                static_cast<unsigned long long>(stats.intervals_over_20ms),
                static_cast<unsigned long long>(stats.intervals_over_50ms),
                static_cast<unsigned long long>(stats.intervals_over_100ms),
                static_cast<unsigned long long>(
                    stats.malformed_position_count),
                static_cast<unsigned long long>(
                    stats.malformed_velocity_count),
                static_cast<unsigned long long>(stats.parser_exception_count));
        }
        if (rtde_fault_snapshot_pending_.exchange(
                false, std::memory_order_acq_rel) &&
            diag_node_) {
            RtdeDeliveryStats::Snapshot fault_stats;
            {
                std::lock_guard<std::mutex> lock(rtde_stats_mtx_);
                fault_stats = rtde_fault_snapshot_;
            }
            fault_stats =
                RtdeDeliveryStats::finalizeSnapshot(std::move(fault_stats));
            std::ostringstream history;
            const std::size_t first = fault_stats.recent_interval_count > 16
                                          ? fault_stats.recent_interval_count - 16
                                          : 0;
            for (std::size_t i = first;
                 i < fault_stats.recent_interval_count; ++i) {
                if (i != first) {
                    history << ',';
                }
                history << std::chrono::duration<double, std::milli>(
                               fault_stats.recent_intervals[i])
                               .count();
            }
            const auto age_text = [](RtdeDeliveryStats::Duration age) {
                if (age == RtdeDeliveryStats::kUnavailableAge) {
                    return std::string("unavailable");
                }
                std::ostringstream text;
                text << std::chrono::duration<double, std::milli>(age).count();
                return text.str();
            };
            RCLCPP_ERROR(diag_node_->get_logger(),
                         "rtde_fault source_age_ms=%s callback_age_ms=%s "
                         "preceding_interval_ms=[%s]",
                         age_text(fault_stats.valid_sample_age).c_str(),
                         age_text(fault_stats.callback_age).c_str(),
                         history.str().c_str());
        }

        if (telemetry_enabled_ &&
            telemetry_error_.load(std::memory_order_relaxed)) {
            RCLCPP_ERROR_THROTTLE(
                logger(), steady_clock_, 5000,
                "ServoJ telemetry invalidated earlier this run; '%s' will not be "
                "finalized (data remains in '%s'). Control is unaffected.",
                telemetry_csv_path_.c_str(), partial_path.c_str());
        }

        if (stopping) {
            drain_reports();
            drain_samples(); // final flush of anything pushed during the wait
            break;
        }
    }

    if (!telemetry_enabled_) {
        return;
    }

    // Finalize (follow-up findings 3/4): rename .partial -> the requested path
    // ONLY if nothing failed and no samples were dropped, so the requested file
    // existing is proof of a complete, valid trail.  A terminal footer records
    // the last seq + row/drop counts for independent cross-checking.
    const std::size_t total_drops =
        sample_dropped_.load(std::memory_order_relaxed);
    bool clean = !telemetry_error_.load(std::memory_order_relaxed) &&
                 total_drops == 0 && telemetry_csv_.is_open();
    if (telemetry_csv_.is_open()) {
        telemetry_csv_ << "# end last_seq=" << last_written_seq
                       << " rows=" << rows_written << " dropped=" << total_drops
                       << " status=" << (clean ? "complete" : "incomplete")
                       << '\n';
        telemetry_csv_.flush();
        if (!telemetry_csv_.good()) {
            clean = false;
        }
        telemetry_csv_.close();
        if (telemetry_csv_.fail()) { // flush/close error sets failbit/badbit
            clean = false;
        }
    }

    if (clean &&
        std::rename(partial_path.c_str(), telemetry_csv_path_.c_str()) == 0) {
        RCLCPP_INFO(logger(),
                    "ServoJ telemetry finalized: %s (%llu rows, 0 drops)",
                    telemetry_csv_path_.c_str(),
                    static_cast<unsigned long long>(rows_written));
    } else {
        RCLCPP_ERROR(logger(),
                     "ServoJ telemetry trail incomplete/failed; left as '%s' (not "
                     "finalized to '%s').",
                     partial_path.c_str(), telemetry_csv_path_.c_str());
    }
}
// 设置rtde输入
bool AuboHardwareInterface::setInput(RtdeClientPtr cli)
{
    // 接口调用: 发布
    // 组合设置输入
    int topic5 = cli->setTopic(
        true,
        { "input_bit_registers0_to_31", "input_bit_registers32_to_63",
          "input_bit_registers64_to_127", "input_int_registers_0" },
        1, 5);
    if (topic5 < 0 || topic5 > 99) {
        RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                     "RTD topic setup returned invalid channel %d",
                     topic5);
        return false;
    }

    std::vector<int> value = { 0x00ff, 0x00, 0x00, 44 };
    const int publish5_rc = cli->publish(
        topic5, [value](arcs::aubo_sdk::OutputBuilder &ro) { ro.push(value); });
    if (publish5_rc != 0) {
        RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                     "RTDE input channel 5 publish failed with SDK code %d",
                     publish5_rc);
        return false;
    }

    int topic6 = cli->setTopic(
        true, { "input_float_registers_0", "input_double_registers_1" }, 1, 6);
    if (topic6 < 0 || topic6 > 99) {
        RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                     "RTD topic setup returned invalid channel %d",
                     topic6);
        return false;
    }

    std::vector<double> value2 = { 3.1, 4.1 };
    const int publish6_rc = cli->publish(
        topic6, [value2](arcs::aubo_sdk::OutputBuilder &ro) { ro.push(value2); });
    if (publish6_rc != 0) {
        RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                     "RTDE input channel 6 publish failed with SDK code %d",
                     publish6_rc);
        return false;
    }
    return true;
}
bool AuboHardwareInterface::configSubscribe(RtdeClientPtr cli)
{
    // 接口调用: 设置 topic1
    int topic1 = cli->setTopic(
        false,
        { "R1_actual_q", "R1_actual_qd", "R1_robot_mode", "R1_safety_mode",
          "runtime_state", "line_number", "R1_actual_TCP_pose" },
        rtde_state_rate_, 1);
    if (topic1 < 0 || topic1 >99) {
        RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                     "RTD topic setup returned invalid channel %d",
                     topic1);
        return false;
    }
    // 接口调用: 订阅
    const auto callback_context = rtde_callback_context_;
    const int subscribe_rc = cli->subscribe(
        topic1, [this, callback_context](InputParser &parser) {
        {
            std::lock_guard<std::mutex> lock(callback_context->mutex);
            if (!callback_context->enabled ||
                callback_context->hardware != this) {
                return;
            }
            ++callback_context->in_flight;
        }
        InFlightCallbackGuard callback_guard(callback_context);
        const auto arrival = RtdeDeliveryStats::Clock::now();
        if (driver_fault_.load(std::memory_order_acquire) != DriverFault::None) {
            return;
        }
        try {
            auto actual_q = parser.popVectorDouble();
            auto joint_velocity = parser.popVectorDouble();
            const auto robot_mode = parser.popRobotModeType();
            const auto safety_mode = parser.popSafetyModeType();
            const auto runtime_state = parser.popRuntimeState();
            const int line = parser.popInt32();
            auto actual_tcp_pose = parser.popVectorDouble();

            const auto validation =
                validateRtdeJointState(actual_q, joint_velocity);
            if (!validation.valid()) {
                {
                    std::lock_guard<std::mutex> lock(rtde_stats_mtx_);
                    rtde_delivery_stats_.recordCallback(arrival);
                    rtde_delivery_stats_.recordMalformed(
                        !validation.position_valid,
                        !validation.velocity_valid);
                }
                latchDriverFault(
                    !validation.position_valid
                        ? DriverFault::RtdeMalformedPosition
                        : DriverFault::RtdeMalformedVelocity);
                return;
            }

            {
                std::lock_guard<std::mutex> lock(rtde_mtx_);
                if (driver_fault_.load(std::memory_order_acquire) !=
                    DriverFault::None) {
                    return;
                }
                actual_q_ = std::move(actual_q);
                joint_velocity_ = std::move(joint_velocity);
                robot_mode_ = robot_mode;
                safety_mode_ = safety_mode;
                runtime_state_ = runtime_state;
                line_ = line;
                actual_TCP_pose_ = std::move(actual_tcp_pose);
                rtde_valid_sample_time_ns_.store(
                    std::chrono::duration_cast<std::chrono::nanoseconds>(
                    arrival.time_since_epoch())
                        .count(),
                    std::memory_order_release);
                rtde_state_watchdog_.markSample(arrival);
                rtde_source_sequence_.fetch_add(1, std::memory_order_release);
                std::lock_guard<std::mutex> stats_lock(rtde_stats_mtx_);
                rtde_delivery_stats_.recordCallback(arrival);
                rtde_delivery_stats_.recordValidSample(arrival);
            }
        } catch (const std::exception &exception) {
            {
                std::lock_guard<std::mutex> lock(rtde_stats_mtx_);
                rtde_delivery_stats_.recordCallback(arrival);
                rtde_delivery_stats_.recordException();
            }
            RCLCPP_ERROR(diag_node_ ? diag_node_->get_logger()
                                    : rclcpp::get_logger(
                                          "AuboHardwareInterface"),
                         "RTDE state parser exception: %s", exception.what());
            latchDriverFault(DriverFault::RtdeParserException);
        } catch (...) {
            {
                std::lock_guard<std::mutex> lock(rtde_stats_mtx_);
                rtde_delivery_stats_.recordCallback(arrival);
                rtde_delivery_stats_.recordException();
            }
            RCLCPP_ERROR(diag_node_ ? diag_node_->get_logger()
                                    : rclcpp::get_logger(
                                          "AuboHardwareInterface"),
                         "RTDE state parser threw an unknown exception");
            latchDriverFault(DriverFault::RtdeParserException);
        }
    });
    if (subscribe_rc != 0) {
        RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                     "RTDE state subscription failed with SDK code %d",
                     subscribe_rc);
        return false;
    }
    rtde_state_topic_ = topic1;
    return true;
}
} // namespace aubo_driver

PLUGINLIB_EXPORT_CLASS(aubo_driver::AuboHardwareInterface,
                       hardware_interface::SystemInterface)
