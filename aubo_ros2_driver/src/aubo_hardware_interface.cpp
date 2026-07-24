#include "aubo_hardware_interface.h"
#include <pluginlib/class_list_macros.hpp>
#include "rclcpp/rclcpp.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include <ctime>
#include <chrono>
#include <cmath>
namespace aubo_driver {

AuboHardwareInterface::~AuboHardwareInterface()
{
    stopDiagWorker();
    stopServoMode();
}
bool AuboHardwareInterface::OnActive()
{
    const std::string robot_ip_ = info_.hardware_parameters["robot_ip"];
    rpc_client_ = std::make_shared<RpcClient>();

    rpc_client_->setRequestTimeout(1000);
    // 接口调用: 连接到 RPC 服务
    rpc_client_->connect(robot_ip_, 30004);
    // 接口调用: 登录
    rpc_client_->login("aubo", "123456");

    rtde_client_ = std::make_shared<RtdeClient>();
    // 接口调用: 连接到 RTDE 服务
    rtde_client_->connect(robot_ip_, 30010);
    // 接口调用: 登录
    rtde_client_->login("aubo", "123456");
    int topic = rtde_client_->setTopic(false, { "R1_message" }, 200, 0);
    if (topic < 0) {
        std::cout << "Set topic fail!" << std::endl;
    }
    rtde_client_->subscribe(topic, [](InputParser &parser) {
        arcs::common_interface::RobotMsgVector msgs;
        msgs = parser.popRobotMsgVector();
        for (size_t i = 0; i < msgs.size(); i++) {
            auto &msg = msgs[i];
        }
    });
    robot_name_ = rpc_client_->getRobotNames().front();

    rpc_client_->getRobotInterface(robot_name_)
    ->getRobotConfig()
    ->setHardwareCustomParameters("[joint_func] \n vff_enable = false\n");

    std::cout << "vff_enable = false" << std::endl;

    // 设置rtde输入
    setInput(rtde_client_);

    // 配置输出
    configSubscribe(rtde_client_);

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
    servoj_time_ = 0.005; // default matches the 200 Hz control loop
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
    RCLCPP_INFO(
        diag_node_->get_logger(),
        "servoj_config t=%.4f a=%.3f v=%.3f lookahead=%.3f gain=%d window=%zu",
        servoj_time_, kServojAcc, kServojVel, kServojLookahead, kServojGain,
        report_window_cycles_);

    startDiagWorker();

    OnActive();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    readActualQ();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    if (!initialized_) {
        //获取初始状态
        aubo_position_commands_ = actual_q_copy_;
        initialized_ = true;
    }
    return hardware_interface::CallbackReturn::SUCCESS;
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
        position_command_active_ = false;
        if (stopServoMode() != 0) {
            RCLCPP_ERROR(rclcpp::get_logger("AuboHardwareInterface"),
                         "Failed to release Aubo servo mode");
            return hardware_interface::return_type::ERROR;
        }
        RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"),
                    "Position controller released servo mode; state feedback remains active");
    }

    if (starts_position) {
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
        position_command_active_ = true;
        RCLCPP_INFO(rclcpp::get_logger("AuboHardwareInterface"),
                    "Position controller acquired servo mode at the measured joint pose");
    }

    return hardware_interface::return_type::OK;
}

hardware_interface::return_type AuboHardwareInterface::read(
    const rclcpp::Time &time, const rclcpp::Duration &period)
{
    readActualQ();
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
    if (!position_command_active_) {
        return hardware_interface::return_type::OK;
    }

    if (timing_fault_latched_) {
        RCLCPP_ERROR_THROTTLE(
            diag_node_ ? diag_node_->get_logger()
                       : rclcpp::get_logger("AuboHardwareInterface"),
            steady_clock_, 1000,
            "ServoJ timing fault latched; refusing to stream. Fix "
            "update_rate/servoj_time and restart the driver.");
        return hardware_interface::return_type::ERROR;
    }

    if (robot_mode_ == RobotModeType::Running && (safety_mode_ ==
        SafetyModeType::Normal || safety_mode_ == SafetyModeType::ReducedMode)) {
        ServojCallResult res;
        bool ok = true;
        try {
            res = Servoj(aubo_position_commands_);
        } catch (const std::exception &e) {
            ok = false;
            timing_stats_.recordException(period.seconds());
            if (diag_node_) {
                RCLCPP_ERROR_THROTTLE(diag_node_->get_logger(), steady_clock_,
                                      1000, "servoj exception: %s", e.what());
            }
        }

        if (ok) {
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
                RCLCPP_ERROR(
                    diag_node_ ? diag_node_->get_logger()
                               : rclcpp::get_logger("AuboHardwareInterface"),
                    "ServoJ timing mismatch: measured %.2f ms vs t=%.2f ms "
                    "sustained; latching fault and stopping stream.",
                    mean_period * 1000.0, servoj_time_ * 1000.0);
                return hardware_interface::return_type::ERROR;
            }
        }

        // Throttled report (self-gating on cycle count, resets on emit).  The
        // snapshot is cheap and bounded; the string formatting and /rosout
        // publish are handed to the off-RT diagnostics worker so they add no
        // timing load to this control thread (remediation plan Phase 2A).
        if (diag_node_ &&
            timing_stats_.cycleCount() >= report_window_cycles_) {
            const auto report = timing_stats_.snapshotAndReset();
            {
                std::lock_guard<std::mutex> lk(diag_mtx_);
                diag_reports_.push_back(report);
                while (diag_reports_.size() > kMaxPendingReports) {
                    diag_reports_.pop_front();
                }
            }
            diag_cv_.notify_one();
        }
    }else{
        // 机器人状态异常
        RCLCPP_WARN_STREAM(
            rclcpp::get_logger("AuboHardwareInterface"),
            "Robot not in valid state for motion command. Plz check&fix robot status firstly then restart driver"
            << "robot_mode_: " << static_cast<int>(robot_mode_)
            << ", safety_mode_: " << static_cast<int>(safety_mode_));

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
    // 接口调用 : 获取机器人的名字
    auto robot_name = rpc_client_->getRobotNames().front();

    //开启servo模式
    rpc_client_->getRobotInterface(robot_name)
        ->getMotionControl()
        ->setServoMode(true);
    int i = 0;
    while (!rpc_client_->getRobotInterface(robot_name)
                ->getMotionControl()
                ->isServoModeEnabled()) {
        if (i++ > 5) {
            std::cout << "Servo Mode enable fail! Servo Mode is "
                      << rpc_client_->getRobotInterface(robot_name)
                             ->getMotionControl()
                             ->isServoModeEnabled()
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
    // 接口调用 : 获取机器人的名字
    auto robot_name = rpc_client_->getRobotNames().front();

    while (!rpc_client_->getRobotInterface(robot_name)
                ->getRobotState()
                ->isSteady()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    // 关闭servo模式
    int i = 0;
    rpc_client_->getRobotInterface(robot_name)
        ->getMotionControl()
        ->setServoMode(false);
    while (rpc_client_->getRobotInterface(robot_name)
               ->getMotionControl()
               ->isServoModeEnabled()) {
        if (i++ > 5) {
            std::cout << "Servo Mode disable fail! Servo Mode is "
                      << rpc_client_->getRobotInterface(robot_name)
                             ->getMotionControl()
                             ->isServoModeEnabled()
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

    // 接口调用 : 获取机器人的名字
    auto robot_name = rpc_client_->getRobotNames().front();

    std::vector<double> traj(6, 0);
    for (size_t i = 0; i < traj.size(); i++) {
        traj[i] = joint_position_command[i];
    }

    if(!rpc_client_->getRobotInterface(robot_name)
                ->getMotionControl()
                ->isServoModeEnabled()){

        rpc_client_->getRobotInterface(robot_name)
        ->getMotionControl()
        ->setServoMode(true);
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
        const auto rpc_start = std::chrono::steady_clock::now();
        servoJoint_num = rpc_client_->getRobotInterface(robot_name)
                             ->getMotionControl()
                             ->servoJoint(traj, kServojAcc, kServojVel,
                                          servoj_time_, kServojLookahead,
                                          kServojGain);
        result.rpc_duration_s =
            std::chrono::duration<double>(
                std::chrono::steady_clock::now() - rpc_start)
                .count();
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
    result.total_duration_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      t_start)
            .count();
    return result;
}

void AuboHardwareInterface::startDiagWorker()
{
    if (diag_worker_.joinable()) {
        return; // already running (on_activate may be entered more than once)
    }
    {
        std::lock_guard<std::mutex> lk(diag_mtx_);
        diag_worker_stop_ = false;
        diag_reports_.clear();
    }
    diag_worker_ = std::thread(&AuboHardwareInterface::diagWorkerLoop, this);
}

void AuboHardwareInterface::stopDiagWorker()
{
    {
        std::lock_guard<std::mutex> lk(diag_mtx_);
        diag_worker_stop_ = true;
    }
    diag_cv_.notify_all();
    if (diag_worker_.joinable()) {
        diag_worker_.join();
    }
}

void AuboHardwareInterface::diagWorkerLoop()
{
    for (;;) {
        std::deque<ServoTimingStats::Report> batch;
        {
            std::unique_lock<std::mutex> lk(diag_mtx_);
            diag_cv_.wait(lk, [this] {
                return diag_worker_stop_ || !diag_reports_.empty();
            });
            if (diag_worker_stop_ && diag_reports_.empty()) {
                return;
            }
            batch.swap(diag_reports_);
        }
        // Formatting and the /rosout publish happen here, off the RT thread.
        for (const auto &report : batch) {
            if (diag_node_) {
                RCLCPP_INFO(diag_node_->get_logger(), "%s",
                            ServoTimingStats::formatReport(report).c_str());
            }
        }
    }
}
// 设置rtde输入
void AuboHardwareInterface::setInput(RtdeClientPtr cli)
{
    // 接口调用: 发布
    // 组合设置输入
    int topic5 = cli->setTopic(
        true,
        { "input_bit_registers0_to_31", "input_bit_registers32_to_63",
          "input_bit_registers64_to_127", "input_int_registers_0" },
        1, 5);

    std::vector<int> value = { 0x00ff, 0x00, 0x00, 44 };
    cli->publish(
        5, [value](arcs::aubo_sdk::OutputBuilder &ro) { ro.push(value); });

    int topic6 = cli->setTopic(
        true, { "input_float_registers_0", "input_double_registers_1" }, 1, 6);

    std::vector<double> value2 = { 3.1, 4.1 };
    cli->publish(
        6, [value2](arcs::aubo_sdk::OutputBuilder &ro) { ro.push(value2); });
}
void AuboHardwareInterface::configSubscribe(RtdeClientPtr cli)
{
    // 接口调用: 设置 topic1
    int topic1 = cli->setTopic(
        false,
        { "R1_actual_q", "R1_actual_qd", "R1_robot_mode", "R1_safety_mode",
          "runtime_state", "line_number", "R1_actual_TCP_pose" },
        500, 0);
    // 接口调用: 订阅
    cli->subscribe(topic1, [this](InputParser &parser) {
        std::unique_lock<std::mutex> lck(rtde_mtx_);
        actual_q_ = parser.popVectorDouble();
        joint_velocity_ = parser.popVectorDouble();
        robot_mode_ = parser.popRobotModeType();
        safety_mode_ = parser.popSafetyModeType();
        runtime_state_ = parser.popRuntimeState();
        line_ = parser.popInt32();
        actual_TCP_pose_ = parser.popVectorDouble();
    });
}
} // namespace aubo_driver

PLUGINLIB_EXPORT_CLASS(aubo_driver::AuboHardwareInterface,
                       hardware_interface::SystemInterface)
