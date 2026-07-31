#include <thread>
#include <memory>

// ROS includes
#include "controller_manager/controller_manager.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/thread_priority.hpp"

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    std::shared_ptr<rclcpp::Executor> e =
        std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    // create controller manager instance
    auto controller_manager =
        std::make_shared<controller_manager::ControllerManager>(
            e, "controller_manager");

    bool use_sim_time = false;
    controller_manager->get_parameter("use_sim_time", use_sim_time);
    if (use_sim_time) {
        RCLCPP_FATAL(
            controller_manager->get_logger(),
            "aubo_ros2_control_node requires use_sim_time=false: ServoJ telemetry "
            "timestamps use the physical system/ROS clock");
        rclcpp::shutdown();
        return 1;
    }
    const auto use_sim_time_guard =
        controller_manager->add_on_set_parameters_callback(
            [](const std::vector<rclcpp::Parameter> &parameters) {
                rcl_interfaces::msg::SetParametersResult result;
                result.successful = true;
                for (const auto &parameter : parameters) {
                    if (parameter.get_name() == "use_sim_time" &&
                        parameter.as_bool()) {
                        result.successful = false;
                        result.reason =
                            "Aubo ServoJ telemetry requires use_sim_time=false";
                        break;
                    }
                }
                return result;
            });
    (void)use_sim_time_guard;

    // control loop thread
    std::thread control_loop([controller_manager]() {
        if (!realtime_tools::configure_sched_fifo(50)) {
            RCLCPP_WARN(controller_manager->get_logger(),
                        "Could not enable FIFO RT scheduling policy");
        }

        // for calculating sleep time
        auto const period = std::chrono::nanoseconds(
            1'000'000'000 / controller_manager->get_update_rate());
        auto next_iteration_time = std::chrono::steady_clock::now();

        // Cadence and elapsed durations must remain monotonic even if wall time
        // is corrected. ROS time is sampled separately for controller stamps.
        auto previous_iteration_time = std::chrono::steady_clock::now();

        while (rclcpp::ok()) {
            const auto iteration_time = std::chrono::steady_clock::now();
            const auto measured_period = rclcpp::Duration::from_nanoseconds(
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    iteration_time - previous_iteration_time)
                    .count());
            previous_iteration_time = iteration_time;
            const auto current_time = controller_manager->now();

            // execute update loop
            controller_manager->read(current_time, measured_period);
            controller_manager->update(current_time, measured_period);
            controller_manager->write(current_time, measured_period);

            // wait until we hit the end of the period
            next_iteration_time += period;
            std::this_thread::sleep_until(next_iteration_time);
        }
    });

    // spin the executor with controller manager node
    e->add_node(controller_manager);
    e->spin();

    // wait for control loop to finish
    control_loop.join();

    // shutdown
    rclcpp::shutdown();

    return 0;
}
