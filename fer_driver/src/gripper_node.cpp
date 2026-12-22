#include "fer_driver/franka_gripper.hpp"
#include "fer_driver/driver_errors.hpp"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    try {
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
        executor.add_node(std::make_shared<fer::FrankaGripper>());
        executor.spin();
    } catch (const std::exception& exception) {
        const auto message = fer::ConnectionErrorMessage(exception.what());
        RCLCPP_FATAL(rclcpp::get_logger("fer_gripper"), "%s", message.c_str());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
