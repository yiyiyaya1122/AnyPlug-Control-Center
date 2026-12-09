#include "berxel_camera_ros2_driver.h"

#include <exception>

#include "common_utils_cpp/coredump.hpp"
#include "common_utils_cpp/ros_spdlog_bridge.hpp"

int main(int argc, char * argv[])
{
    ros_spdlog_bridge::init_before_rclcpp("berxel_camera_ros2");

    rclcpp::InitOptions init_options;
    init_options.auto_initialize_logging(false);
    rclcpp::init(argc, argv, init_options);

    ros_spdlog_bridge::init_after_rclcpp();

    try {
        auto node = std::make_shared<berxel_ros2::BerxelCameraDriver>();
        ROS2_USE_CORE_DUMP(node);
        node->init();
        rclcpp::spin(node);
    } catch (const std::exception & exception) {
        RCLCPP_FATAL(rclcpp::get_logger("berxel_camera_ros2"), "%s", exception.what());
        spdlog::shutdown();
        rclcpp::shutdown();
        return 1;
    }
    spdlog::shutdown();
    rclcpp::shutdown();
    return 0;
}