#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "end_tool_control/tool_control_service.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto tool = std::make_shared<end_tool_control::ToolControlService>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(tool);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
