/// [Step 1] 依赖 — ROS2 C++ 日志/信号/核心节点
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <spdlog/spdlog.h>

#include "common_utils_cpp/arm_flexiv_utils.hpp"
#include "common_utils_cpp/coredump.hpp"
#include "common_utils_cpp/ros_spdlog_bridge.hpp"
#include "task_handle/arm_control_service.hpp"
#include "task_handle/keyboard_controller.hpp"
#include "task_handle/observed_services_monitor.hpp"
#include "task_handle/plug_motion_service.hpp"
#include "task_handle/tool_control_service.hpp"

namespace
{
/// [Step 2] 全局 CoreDump 实例，信号捕获回溯栈
static plug::CoreDump coredump_(nullptr);
}

int main(int argc, char ** argv)
{
  /// [Step 3] spdlog 日志初始化（文件+终端）
  ros_spdlog_bridge::init_before_rclcpp("task_handle_node");
  rclcpp::InitOptions init_options;
  init_options.auto_initialize_logging(false);  // 交由 bridge 接管，禁止 rclcpp 自己初始化
  rclcpp::init(argc, argv, init_options);
  ros_spdlog_bridge::init_after_rclcpp();

  /// [Step 4] 创建机械臂控制节点（= Python arm_flexiv_utils.ArmControl）
  auto arm_control = std::make_shared<common_utils_cpp::ArmControl>("arm_control");
  coredump_.SetLogfunc([arm_control](const std::string & msg) {
    RCLCPP_ERROR(arm_control->get_logger(), "%s", msg.c_str());
  });

  /// [Step 5] 依次创建 Keyboard/RGI/Arm/Tool/Plug/Observed 各业务节点
  auto keyboard_node = std::make_shared<task_handle::KeyboardController>(arm_control);
  auto arm_control_service = std::make_shared<task_handle::ArmControlService>(arm_control);
  auto tool_control_service = std::make_shared<task_handle::ToolControlService>(keyboard_node->rgi_rot());
  auto plug_motion_service = std::make_shared<task_handle::PlugMotionService>(
    arm_control, keyboard_node->rgi_rot());
  auto observed_services_monitor = std::make_shared<task_handle::ObservedServicesMonitor>();

  /// [Step 6] 多线程执行器上添加全部节点
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 8);
  executor.add_node(keyboard_node);
  executor.add_node(arm_control);
  executor.add_node(keyboard_node->rgi_rot());
  executor.add_node(arm_control_service);
  executor.add_node(tool_control_service);
  executor.add_node(plug_motion_service);
  executor.add_node(observed_services_monitor);

  /// [Step 7] spin 直到 Ctrl-C 退出，最后回收资源
  try {
    executor.spin();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(keyboard_node->get_logger(), "Shutdown by exception: %s", e.what());
  }

  coredump_.SetLogfunc(nullptr);
  spdlog::shutdown();
  rclcpp::shutdown();
  return 0;
}
