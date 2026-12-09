// Copyright 2026
// Standalone main for realsense2_camera component; mirrors rclcpp_components node_main
// with common_utils_cpp/ros_spdlog_bridge (same pattern as flexiv_ros2_driver).

#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "class_loader/class_loader.hpp"
#include "common_utils_cpp/ros_spdlog_bridge.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/node_factory.hpp"
#include "rclcpp_components/node_factory_template.hpp"

#define NODE_MAIN_LOGGER_NAME "realsense2_camera"

int main(int argc, char * argv[])
{
  ros_spdlog_bridge::init_before_rclcpp("realsense2_camera");

  rclcpp::InitOptions init_options;
  init_options.auto_initialize_logging(false);

  std::vector<std::string> args;
  try {
    args = rclcpp::init_and_remove_ros_arguments(argc, argv, init_options);
  } catch (const std::exception & e) {
    fprintf(stderr, "rclcpp::init_and_remove_ros_arguments failed: %s\n", e.what());
    return 1;
  }

  ros_spdlog_bridge::init_after_rclcpp();

  rclcpp::Logger logger = rclcpp::get_logger(NODE_MAIN_LOGGER_NAME);
  rclcpp::executors::SingleThreadedExecutor exec;
  rclcpp::NodeOptions options;
  options.arguments(args);

  std::vector<class_loader::ClassLoader *> loaders;
  std::vector<rclcpp_components::NodeInstanceWrapper> node_wrappers;

  const std::string library_name = "librealsense2_camera.so";
  const std::string class_name =
    "rclcpp_components::NodeFactoryTemplate<realsense2_camera::RealSenseNodeFactory>";

  RCLCPP_DEBUG(logger, "Load library %s", library_name.c_str());
  auto loader = new class_loader::ClassLoader(library_name);
  auto classes = loader->getAvailableClasses<rclcpp_components::NodeFactory>();
  for (const auto & clazz : classes) {
    if (clazz.compare(class_name) == 0) {
      RCLCPP_DEBUG(logger, "Instantiate class %s", clazz.c_str());
      std::shared_ptr<rclcpp_components::NodeFactory> node_factory = nullptr;
      try {
        node_factory = loader->createInstance<rclcpp_components::NodeFactory>(clazz);
      } catch (const std::exception & ex) {
        RCLCPP_ERROR(logger, "Failed to load library %s", ex.what());
        delete loader;
        rclcpp::shutdown();
        return 1;
      } catch (...) {
        RCLCPP_ERROR(logger, "Failed to load library");
        delete loader;
        rclcpp::shutdown();
        return 1;
      }
      auto wrapper = node_factory->create_node_instance(options);
      auto node = wrapper.get_node_base_interface();
      node_wrappers.push_back(wrapper);
      exec.add_node(node);
    }
  }
  loaders.push_back(loader);

  exec.spin();

  for (auto wrapper : node_wrappers) {
    exec.remove_node(wrapper.get_node_base_interface());
  }
  node_wrappers.clear();

  rclcpp::shutdown();

  return 0;
}
