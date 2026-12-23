cmake_minimum_required(VERSION 3.8)
project(anyplug_tasks)
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(anyplug_interfaces REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)

add_library(anyplug_bt_nodes SHARED src/bt_nodes.cpp)
target_compile_features(anyplug_bt_nodes PRIVATE cxx_std_17)
target_compile_definitions(anyplug_bt_nodes PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(anyplug_bt_nodes behaviortree_cpp rclcpp)

add_executable(task_server src/task_server.cpp)
target_compile_features(task_server PRIVATE cxx_std_17)
ament_target_dependencies(task_server ament_index_cpp anyplug_interfaces behaviortree_cpp
  rclcpp rclcpp_action)

install(TARGETS task_server DESTINATION lib/${PROJECT_NAME})
install(TARGETS anyplug_bt_nodes
  ARCHIVE DESTINATION share/${PROJECT_NAME}/bt_plugins
  LIBRARY DESTINATION share/${PROJECT_NAME}/bt_plugins
  RUNTIME DESTINATION share/${PROJECT_NAME}/bt_plugins)
install(DIRECTORY config behavior_trees launch DESTINATION share/${PROJECT_NAME})
ament_package()
