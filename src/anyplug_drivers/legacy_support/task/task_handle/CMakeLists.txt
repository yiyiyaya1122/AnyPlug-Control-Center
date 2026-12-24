cmake_minimum_required(VERSION 3.8)
project(task_handle)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(anyplug_interfaces REQUIRED)
find_package(plug_interface REQUIRED)
find_package(common_utils_cpp REQUIRED)
find_package(spdlog_vendor REQUIRED)
find_package(spdlog REQUIRED)

add_executable(task_handle_node
  src/task_handle_node.cpp
  src/arm_control_service.cpp
  src/keyboard_controller.cpp
  src/observed_services_monitor.cpp
  src/plug_motion_service.cpp
  src/tool_control_service.cpp)

target_compile_features(task_handle_node PUBLIC cxx_std_17)
target_compile_options(task_handle_node PRIVATE -g)
target_include_directories(task_handle_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(task_handle_node
  rclcpp
  std_msgs
  std_srvs
  sensor_msgs
  geometry_msgs
  anyplug_interfaces
  plug_interface
  common_utils_cpp
  spdlog_vendor)
target_link_libraries(task_handle_node spdlog::spdlog common_utils_cpp::common_utils_cpp)

install(TARGETS task_handle_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
