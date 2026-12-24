cmake_minimum_required(VERSION 3.8)
project(end_tool_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(plug_interface REQUIRED)

add_executable(end_tool_control_node
  src/end_tool_control_node.cpp
  src/rgi_controller.cpp
  src/tool_control_service.cpp)

target_compile_features(end_tool_control_node PUBLIC cxx_std_17)
target_include_directories(end_tool_control_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(end_tool_control_node
  rclcpp
  sensor_msgs
  std_msgs
  plug_interface)

install(TARGETS end_tool_control_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

ament_package()
