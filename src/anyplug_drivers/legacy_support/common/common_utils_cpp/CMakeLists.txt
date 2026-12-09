cmake_minimum_required(VERSION 3.8)
project(common_utils_cpp)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl REQUIRED)
find_package(rcutils REQUIRED)
find_package(spdlog_vendor REQUIRED)
find_package(spdlog REQUIRED)

add_library(common_utils_cpp_lib SHARED src/coredump.cpp)
set_target_properties(common_utils_cpp_lib PROPERTIES
  OUTPUT_NAME ${PROJECT_NAME}
  EXPORT_NAME ${PROJECT_NAME})
target_include_directories(common_utils_cpp_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(common_utils_cpp_lib rclcpp)
target_compile_definitions(common_utils_cpp_lib PRIVATE BOOST_STACKTRACE_USE_BACKTRACE)
target_link_libraries(common_utils_cpp_lib backtrace dl)

install(DIRECTORY include/ DESTINATION include)
install(
  TARGETS common_utils_cpp_lib
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_libraries(common_utils_cpp_lib)
ament_export_dependencies(
  rclcpp
  rcl
  rcutils
  spdlog_vendor)

ament_package()
