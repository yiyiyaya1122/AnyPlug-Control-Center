cmake_minimum_required(VERSION 3.8)
project(rgi_gripper_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

find_path(LIBMODBUS_INCLUDE_DIR NAMES modbus/modbus.h)
find_library(LIBMODBUS_LIBRARY NAMES modbus)
if(NOT LIBMODBUS_INCLUDE_DIR OR NOT LIBMODBUS_LIBRARY)
  message(FATAL_ERROR
    "libmodbus not found (modbus/modbus.h or libmodbus). "
    "On Debian/Ubuntu: sudo apt install libmodbus-dev")
endif()

find_package(common_utils_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl REQUIRED)
find_package(rcutils REQUIRED)
find_package(fmt REQUIRED)
find_package(spdlog_vendor REQUIRED)
find_package(spdlog REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rgi_gripper_interfaces REQUIRED)
find_package(plug_interface REQUIRED)
add_library(rgi_modbus STATIC src/modbus_session.cpp)
target_include_directories(rgi_modbus PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${LIBMODBUS_INCLUDE_DIR})
target_link_libraries(rgi_modbus PUBLIC ${LIBMODBUS_LIBRARY})
target_compile_features(rgi_modbus PUBLIC cxx_std_17)

function(add_rgi_node target src_file use_plug_interface)
  add_executable(${target} ${src_file})
  target_include_directories(${target} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(${target} rgi_modbus fmt::fmt spdlog::spdlog)
  set(deps
    common_utils_cpp
    rclcpp
    rcl
    rcutils
    spdlog_vendor
    sensor_msgs
    std_msgs
    std_srvs
    rgi_gripper_interfaces)
  if(use_plug_interface)
    list(APPEND deps plug_interface)
  endif()
  ament_target_dependencies(${target} ${deps})
  target_compile_features(${target} PUBLIC cxx_std_17)
  install(TARGETS ${target} DESTINATION lib/${PROJECT_NAME})
endfunction()

add_rgi_node(driver_node src/driver_node.cpp OFF)
add_rgi_node(driver_rot_node src/driver_rot_node.cpp ON)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
