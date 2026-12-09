cmake_minimum_required(VERSION 3.5)
project(berxel_camera_ros2)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(CMAKE_SYSTEM_NAME MATCHES "Linux")
  set(CMAKE_CXX_FLAGS "-O2 -fPIE -fPIC -D_FORTIFY_SOURCE=2 -fstack-protector -Wformat -Wformat-security -Wall ${CMAKE_CXX_FLAGS}")
else()
  set(CMAKE_CXX_FLAGS "-O2 -fPIE -fPIC -D_FORTIFY_SOURCE=2 -fstack-protector -Wall ${CMAKE_CXX_FLAGS}")
endif()

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(common_utils_cpp REQUIRED)
find_package(fmt REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc)
find_package(plug_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)

set(BERXEL_SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/thirdParty/berxel_sdk" CACHE PATH "Berxel SDK root path")
set(BERXEL_SDK_INCLUDE "${BERXEL_SDK_ROOT}/Include")
set(BERXEL_SDK_LIB_DIR "${BERXEL_SDK_ROOT}/libs")

if(NOT EXISTS "${BERXEL_SDK_INCLUDE}/BerxelHawkContext.h")
  message(FATAL_ERROR "Berxel SDK not found in ${BERXEL_SDK_ROOT}")
endif()

find_library(BERXEL_HAWK_LIB
  NAMES BerxelHawk
  PATHS ${BERXEL_SDK_LIB_DIR}
  NO_DEFAULT_PATH
)

if(NOT BERXEL_HAWK_LIB)
  message(FATAL_ERROR "libBerxelHawk.so not found in ${BERXEL_SDK_LIB_DIR}")
endif()

add_executable(${PROJECT_NAME}
  include/berxel_camera_ros2_driver.h
  include/aligned_rgbd_publisher.h
  src/aligned_rgbd_publisher.cpp
  src/berxel_camera_ros2_driver.cpp
  src/berxel_camera_ros2_node.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  include
  ${BERXEL_SDK_INCLUDE}
  ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME} ${BERXEL_HAWK_LIB} fmt::fmt ${OpenCV_LIBS})

set_target_properties(${PROJECT_NAME} PROPERTIES
  INSTALL_RPATH "$ORIGIN/.."
)

ament_target_dependencies(${PROJECT_NAME}
  common_utils_cpp
  image_transport
  plug_interface
  rclcpp
  std_msgs
  sensor_msgs
  tf2
  tf2_ros
)

install(TARGETS ${PROJECT_NAME}
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

if(CMAKE_SYSTEM_NAME MATCHES "Linux")
  file(GLOB BERXEL_SHARED_LIBS "${BERXEL_SDK_LIB_DIR}/*.so*")
  file(GLOB BERXEL_SDK_DATA "${BERXEL_SDK_LIB_DIR}/*.bin" "${BERXEL_SDK_LIB_DIR}/*.ini")
  file(GLOB BERXEL_SDK_HEADERS "${BERXEL_SDK_INCLUDE}/*.h")
  install(FILES ${BERXEL_SHARED_LIBS} ${BERXEL_SDK_DATA} DESTINATION lib)
  install(FILES ${BERXEL_SDK_HEADERS} DESTINATION include)
  install(
    DIRECTORY ${BERXEL_SDK_ROOT}/samples/bin/
    DESTINATION share/${PROJECT_NAME}/berxel_sdk/bin
    USE_SOURCE_PERMISSIONS
  )
else()
  file(GLOB_RECURSE BERXEL_SHARED_LIBS "${BERXEL_SDK_ROOT}/libs/*")
  install(FILES ${BERXEL_SHARED_LIBS} DESTINATION lib/${PROJECT_NAME})
endif()

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY
  rviz
  DESTINATION share/${PROJECT_NAME}/
)

install(PROGRAMS
  scripts/depth_qa.py
  scripts/depth_click_view.py
  scripts/set_camera_ip.sh
  DESTINATION share/${PROJECT_NAME}/scripts
)

ament_package()
