cmake_minimum_required(VERSION 3.8)
project(flexiv_ros2_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(common_utils_cpp REQUIRED)
find_package(rcl REQUIRED)
find_package(rcutils REQUIRED)
find_package(rclcpp REQUIRED)
find_package(fmt REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(anyplug_interfaces REQUIRED)
find_package(std_srvs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(ruckig REQUIRED)
 

set(RDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/thirdParty/flexiv_rdk" CACHE PATH "Flexiv RDK root path")

if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(RDK_LIB_DIR "${RDK_ROOT}/lib/aarch64")
else()
  set(RDK_LIB_DIR "${RDK_ROOT}/lib/x86_64")
endif()

set(RDK_LIB_SEARCH_PATHS "${RDK_LIB_DIR}" "${RDK_ROOT}/lib")

find_library(FLEXIV_RDK_LIB
  NAMES flexiv_rdk
  PATHS ${RDK_LIB_SEARCH_PATHS}
  NO_DEFAULT_PATH
)

if(NOT FLEXIV_RDK_LIB)
  message(FATAL_ERROR "flexiv_rdk library not found in ${RDK_ROOT}/lib")
endif()

get_filename_component(FLEXIV_RDK_LIB_EXT "${FLEXIV_RDK_LIB}" EXT)
set(FLEXIV_RDK_SHARED FALSE)
if(FLEXIV_RDK_LIB_EXT STREQUAL ".so" OR FLEXIV_RDK_LIB_EXT STREQUAL ".dylib")
  set(FLEXIV_RDK_SHARED TRUE)
endif()

find_library(OTG_LIB
  NAMES otg libotg
  PATHS ${RDK_LIB_SEARCH_PATHS}
  NO_DEFAULT_PATH
)

if(NOT OTG_LIB)
  message(FATAL_ERROR "otg library not found in ${RDK_ROOT}/lib")
endif()

set(FLEXIV_RDK_LINK_LIBS "${FLEXIV_RDK_LIB}" "${OTG_LIB}")

# RDK v1.9+ ships a self-contained shared library. Older static RDK builds still
# need the bundled Fast DDS / spdlog / tinyxml2 archives.
if(NOT FLEXIV_RDK_SHARED)
  find_library(FASTRTP_LIB
    NAMES fastrtps
    PATHS ${RDK_LIB_SEARCH_PATHS}
    NO_DEFAULT_PATH
  )
  find_library(FASTCDR_LIB
    NAMES fastcdr
    PATHS ${RDK_LIB_SEARCH_PATHS}
    NO_DEFAULT_PATH
  )
  find_library(TINYXML2_LIB
    NAMES tinyxml2
    PATHS ${RDK_LIB_SEARCH_PATHS}
    NO_DEFAULT_PATH
  )
  find_library(SPDLOG_LIB
    NAMES spdlog
    PATHS ${RDK_LIB_SEARCH_PATHS}
    NO_DEFAULT_PATH
  )
  find_library(FOONATHAN_LIB
    NAMES foonathan_memory-0.7.3 foonathan_memory
    PATHS ${RDK_LIB_SEARCH_PATHS}
    NO_DEFAULT_PATH
  )
  foreach(_rdk_dep FASTRTP_LIB FASTCDR_LIB TINYXML2_LIB SPDLOG_LIB FOONATHAN_LIB)
    if(NOT ${_rdk_dep})
      message(FATAL_ERROR "${_rdk_dep} not found in ${RDK_ROOT}/lib")
    endif()
  endforeach()
  list(APPEND FLEXIV_RDK_LINK_LIBS
    "${FASTRTP_LIB}"
    "${FASTCDR_LIB}"
    "${TINYXML2_LIB}"
    "${SPDLOG_LIB}"
    "${FOONATHAN_LIB}"
  )
endif()

add_executable(flexiv_driver src/driver_node.cpp)
target_include_directories(flexiv_driver PUBLIC 
  "${RDK_ROOT}/include" 
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
target_link_libraries(
  flexiv_driver
  ruckig::ruckig
  yaml-cpp
  Eigen3::Eigen
  ${FLEXIV_RDK_LINK_LIBS}
  OpenSSL::SSL
  OpenSSL::Crypto
  fmt::fmt
)

# Ensure the runtime can find third-party shared libs shipped with the package.
if(FLEXIV_RDK_SHARED)
  set_target_properties(flexiv_driver PROPERTIES
    BUILD_RPATH "${RDK_LIB_DIR}"
    INSTALL_RPATH "$ORIGIN"
  )
  install(FILES "${FLEXIV_RDK_LIB}" DESTINATION lib/${PROJECT_NAME})
else()
  set_target_properties(flexiv_driver PROPERTIES
    INSTALL_RPATH "$ORIGIN/.."
  )
endif()
ament_target_dependencies(
  flexiv_driver
  common_utils_cpp
  rclcpp
  rcl
  rcutils
  geometry_msgs
  std_msgs
  std_srvs
  sensor_msgs
  builtin_interfaces
  anyplug_interfaces
)

install(TARGETS flexiv_driver DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()

