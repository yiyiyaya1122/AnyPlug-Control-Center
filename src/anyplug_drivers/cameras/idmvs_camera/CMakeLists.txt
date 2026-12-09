cmake_minimum_required(VERSION 3.8)
project(idmvs_camera)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)

set(IDMVS_SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/thirdParty/MvCodeReaderSDK"
  CACHE PATH "Hikrobot MvCodeReader SDK root")
set(IDMVS_SDK_INCLUDE "${IDMVS_SDK_ROOT}/Include")

if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(IDMVS_SDK_LIB_DIR "${IDMVS_SDK_ROOT}/Libs/aarch64")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "arm")
  set(IDMVS_SDK_LIB_DIR "${IDMVS_SDK_ROOT}/Libs/linux32")
else()
  set(IDMVS_SDK_LIB_DIR "${IDMVS_SDK_ROOT}/Libs/linux64")
endif()

if(NOT EXISTS "${IDMVS_SDK_INCLUDE}/MvCodeReaderCtrl.h")
  message(FATAL_ERROR "IDMVS SDK headers not found in ${IDMVS_SDK_INCLUDE}")
endif()

find_library(IDMVS_CTRL_LIB
  NAMES MvCodeReaderCtrl
  PATHS ${IDMVS_SDK_LIB_DIR}
  NO_DEFAULT_PATH)
find_library(IDMVS_GIGE_LIB
  NAMES MVGigEVision
  PATHS ${IDMVS_SDK_LIB_DIR}
  NO_DEFAULT_PATH)
find_library(IDMVS_SMT_LIB
  NAMES MvSmtDevCtrl
  PATHS ${IDMVS_SDK_LIB_DIR}
  NO_DEFAULT_PATH)

if(NOT IDMVS_CTRL_LIB OR NOT IDMVS_GIGE_LIB OR NOT IDMVS_SMT_LIB)
  message(FATAL_ERROR "IDMVS SDK libraries not found in ${IDMVS_SDK_LIB_DIR}")
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/ReadCode.srv"
)

add_library(idmvs_sdk INTERFACE)
target_include_directories(idmvs_sdk INTERFACE
  $<BUILD_INTERFACE:${IDMVS_SDK_INCLUDE}>
  $<INSTALL_INTERFACE:include>)
target_link_directories(idmvs_sdk INTERFACE
  $<BUILD_INTERFACE:${IDMVS_SDK_LIB_DIR}>
  $<INSTALL_INTERFACE:lib>)
target_link_libraries(idmvs_sdk INTERFACE
  MvCodeReaderCtrl
  pthread
  dl)

add_executable(idmvs_reader_node src/idmvs_reader_node.cpp)
ament_target_dependencies(idmvs_reader_node rclcpp)
target_include_directories(idmvs_reader_node PRIVATE ${IDMVS_SDK_INCLUDE})
target_link_directories(idmvs_reader_node PRIVATE ${IDMVS_SDK_LIB_DIR})
target_link_libraries(idmvs_reader_node
  MvCodeReaderCtrl
  pthread
  dl)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(idmvs_reader_node "${cpp_typesupport_target}")
set_target_properties(idmvs_reader_node PROPERTIES
  BUILD_RPATH "${IDMVS_SDK_LIB_DIR}"
  INSTALL_RPATH "$ORIGIN/.."
)

install(
  DIRECTORY ${IDMVS_SDK_INCLUDE}/
  DESTINATION include)
install(
  FILES
    ${IDMVS_CTRL_LIB}
    ${IDMVS_GIGE_LIB}
    ${IDMVS_SMT_LIB}
    ${IDMVS_SDK_LIB_DIR}/CodeReaderSdkConfig.ini
  DESTINATION lib)
install(
  DIRECTORY ${IDMVS_SDK_ROOT}/Res/Demo/linux64/
  DESTINATION share/${PROJECT_NAME}/demo
  USE_SOURCE_PERMISSIONS)
if(EXISTS "${IDMVS_SDK_ROOT}/Docs")
  install(
    DIRECTORY ${IDMVS_SDK_ROOT}/Docs/
    DESTINATION share/${PROJECT_NAME}/doc)
else()
  message(STATUS "IDMVS Docs/ not found; skip installing manuals (optional)")
endif()
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})
install(TARGETS idmvs_reader_node
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS idmvs_sdk EXPORT export_${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_libraries(MvCodeReaderCtrl MVGigEVision MvSmtDevCtrl)
ament_export_dependencies(rclcpp rosidl_default_runtime)

ament_package()
