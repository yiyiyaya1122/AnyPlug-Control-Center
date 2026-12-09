cmake_minimum_required(VERSION 3.8)
project(flexiv_ros2_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

set(msg_files
  "msg/FlexivJointState.msg"
  "msg/FlexivTcpState.msg"
  "msg/FlexivState.msg"
)

set(srv_files
  "srv/ExecutePrimitive.srv"
  "srv/ExecutePlan.srv"
  "srv/EnableCartTracking.srv"
  "srv/EnableJointTracking.srv"
  "srv/EnableFreeDrive.srv"
  "srv/MoveL.srv"
  "srv/MovePtp.srv"
  "srv/MoveJ.srv"
  "srv/ForceHybrid.srv"
  "srv/SetCartesianImpedance.srv"
  "srv/StopRobot.srv"
  "srv/SetOutput.srv"
  "srv/SelfTest.srv"
  "srv/MovePtpWithForce.srv"
  "srv/MoveLWithForce.srv"
  "srv/SearchHole.srv"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

