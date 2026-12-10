cmake_minimum_required(VERSION 3.8)
project(anyplug_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DeviceStatus.msg"
  "msg/WorkcellStatus.msg"
  "srv/ManageDevice.srv"
  "msg/WaypointTask.msg"
  "msg/WaypointCatalog.msg"
  "action/RunWaypoints.action"
  DEPENDENCIES std_msgs
)
ament_export_dependencies(rosidl_default_runtime)

ament_package()
