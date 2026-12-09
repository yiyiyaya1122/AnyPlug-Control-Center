cmake_minimum_required(VERSION 3.8)
project(plug_interface)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

set(srv_files
  "srv/MoveToPlugPositionUp.srv"
  "srv/MoveToPlugPose.srv"
  "srv/ComputeFlangeForRotPoint.srv"
  "srv/ComputeGripLinePoint.srv"
  "srv/ComputePlugRotation.srv"
  "srv/StatusRecognition.srv"
  "srv/ArmSwitchModel.srv"
  "srv/SelfTest.srv"
  "srv/ToolDahunnCtrl.srv"
  "srv/ArmToPose.srv"
  "srv/ArmToJoint.srv"
  "srv/ArmMovel.srv"
  "srv/OutPlug.srv"
  "srv/ComputePixelToTcpScale.srv"
  "srv/SavePlugTargetPose.srv"
  "srv/DetectBuckle.srv"
  "srv/CheckObservedServices.srv"
  "srv/GetImage.srv"
  "srv/CameraSetting.srv"
  "srv/MoveToToolRotationPlugPose.srv"
)

set(action_files
  "action/PlugInsertion.action"
)

set(msg_files
  "msg/ServiceStatus.msg"
  "msg/AlignedRgbd.msg"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${srv_files}
  ${action_files}
  ${msg_files}
  DEPENDENCIES action_msgs builtin_interfaces geometry_msgs sensor_msgs std_msgs
)


ament_export_dependencies(rosidl_default_runtime)
ament_package()
