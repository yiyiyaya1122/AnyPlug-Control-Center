/// [Step 1] 依赖 — 服务定义、工具控制、字符串处理
#include "task_handle/arm_control_service.hpp"

#include <algorithm>

namespace task_handle
{

namespace
{
/// [Step 2] 字符串辅助：转小写 + 去首尾空白（等价 Python lower().strip()）
std::string lower_trim(std::string text)
{
  text.erase(0, text.find_first_not_of(" \t\n\r") == std::string::npos
    ? text.size() : text.find_first_not_of(" \t\n\r"));
  while (!text.empty() && std::isspace(static_cast<unsigned char>(text.back()))) {
    text.pop_back();
  }
  std::transform(text.begin(), text.end(), text.begin(), ::tolower);
  return text;
}
}  // namespace

/// [Step 3] 构造函数：绑定 arm_control 并创建 5 个服务端
ArmControlService::ArmControlService(std::shared_ptr<common_utils_cpp::ArmControl> arm_control)
: rclcpp::Node("arm_control_service"), arm_control_(std::move(arm_control))
{
  switch_srv_ = create_service<plug_interface::srv::ArmSwitchModel>(
    "~/arm_switch_model",
    std::bind(&ArmControlService::handle_arm_switch_model, this, std::placeholders::_1, std::placeholders::_2));
  pose_srv_ = create_service<plug_interface::srv::ArmToPose>(
    "~/arm_to_pose",
    std::bind(&ArmControlService::handle_arm_to_pose, this, std::placeholders::_1, std::placeholders::_2));
  joint_srv_ = create_service<plug_interface::srv::ArmToJoint>(
    "~/arm_to_joint",
    std::bind(&ArmControlService::handle_arm_to_joint, this, std::placeholders::_1, std::placeholders::_2));
  movel_srv_ = create_service<plug_interface::srv::ArmMovel>(
    "~/arm_movel",
    std::bind(&ArmControlService::handle_arm_movel, this, std::placeholders::_1, std::placeholders::_2));
  tool_movel_srv_ = create_service<plug_interface::srv::ArmMovel>(
    "~/tool_movel",
    std::bind(&ArmControlService::handle_tool_movel, this, std::placeholders::_1, std::placeholders::_2));
  tool_movel_plan_srv_ = create_service<plug_interface::srv::ArmMovel>(
    "~/tool_movel_plan",
    std::bind(&ArmControlService::handle_tool_movel_plan, this, std::placeholders::_1, std::placeholders::_2));
  RCLCPP_INFO(get_logger(), "ArmControl service ready!");
}

/// [Step 4] 模式切换：pose/pose_max/joint/free/freedrive/free_drive
void ArmControlService::handle_arm_switch_model(
  const std::shared_ptr<plug_interface::srv::ArmSwitchModel::Request> request,
  std::shared_ptr<plug_interface::srv::ArmSwitchModel::Response> response)
{
  const auto model = lower_trim(request->model);
  bool ok = false;
  if (model == "pose") {
    ok = arm_control_->pose_enable();
  } else if (model == "pose_max") {
    ok = arm_control_->pose_max_enable();
  } else if (model == "joint") {
    ok = arm_control_->joint_tracking_enable();
  } else if (model == "free" || model == "freedrive" || model == "free_drive") {
    ok = arm_control_->free_enable();
  } else {
    response->success = false;
    response->message = "unsupported model: " + request->model;
    return;
  }
  response->success = ok;
  response->message = ok ? "ok" : "switch model failed: " + request->model;
}

/// [Step 5] 目标位姿控制：发布姿态后等待到达
void ArmControlService::handle_arm_to_pose(
  const std::shared_ptr<plug_interface::srv::ArmToPose::Request> request,
  std::shared_ptr<plug_interface::srv::ArmToPose::Response> response)
{
  const auto [ok, message] = arm_control_->arm2pose_and_wait(
    request->target_pose, pose_position_tolerance_, pose_orientation_tolerance_, arrival_timeout_sec_);
  response->success = ok;
  response->message = message;
}

/// [Step 6] 目标关节控制：发布关节角后等待到达
void ArmControlService::handle_arm_to_joint(
  const std::shared_ptr<plug_interface::srv::ArmToJoint::Request> request,
  std::shared_ptr<plug_interface::srv::ArmToJoint::Response> response)
{
  const auto [ok, message] = arm_control_->arm2joint_and_wait(
    request->position, joint_tolerance_, arrival_timeout_sec_);
  response->success = ok;
  response->message = message;
}

/// [Step 7] 基坐标系相对移动（move_l_relative_and_wait）
void ArmControlService::handle_arm_movel(
  const std::shared_ptr<plug_interface::srv::ArmMovel::Request> request,
  std::shared_ptr<plug_interface::srv::ArmMovel::Response> response)
{
  const auto [ok, message] = arm_control_->move_l_relative_and_wait(
    request->xyz_rxryrz, pose_position_tolerance_, pose_orientation_tolerance_, arrival_timeout_sec_);
  response->success = ok;
  response->message = message;
}

/// [Step 8] 工具坐标系相对移动（tool_move_l_relative_and_wait）
void ArmControlService::handle_tool_movel(
  const std::shared_ptr<plug_interface::srv::ArmMovel::Request> request,
  std::shared_ptr<plug_interface::srv::ArmMovel::Response> response)
{
  const auto [ok, message] = arm_control_->tool_move_l_relative_and_wait(
    request->xyz_rxryrz, pose_position_tolerance_, pose_orientation_tolerance_, arrival_timeout_sec_);
  response->success = ok;
  response->message = message;
}

/// [Step 9] 工具坐标系相对移动，强制 plan execution（move_l → /arm/move_l）
void ArmControlService::handle_tool_movel_plan(
  const std::shared_ptr<plug_interface::srv::ArmMovel::Request> request,
  std::shared_ptr<plug_interface::srv::ArmMovel::Response> response)
{
  RCLCPP_INFO(get_logger(), "tool_movel_plan xyz_rxryrz: [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f]",
    request->xyz_rxryrz.size() > 0 ? request->xyz_rxryrz[0] : 0.0,
    request->xyz_rxryrz.size() > 1 ? request->xyz_rxryrz[1] : 0.0,
    request->xyz_rxryrz.size() > 2 ? request->xyz_rxryrz[2] : 0.0,
    request->xyz_rxryrz.size() > 3 ? request->xyz_rxryrz[3] : 0.0,
    request->xyz_rxryrz.size() > 4 ? request->xyz_rxryrz[4] : 0.0,
    request->xyz_rxryrz.size() > 5 ? request->xyz_rxryrz[5] : 0.0);
  const auto [ok, message] = arm_control_->tool_move_l_relative_plan_and_wait(
    request->xyz_rxryrz, pose_position_tolerance_, pose_orientation_tolerance_, arrival_timeout_sec_);
  response->success = ok;
  response->message = message;
}

}  // namespace task_handle
