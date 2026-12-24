#include "end_tool_control/tool_control_service.hpp"

#include <functional>

namespace end_tool_control
{

ToolControlService::ToolControlService()
: rclcpp::Node("tool_control_service")
{
  declare_parameter<std::string>(
    "end_tool_topicname", "/rgi_gripper_rot_driver/end_tool_dahuan_cmd");
  declare_parameter<std::string>(
    "end_tool_state_topicname", "/rgi_gripper_rot_driver/end_tool_dahuan_state");
  rgi_ = std::make_unique<RgiController>(
    *this,
    get_parameter("end_tool_topicname").as_string(),
    get_parameter("end_tool_state_topicname").as_string());
  service_ = create_service<plug_interface::srv::ToolDahunnCtrl>(
    "~/tool_dahunn_ctrl",
    std::bind(&ToolControlService::handle_tool_dahunn_ctrl, this,
              std::placeholders::_1, std::placeholders::_2));
  RCLCPP_INFO(get_logger(), "End-effector control service ready");
}

void ToolControlService::handle_tool_dahunn_ctrl(
  const std::shared_ptr<plug_interface::srv::ToolDahunnCtrl::Request> request,
  std::shared_ptr<plug_interface::srv::ToolDahunnCtrl::Response> response)
{
  const int grip_position = request->grip_position;
  const int rot_degree = request->rot_degree;
  RCLCPP_INFO(
    get_logger(),
    "Tool control grip_position:%d rot_degree:%d",
    grip_position, rot_degree);

  if (grip_position != RgiController::kLineIgnore && rot_degree != RgiController::kRotIgnore) {
    rgi_->move(grip_position, rot_degree);
  } else {
    if (grip_position != RgiController::kLineIgnore) {
      rgi_->move_line(grip_position);
    }
    if (rot_degree != RgiController::kRotIgnore) {
      rgi_->move_rot(rot_degree);
    }
  }

  response->success = true;
  response->message = "command sent";
}

}  // namespace end_tool_control
