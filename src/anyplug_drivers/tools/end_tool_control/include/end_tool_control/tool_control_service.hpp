#pragma once

#include <memory>

#include <plug_interface/srv/tool_dahunn_ctrl.hpp>
#include <rclcpp/rclcpp.hpp>

#include "end_tool_control/rgi_controller.hpp"

namespace end_tool_control
{

class ToolControlService : public rclcpp::Node
{
public:
  ToolControlService();

private:
  void handle_tool_dahunn_ctrl(
    const std::shared_ptr<plug_interface::srv::ToolDahunnCtrl::Request> request,
    std::shared_ptr<plug_interface::srv::ToolDahunnCtrl::Response> response);

  std::unique_ptr<RgiController> rgi_;
  rclcpp::Service<plug_interface::srv::ToolDahunnCtrl>::SharedPtr service_;
};

}  // namespace end_tool_control
