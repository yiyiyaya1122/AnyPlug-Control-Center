#pragma once

#include <memory>

#include <plug_interface/srv/tool_dahunn_ctrl.hpp>
#include <rclcpp/rclcpp.hpp>

#include "common_utils_cpp/rgi_control.hpp"

namespace task_handle
{

class ToolControlService : public rclcpp::Node
{
public:
  explicit ToolControlService(std::shared_ptr<common_utils_cpp::RgirotController> rgi_rot);

private:
  void handle_tool_dahunn_ctrl(
    const std::shared_ptr<plug_interface::srv::ToolDahunnCtrl::Request> request,
    std::shared_ptr<plug_interface::srv::ToolDahunnCtrl::Response> response);
  std::pair<bool, std::string> wait_tool_arrival(
    int grip_position, int position_tolerance, int rot_degree, int rotation_tolerance) const;

  std::shared_ptr<common_utils_cpp::RgirotController> rgi_rot_;
  rclcpp::Service<plug_interface::srv::ToolDahunnCtrl>::SharedPtr srv_;
  double arrival_timeout_sec_{3.0};
  int rot_stop_{1024};
  int rot_ignore_{10024};
  int line_ignore_{-1};
};

}  // namespace task_handle
