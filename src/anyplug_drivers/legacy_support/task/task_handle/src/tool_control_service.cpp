/// [Step 1] 依赖 — 服务定义、时间/数学/线程
#include "task_handle/tool_control_service.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <thread>

namespace task_handle
{

/// [Step 2] 构造函数：绑定 rgi_rot 实例并注册 dahunn_ctrl 服务
ToolControlService::ToolControlService(std::shared_ptr<common_utils_cpp::RgirotController> rgi_rot)
: rclcpp::Node("tool_control_service"), rgi_rot_(std::move(rgi_rot))
{
  srv_ = create_service<plug_interface::srv::ToolDahunnCtrl>(
    "~/tool_dahunn_ctrl",
    std::bind(&ToolControlService::handle_tool_dahunn_ctrl, this,
              std::placeholders::_1, std::placeholders::_2));
  RCLCPP_INFO(get_logger(), "ToolControl service ready!");
}

/// [Step 3] 工具大寰控制：根据 grip_position / rot_degree 拆分 move/move_line/move_rot/stop_rot
void ToolControlService::handle_tool_dahunn_ctrl(
  const std::shared_ptr<plug_interface::srv::ToolDahunnCtrl::Request> request,
  std::shared_ptr<plug_interface::srv::ToolDahunnCtrl::Response> response)
{
  const int grip_position = request->grip_position;
  const int position_tolerance = request->position_tolerance;
  const int rot_degree = request->rot_degree;
  const int rotation_tolerance = request->rotation_tolerance;
  RCLCPP_INFO(get_logger(),
    "ToolControl grip_position:%d position_tolerance:%d rot_degree:%d rotation_tolerance:%d",
    grip_position, position_tolerance, rot_degree, rotation_tolerance);
  if (grip_position != line_ignore_ && rot_degree != rot_ignore_) {
    rgi_rot_->move(grip_position, rot_degree);
  } else {
    if (grip_position != line_ignore_) {
      rgi_rot_->move_line(grip_position);
    }
    if (rot_degree != rot_ignore_) {
      rgi_rot_->move_rot(rot_degree);
    }
  }
  /// [Step 4] 等待工具到达目标位置（直线+旋转分别校验）
  const auto [ok, message] = wait_tool_arrival(
    grip_position, position_tolerance, rot_degree, rotation_tolerance);
  response->success = ok;
  response->message = message;
}

/// [Step 5] 等待工具就绪：轮询 tool_state 直到直线/旋转公差满足或超时
std::pair<bool, std::string> ToolControlService::wait_tool_arrival(
  int grip_position, int position_tolerance, int rot_degree, int rotation_tolerance) const
{
  const double start = static_cast<double>(now().nanoseconds()) / 1e9;
  std::optional<std::vector<double>> last_tool_state;
  while (static_cast<double>(now().nanoseconds()) / 1e9 - start < arrival_timeout_sec_) {
    const auto tool_state = rgi_rot_->get_tool_state();
    if (tool_state && tool_state->size() >= 2) {
      last_tool_state = tool_state;
      bool line_ok = true;
      bool rot_ok = true;
      if (grip_position != line_ignore_) {
        line_ok = std::abs((*tool_state)[0] - static_cast<double>(grip_position)) <=
          position_tolerance;
      }
      if (rot_degree != rot_stop_ && rot_degree != rot_ignore_) {
        rot_ok = std::abs((*tool_state)[1] - static_cast<double>(rot_degree)) <=
          rotation_tolerance;
      }
      if (line_ok && rot_ok) {
        return {true, "ok"};
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  // 超时失败：打印目标值与结束时的实际状态
  if (last_tool_state && last_tool_state->size() >= 2) {
    RCLCPP_ERROR(get_logger(),
      "wait_tool_arrival TIMEOUT — target: grip_position=%d rot_degree=%d"
      " | final state: line=%.2f rot=%.2f",
      grip_position, rot_degree,
      (*last_tool_state)[0], (*last_tool_state)[1]);
  } else {
    RCLCPP_ERROR(get_logger(),
      "wait_tool_arrival TIMEOUT — target: grip_position=%d rot_degree=%d"
      " | final state: unavailable (no valid tool_state received)",
      grip_position, rot_degree);
  }
  return {false, "tool_dahunn_ctrl timeout waiting arrival"};
}

}  // namespace task_handle
