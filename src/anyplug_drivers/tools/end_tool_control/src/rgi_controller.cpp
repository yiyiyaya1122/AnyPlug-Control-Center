#include "end_tool_control/rgi_controller.hpp"

namespace end_tool_control
{

RgiController::RgiController(
  rclcpp::Node & node, const std::string & command_topic, const std::string & state_topic)
: logger_(node.get_logger())
{
  command_pub_ = node.create_publisher<std_msgs::msg::Int32MultiArray>(command_topic, 1);
  state_sub_ = node.create_subscription<sensor_msgs::msg::JointState>(
    state_topic, 1, [this](const sensor_msgs::msg::JointState::SharedPtr msg) { on_state(*msg); });
  RCLCPP_INFO(logger_, "RGI controller ready: cmd=%s state=%s",
              command_topic.c_str(), state_topic.c_str());
}

void RgiController::move_line(int pos) { publish({pos, kRotIgnore}); }
void RgiController::move(int pos, int rot) { publish({pos, rot}); }
void RgiController::move_rot(int rot) { publish({kLineIgnore, rot}); }
void RgiController::stop_rot() { publish({kLineIgnore, kRotStop}); }

std::optional<std::vector<double>> RgiController::get_tool_state() const
{
  std::lock_guard<std::mutex> lock(state_lock_);
  return tool_state_;
}

void RgiController::publish(const std::vector<int32_t> & values)
{
  std_msgs::msg::Int32MultiArray msg;
  msg.data = values;
  command_pub_->publish(msg);
}

void RgiController::on_state(const sensor_msgs::msg::JointState & msg)
{
  std::lock_guard<std::mutex> lock(state_lock_);
  tool_state_ = msg.position;
}

}  // namespace end_tool_control
