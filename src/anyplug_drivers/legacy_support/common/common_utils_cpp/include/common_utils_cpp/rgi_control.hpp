#pragma once

#include <cmath>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>

namespace common_utils_cpp
{

class RgirotController : public rclcpp::Node
{
public:
  explicit RgirotController(const std::string & node_name)
  : rclcpp::Node(node_name)
  {
    declare_parameter<std::string>("end_tool_topicname", "");
    declare_parameter<std::string>("end_tool_state_topicname", "");
    end_tool_topicname_ = get_parameter("end_tool_topicname").as_string();
    end_tool_state_topicname_ = get_parameter("end_tool_state_topicname").as_string();
    RCLCPP_INFO(get_logger(), " end_tool_topicname_ : %s", end_tool_topicname_.c_str());
    RCLCPP_INFO(get_logger(), " end_tool_state_topicname : %s", end_tool_state_topicname_.c_str());

    tool_publisher_ = create_publisher<std_msgs::msg::Int32MultiArray>(end_tool_topicname_, 1);
    tool_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      end_tool_state_topicname_, 1,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) { listener_callback(*msg); });
    RCLCPP_INFO(get_logger(), "------rgi_control ok -----------");
  }

  void move_line(int pos) { publish({pos, rot_ignore_}); }
  void move(int pos, int rot) { publish({pos, rot}); }
  void move_rot(int pos) { publish({line_ignore_, pos}); }
  void left_rot_end() { publish({line_ignore_, 270}); }
  void right_rot_end() { publish({line_ignore_, -90}); }
  void stop_rot() { publish({line_ignore_, rot_stop_}); }
  void init_pos() { publish({2, 90}); }

  void stop_line()
  {
    const auto state = get_tool_state();
    if (!state || state->empty()) {
      RCLCPP_WARN(get_logger(), "stop_line: 无工具状态反馈");
      return;
    }
    publish({static_cast<int>(std::lround((*state)[0])), line_ignore_});
  }

  std::optional<std::vector<double>> get_tool_state() const
  {
    std::lock_guard<std::mutex> lock(tool_state_lock_);
    if (!tool_state_) {
      return std::nullopt;
    }
    return tool_state_;
  }

private:
  void publish(const std::vector<int32_t> & values)
  {
    std_msgs::msg::Int32MultiArray msg;
    msg.data = values;
    tool_publisher_->publish(msg);
  }

  void listener_callback(const sensor_msgs::msg::JointState & msg)
  {
    std::lock_guard<std::mutex> lock(tool_state_lock_);
    tool_state_ = msg.position;
  }

  std::string end_tool_topicname_;
  std::string end_tool_state_topicname_;
  const int rot_stop_{1024};
  const int rot_ignore_{10024};
  const int line_ignore_{-1};
  mutable std::mutex tool_state_lock_;
  std::optional<std::vector<double>> tool_state_;
  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr tool_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr tool_subscription_;
};

}  // namespace common_utils_cpp
