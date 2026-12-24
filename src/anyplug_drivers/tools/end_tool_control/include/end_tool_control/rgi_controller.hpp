#pragma once

#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>

namespace end_tool_control
{

class RgiController
{
public:
  RgiController(
    rclcpp::Node & node,
    const std::string & command_topic,
    const std::string & state_topic);

  void move_line(int pos);
  void move(int pos, int rot);
  void move_rot(int rot);
  void stop_rot();
  std::optional<std::vector<double>> get_tool_state() const;

  static constexpr int kLineIgnore = -1;
  static constexpr int kRotIgnore = 10024;
  static constexpr int kRotStop = 1024;

private:
  void publish(const std::vector<int32_t> & values);
  void on_state(const sensor_msgs::msg::JointState & msg);

  rclcpp::Logger logger_;
  mutable std::mutex state_lock_;
  std::optional<std::vector<double>> tool_state_;
  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr command_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_sub_;
};

}  // namespace end_tool_control
