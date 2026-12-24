#pragma once

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "common_utils_cpp/arm_flexiv_utils.hpp"
#include "common_utils_cpp/rgi_control.hpp"

namespace task_handle
{

class KeyboardController : public rclcpp::Node
{
public:
  explicit KeyboardController(std::shared_ptr<common_utils_cpp::ArmControl> arm_control);
  std::shared_ptr<common_utils_cpp::RgirotController> rgi_rot() const { return rgi_rot_; }

private:
  void on_keyboard_input(const std_msgs::msg::String::SharedPtr msg);
  void dispatch_cmd(const std::string & cmd);
  void start_collection();
  void stop_collection();

  std::shared_ptr<common_utils_cpp::ArmControl> arm_control_;
  std::shared_ptr<common_utils_cpp::RgirotController> rgi_rot_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr start_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stop_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr keyboard_sub_;

  int publish_rate_{15};
  std::string pedal_key_;
  std::string start_key_;
  std::string stop_key_;
  std::string left_rotation_key_;
  std::string right_rotation_key_;
  std::string line_tool_key_;
  std::string tool_2init_key_;
  std::string arm_pos1_key_;
  std::string arm_pos2_key_;
  std::string arm_plug2work_key_;
  std::string arm_free_key_;
  std::string arm_pose_key_;
  std::string arm_joint_key_;

  bool left_rotation_cmd_{true};
  bool right_rotation_cmd_{true};
  bool line_tool_cmd_{true};
  std::vector<char> cmd_buffer_;
  const size_t cmd_max_len_{16};
  const int tool_line_0_{0};
  const int tool_line_1_{300};
  const int tool_line_2_{950};
};

}  // namespace task_handle
