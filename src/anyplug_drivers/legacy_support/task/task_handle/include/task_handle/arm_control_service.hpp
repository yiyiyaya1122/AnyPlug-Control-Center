#pragma once

#include <memory>
#include <string>

#include <plug_interface/srv/arm_movel.hpp>
#include <plug_interface/srv/arm_switch_model.hpp>
#include <plug_interface/srv/arm_to_joint.hpp>
#include <plug_interface/srv/arm_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>

#include "common_utils_cpp/arm_flexiv_utils.hpp"

namespace task_handle
{

class ArmControlService : public rclcpp::Node
{
public:
  explicit ArmControlService(std::shared_ptr<common_utils_cpp::ArmControl> arm_control);

private:
  void handle_arm_switch_model(
    const std::shared_ptr<plug_interface::srv::ArmSwitchModel::Request> request,
    std::shared_ptr<plug_interface::srv::ArmSwitchModel::Response> response);
  void handle_arm_to_pose(
    const std::shared_ptr<plug_interface::srv::ArmToPose::Request> request,
    std::shared_ptr<plug_interface::srv::ArmToPose::Response> response);
  void handle_arm_to_joint(
    const std::shared_ptr<plug_interface::srv::ArmToJoint::Request> request,
    std::shared_ptr<plug_interface::srv::ArmToJoint::Response> response);
  void handle_arm_movel(
    const std::shared_ptr<plug_interface::srv::ArmMovel::Request> request,
    std::shared_ptr<plug_interface::srv::ArmMovel::Response> response);
  void handle_tool_movel(
    const std::shared_ptr<plug_interface::srv::ArmMovel::Request> request,
    std::shared_ptr<plug_interface::srv::ArmMovel::Response> response);
  void handle_tool_movel_plan(
    const std::shared_ptr<plug_interface::srv::ArmMovel::Request> request,
    std::shared_ptr<plug_interface::srv::ArmMovel::Response> response);

  std::shared_ptr<common_utils_cpp::ArmControl> arm_control_;
  rclcpp::Service<plug_interface::srv::ArmSwitchModel>::SharedPtr switch_srv_;
  rclcpp::Service<plug_interface::srv::ArmToPose>::SharedPtr pose_srv_;
  rclcpp::Service<plug_interface::srv::ArmToJoint>::SharedPtr joint_srv_;
  rclcpp::Service<plug_interface::srv::ArmMovel>::SharedPtr movel_srv_;
  rclcpp::Service<plug_interface::srv::ArmMovel>::SharedPtr tool_movel_srv_;
  rclcpp::Service<plug_interface::srv::ArmMovel>::SharedPtr tool_movel_plan_srv_;
  double pose_position_tolerance_{0.02};
  double pose_orientation_tolerance_{0.02};
  double joint_tolerance_{0.02};
  double arrival_timeout_sec_{10.0};
};

}  // namespace task_handle
