#pragma once

#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include <anyplug_interfaces/srv/move_j.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <plug_interface/srv/arm_movel.hpp>
#include <plug_interface/srv/arm_to_pose.hpp>
#include <plug_interface/srv/move_to_plug_pose.hpp>
#include <plug_interface/srv/move_to_tool_rotation_plug_pose.hpp>
#include <plug_interface/srv/tool_dahunn_ctrl.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "common_utils_cpp/arm_flexiv_utils.hpp"
#include "common_utils_cpp/rgi_control.hpp"

namespace task_handle
{

class PlugMotionService : public rclcpp::Node
{
public:
  PlugMotionService(
    std::shared_ptr<common_utils_cpp::ArmControl> arm_control,
    std::shared_ptr<common_utils_cpp::RgirotController> rgi_rot);
  ~PlugMotionService() override;

private:
  std::optional<geometry_msgs::msg::Pose> compute_flange_for_rot_point(
    const geometry_msgs::msg::Pose & goal_pose, double r, const std::string & rot_axis);
  std::optional<geometry_msgs::msg::Pose> compute_flange_for_rot_point(
    const geometry_msgs::msg::Pose & goal_pose, double r, const std::string & rot_axis,
    double tool_rotation);
  std::optional<geometry_msgs::msg::Pose> compensate_goal_to_flange(
    const geometry_msgs::msg::Pose & goal_pose, std::string & err);
  std::optional<geometry_msgs::msg::Pose> compensate_goal_to_flange(
    const geometry_msgs::msg::Pose & goal_pose, double tool_rotation, std::string & err);
  void handle_move_to_plug_position_up(
    const std::shared_ptr<plug_interface::srv::ArmToPose::Request> request,
    std::shared_ptr<plug_interface::srv::ArmToPose::Response> response);
  void handle_move_to_plug_pose(
    const std::shared_ptr<plug_interface::srv::MoveToPlugPose::Request> request,
    std::shared_ptr<plug_interface::srv::MoveToPlugPose::Response> response);
  void handle_move_to_tool_rotation_plug_pose(
    const std::shared_ptr<plug_interface::srv::MoveToToolRotationPlugPose::Request> request,
    std::shared_ptr<plug_interface::srv::MoveToToolRotationPlugPose::Response> response);
  void handle_out_plug(
    const std::shared_ptr<plug_interface::srv::ArmMovel::Request> request,
    std::shared_ptr<plug_interface::srv::ArmMovel::Response> response);
  void handle_return(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void run_return();
  void handle_arm_joint_reset(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void run_arm_joint_reset();

  std::shared_ptr<common_utils_cpp::ArmControl> arm_control_;
  std::shared_ptr<common_utils_cpp::RgirotController> rgi_rot_;
  rclcpp::CallbackGroup::SharedPtr return_client_group_;
  rclcpp::executors::SingleThreadedExecutor return_client_executor_;
  std::thread return_client_executor_thread_;
  std::thread return_worker_;
  std::mutex return_worker_mutex_;
  std::condition_variable return_worker_cv_;
  bool return_requested_{false};
  std::atomic_bool return_stopping_{false};
  std::atomic_bool return_running_{false};
  rclcpp::Client<anyplug_interfaces::srv::MoveJ>::SharedPtr return_move_j_client_;
  rclcpp::Client<plug_interface::srv::ToolDahunnCtrl>::SharedPtr return_tool_client_;
  rclcpp::Service<plug_interface::srv::ArmToPose>::SharedPtr move_to_plug_position_up_srv_;
  rclcpp::Service<plug_interface::srv::MoveToPlugPose>::SharedPtr move_to_plug_pose_srv_;
  rclcpp::Service<plug_interface::srv::MoveToToolRotationPlugPose>::SharedPtr
    move_to_tool_rotation_plug_pose_srv_;
  rclcpp::Service<plug_interface::srv::ArmMovel>::SharedPtr out_plug_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr return_srv_;
  std::thread reset_worker_;
  std::mutex reset_worker_mutex_;
  std::condition_variable reset_worker_cv_;
  bool reset_requested_{false};
  std::atomic_bool reset_stopping_{false};
  std::atomic_bool reset_running_{false};
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr arm_joint_reset_srv_;
};

}  // namespace task_handle
