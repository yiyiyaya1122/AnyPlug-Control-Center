

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/clock.hpp>
#include <chrono>
#include <cmath>
#include <iostream>
#include <string>
#include <thread>
#include <stdio.h>
#include <stdlib.h>
#include <sensor_msgs/msg/joint_state.hpp>
#include <anyplug_interfaces/msg/robot_status.hpp>
#include <anyplug_interfaces/msg/tool_vector_actual.hpp>
#include <dobot_bringup/cr_robot_ros2.h>

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  auto robot = std::make_shared<CRRobotRos2>();

  // 创建关节状态消息和发布者
  sensor_msgs::msg::JointState joint_state_msg;
  // 发布到 /joint_states_robot（原始关节数据），由 dobot_moveit 的中继转成 /joint_states，
  // 避免与 Gazebo 的 joint_state_broadcaster 抢占 /joint_states，从而不影响仿真
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub = robot->create_publisher<sensor_msgs::msg::JointState>("joint_states_robot", 10);
  joint_state_msg.name = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
  joint_state_msg.position = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  anyplug_interfaces::msg::RobotStatus robot_status_msg;
  rclcpp::Publisher<anyplug_interfaces::msg::RobotStatus>::SharedPtr robot_status_pub = robot->create_publisher<anyplug_interfaces::msg::RobotStatus>("dobot_msgs/msg/RobotStatus", 10);

  anyplug_interfaces::msg::ToolVectorActual tool_vector_actual_msg;
  rclcpp::Publisher<anyplug_interfaces::msg::ToolVectorActual>::SharedPtr tool_vector_pub = robot->create_publisher<anyplug_interfaces::msg::ToolVectorActual>("dobot_msgs/msg/ToolVectorActual", 10);

  std::string z = "/";
  const char *robot_type = getenv("DOBOT_TYPE");
  std::string a = robot_type == nullptr ? "cr5" : robot_type;
  std::string b = "_robot/joint_controller/follow_joint_trajectory";
  std::string ss = z + a + b;
  (void)ss; // 预留变量

  double rate_value = robot->declare_parameter<double>("JointStatePublishRate", 10.0);
  bool enable_pending = robot->declare_parameter<bool>("auto_enable", false);

  robot->init();
  // Commands and the dashboard timer share a single executor. Feedback publication
  // has its own loop so a controller reply cannot hold it up.
  using SteadyClock = std::chrono::steady_clock;
  const auto startup_deadline = SteadyClock::now() + std::chrono::seconds(10);
  auto dashboard_timer = robot->create_wall_timer(std::chrono::seconds(2),
      [&robot, startup_deadline, &enable_pending]() {
        robot->checkDashboard();
        if (!enable_pending)
          return;

        if (SteadyClock::now() >= startup_deadline) {
          enable_pending = false;
          RCLCPP_WARN(robot->get_logger(), "Startup enable skipped: TCP control or live feedback unavailable during startup");
          return;
        }
        const auto feedback = robot->feedback();
        if (!feedback || !robot->isConnected())
          return;

        enable_pending = false;
        robot->enableOnStartup();
      });
  std::thread services([&robot]() { rclcpp::spin(robot); });

  rclcpp::Rate rate(rate_value);
  const double radians_per_degree = std::acos(-1.0) / 180.0;
  while (rclcpp::ok())
  {
    const auto feedback = robot->feedback();
    if (feedback) {
      joint_state_msg.header.stamp = robot->get_clock()->now();
      joint_state_msg.header.frame_id = "dummy_link";
      for (std::size_t i = 0; i < 6; ++i) {
        joint_state_msg.position[i] = radians_per_degree * feedback->q_actual[i];
      }
      joint_state_pub->publish(joint_state_msg);

      tool_vector_actual_msg.x = feedback->tool_vector_actual[0];
      tool_vector_actual_msg.y = feedback->tool_vector_actual[1];
      tool_vector_actual_msg.z = feedback->tool_vector_actual[2];
      tool_vector_actual_msg.rx = feedback->tool_vector_actual[3];
      tool_vector_actual_msg.ry = feedback->tool_vector_actual[4];
      tool_vector_actual_msg.rz = feedback->tool_vector_actual[5];
      tool_vector_pub->publish(tool_vector_actual_msg);
    }

    robot_status_msg.is_enable = feedback && feedback->robot_mode == 5;
    robot_status_msg.is_connected = feedback && robot->isConnected();
    robot_status_pub->publish(robot_status_msg);
    rate.sleep();
  }

  // 关闭 ROS 2 环境
  rclcpp::shutdown();
  services.join();
  return 0;
}
