#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <flexiv_ros2_interfaces/msg/flexiv_joint_state.hpp>
#include <flexiv_ros2_interfaces/msg/flexiv_tcp_state.hpp>
#include <flexiv_ros2_interfaces/srv/enable_cart_tracking.hpp>
#include <flexiv_ros2_interfaces/srv/enable_free_drive.hpp>
#include <flexiv_ros2_interfaces/srv/enable_joint_tracking.hpp>
#include <flexiv_ros2_interfaces/srv/move_l.hpp>
#include <flexiv_ros2_interfaces/srv/stop_robot.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "common_utils_cpp/transformer_tool.hpp"

namespace common_utils_cpp
{

class ArmControl : public rclcpp::Node
{
public:
  static constexpr const char * MODE_CARTESIAN_TRACKING = "cartesian_tracking";
  static constexpr const char * MODE_JOINT_IMPEDANCE_TRACKING = "joint_impedance_tracking";
  static constexpr const char * MODE_PLAN_EXECUTION = "plan_execution";
  static constexpr const char * MODE_PRIMITIVE_EXECUTION = "primitive_execution";
  static constexpr const char * MODE_FREE_DRIVE = "free_drive";

  explicit ArmControl(const std::string & node_name)
  : rclcpp::Node(node_name)
  {
    srv_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    const auto sub_group = create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    arm_pose_cmd_topicname_ = declare_get("arm_pose_cmd_topicname", "/model/target_pose_arm");
    arm_joint_cmd_topicname_ = declare_get("arm_joint_cmd_topicname", "/model/target_joint_arm");
    arm_pose_enable_servername_ = declare_get("arm_pose_enable_servername", "enable_cart_tracking");
    arm_free_enable_servername_ = declare_get("arm_free_enable_servername", "enable_free_drive");
    arm_move_l_servername_ = declare_get("arm_move_l_servername", "/arm/move_l");
    arm_stop_servername_ = declare_get("arm_stop_servername", "stop_robot");
    arm_joint_tracking_servername_ = declare_get("arm_joint_tracking_servername", "enable_joint_tracking");
    arm_zero_torque_servername_ = declare_get("arm_zero_torque_servername", "enable_zero_torque");
    const auto input_pose_topic = declare_get("input_pose_topic", "armpose");
    const auto input_joint_topic = declare_get("input_joint_topic", "/robot/feedback_arm_joint");
    const auto input_mode_topic = declare_get("input_mode_topic", "/robot/status_mode");

    declare_parameter<std::vector<double>>(
      "joint_1_preset", {0.2669, -0.3222, -0.1721, 2.0195, -0.1536, 2.4584, 1.6861});
    joint_1 = get_parameter("joint_1_preset").as_double_array();

    t_ee_to_tooltcp_ = transformer_tool::build_transform_from_xyz_rpy(
      -0.01, -0.11, 0.1, M_PI, 0.0, -M_PI / 2.0);

    arm_pose_client_ = create_client<flexiv_ros2_interfaces::srv::EnableCartTracking>(
      arm_pose_enable_servername_, rmw_qos_profile_services_default, srv_group_);
    arm_free_client_ = create_client<flexiv_ros2_interfaces::srv::EnableFreeDrive>(
      arm_free_enable_servername_, rmw_qos_profile_services_default, srv_group_);
    arm_move_l_client_ = create_client<flexiv_ros2_interfaces::srv::MoveL>(
      arm_move_l_servername_, rmw_qos_profile_services_default, srv_group_);
    arm_stop_client_ = create_client<flexiv_ros2_interfaces::srv::StopRobot>(
      arm_stop_servername_, rmw_qos_profile_services_default, srv_group_);
    arm_joint_tracking_client_ = create_client<flexiv_ros2_interfaces::srv::EnableJointTracking>(
      arm_joint_tracking_servername_, rmw_qos_profile_services_default, srv_group_);
    arm_zero_torque_client_ = create_client<std_srvs::srv::Trigger>(
      arm_zero_torque_servername_, rmw_qos_profile_services_default, srv_group_);

    arm_publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>(arm_pose_cmd_topicname_, 5);
    arm_joint_publisher_ = create_publisher<sensor_msgs::msg::JointState>(arm_joint_cmd_topicname_, 5);

    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = sub_group;
    pose_sub_ = create_subscription<flexiv_ros2_interfaces::msg::FlexivTcpState>(
      input_pose_topic, 5,
      [this](const flexiv_ros2_interfaces::msg::FlexivTcpState::SharedPtr msg) { pose_callback(*msg); },
      sub_options);
    joint_sub_ = create_subscription<flexiv_ros2_interfaces::msg::FlexivJointState>(
      input_joint_topic, 5,
      [this](const flexiv_ros2_interfaces::msg::FlexivJointState::SharedPtr msg) { joint_callback(*msg); },
      sub_options);
    mode_sub_ = create_subscription<std_msgs::msg::String>(
      input_mode_topic, 5,
      [this](const std_msgs::msg::String::SharedPtr msg) { mode_callback(*msg); },
      sub_options);

    RCLCPP_INFO(get_logger(), "--------arm ok!------------");

    // 启动内部专属 executor 线程，只挂载 srv_group_ 的 callback group，
    // 专门驱动服务客户端的响应回调，使 call_service 中的 future.wait_for()
    // 能正常 resolve，即使调用方所在的外部 executor 线程被阻塞也不会死锁。
    srv_executor_.add_callback_group(srv_group_, get_node_base_interface());
    srv_executor_thread_ = std::thread([this]() { srv_executor_.spin(); });
  }

  ~ArmControl()
  {
    srv_executor_.cancel();
    if (srv_executor_thread_.joinable()) {
      srv_executor_thread_.join();
    }
  }

  std::vector<double> joint_1;

  bool pose_enable()
  {
    if (get_current_mode() == MODE_CARTESIAN_TRACKING) {
      RCLCPP_INFO(get_logger(), "pose_enable: already in cartesian_tracking");
      return true;
    }
    auto req = std::make_shared<flexiv_ros2_interfaces::srv::EnableCartTracking::Request>();
    req->stiffness = {3000.0, 3000.0, 3000.0, 300.0, 300.0, 300.0};
    req->max_contact_wrench = {40.0, 40.0, 40.0, 6.0, 6.0, 6.0};
    req->max_linear_vel = 2.0;
    req->max_angular_vel = 2.0;
    req->max_linear_acc = 1.6;
    req->max_angular_acc = 8.0;
    return call_service(arm_pose_client_, req, "pose_enable");
  }

  bool pose_max_enable()
  {
    auto req = std::make_shared<flexiv_ros2_interfaces::srv::EnableCartTracking::Request>();
    req->stiffness = {5000.0, 5000.0, 5000.0, 500.0, 500.0, 500.0};
    req->max_contact_wrench = {40.0, 40.0, 40.0, 6.0, 6.0, 6.0};
    req->max_linear_vel = 2.0;
    req->max_angular_vel = 2.0;
    req->max_linear_acc = 1.6;
    req->max_angular_acc = 8.0;
    return call_service(arm_pose_client_, req, "pose_enable");
  }

  bool free_enable()
  {
    if (get_current_mode() == MODE_FREE_DRIVE) {
      RCLCPP_INFO(get_logger(), "free_enable: already in free_drive");
      return true;
    }
    return call_service(
      arm_free_client_, std::make_shared<flexiv_ros2_interfaces::srv::EnableFreeDrive::Request>(),
      "free_enable");
  }

  bool joint_tracking_enable(
    double max_joint_vel = 1.6,
    double max_joint_acc = 2.0,
    bool use_default_joint_impedance = true)
  {
    if (get_current_mode() == MODE_JOINT_IMPEDANCE_TRACKING) {
      RCLCPP_INFO(get_logger(), "joint_tracking_enable: already in joint_impedance_tracking");
      return true;
    }
    auto req = std::make_shared<flexiv_ros2_interfaces::srv::EnableJointTracking::Request>();
    req->max_joint_vel = max_joint_vel;
    req->max_joint_acc = max_joint_acc;
    req->use_default_joint_impedance = use_default_joint_impedance;
    req->max_contact_torque = {40.0, 40.0, 40.0, 20.0, 20.0, 20.0, 20.0};
    return call_service(arm_joint_tracking_client_, req, "joint_tracking_enable");
  }

  bool move_l(
    const geometry_msgs::msg::Pose & pose,
    double linear_vel = 0.2,
    const std::string & zone_radius = "Z50",
    const std::vector<geometry_msgs::msg::Pose> & waypoints = {})
  {
    auto req = std::make_shared<flexiv_ros2_interfaces::srv::MoveL::Request>();
    req->target_pose = pose;
    req->linear_vel = linear_vel;
    req->zone_radius = zone_radius;
    req->waypoints = waypoints;
    return call_service(arm_move_l_client_, req, "move_l");
  }

  bool stop_robot()
  {
    return call_service(
      arm_stop_client_, std::make_shared<flexiv_ros2_interfaces::srv::StopRobot::Request>(),
      "stop_robot");
  }

  bool arm2pose(const geometry_msgs::msg::Pose & target_pose)
  {
    if (!ensure_mode({MODE_CARTESIAN_TRACKING}, "arm2pose")) {
      return false;
    }
    geometry_msgs::msg::PoseStamped msg;
    msg.pose = target_pose;
    arm_publisher_->publish(msg);
    return true;
  }

  bool arm2joint(const std::vector<double> & joint_positions)
  {
    if (!ensure_mode({MODE_JOINT_IMPEDANCE_TRACKING}, "arm2joint")) {
      return false;
    }
    if (joint_positions.empty()) {
      RCLCPP_WARN(get_logger(), "arm2joint: joint_positions 为空");
      return false;
    }
    sensor_msgs::msg::JointState msg;
    msg.position = joint_positions;
    arm_joint_publisher_->publish(msg);
    return true;
  }

  std::pair<bool, std::string> wait_pose_arrival(
    const geometry_msgs::msg::Pose & target_pose,
    double position_tolerance = 0.005,
    double orientation_tolerance = 0.02,
    double timeout_sec = 10.0) const
  {
    const auto start = now_sec();
    while (now_sec() - start < timeout_sec) {
      const auto current_pose = get_tcp_pose();
      if (current_pose) {
        const double pos_err = std::sqrt(
          std::pow(current_pose->position.x - target_pose.position.x, 2) +
          std::pow(current_pose->position.y - target_pose.position.y, 2) +
          std::pow(current_pose->position.z - target_pose.position.z, 2));
        double quat_dot = std::abs(
          current_pose->orientation.x * target_pose.orientation.x +
          current_pose->orientation.y * target_pose.orientation.y +
          current_pose->orientation.z * target_pose.orientation.z +
          current_pose->orientation.w * target_pose.orientation.w);
        quat_dot = std::clamp(quat_dot, -1.0, 1.0);
        const double ori_err = 2.0 * std::acos(quat_dot);
        if (pos_err <= position_tolerance && ori_err <= orientation_tolerance) {
          return {true, "ok"};
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return {false, "arm_to_pose timeout waiting arrival"};
  }

  std::pair<bool, std::string> wait_joint_arrival(
    const std::vector<double> & target_position,
    double joint_tolerance = 0.02,
    double timeout_sec = 10.0) const
  {
    const auto start = now_sec();
    while (now_sec() - start < timeout_sec) {
      const auto current_position = get_joint_positions();
      if (current_position && current_position->size() >= target_position.size()) {
        double max_err = 0.0;
        for (size_t i = 0; i < target_position.size(); ++i) {
          max_err = std::max(max_err, std::abs((*current_position)[i] - target_position[i]));
        }
        if (max_err <= joint_tolerance) {
          return {true, "ok"};
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return {false, "arm_to_joint timeout waiting arrival"};
  }

  std::pair<bool, std::string> arm2pose_and_wait(
    const geometry_msgs::msg::Pose & target_pose,
    double position_tolerance = 0.005,
    double orientation_tolerance = 0.02,
    double timeout_sec = 10.0)
  {
    const auto current_mode = get_current_mode();
    if (current_mode != MODE_CARTESIAN_TRACKING) {
      return {false, "current mode is not cartesian_tracking: " + current_mode};
    }
    if (!arm2pose(target_pose)) {
      return {false, "arm2pose publish failed"};
    }
    return wait_pose_arrival(target_pose, position_tolerance, orientation_tolerance, timeout_sec);
  }

  /// 绝对位姿运动，强制走 plan execution 路径（move_l → /arm/move_l），不切 cartesian tracking
  std::pair<bool, std::string> arm2pose_plan_and_wait(
    const geometry_msgs::msg::Pose & target_pose,
    double position_tolerance = 0.005,
    double orientation_tolerance = 0.02,
    double timeout_sec = 10.0,
    double linear_vel = 1.0,
    const std::string & zone_radius = "Z50",
    const std::vector<geometry_msgs::msg::Pose> & waypoints = {})
  {
    if (!move_l(target_pose, linear_vel, zone_radius, waypoints)) {
      return {false, "move_l failed"};
    }
    return wait_pose_arrival(target_pose, position_tolerance, orientation_tolerance, timeout_sec);
  }

  std::pair<bool, std::string> arm2joint_and_wait(
    const std::vector<double> & target_position,
    double joint_tolerance = 0.02,
    double timeout_sec = 10.0)
  {
    const auto current_mode = get_current_mode();
    if (current_mode != MODE_JOINT_IMPEDANCE_TRACKING) {
      return {false, "current mode is not joint_impedance_tracking: " + current_mode};
    }
    if (!arm2joint(target_position)) {
      return {false, "arm2joint publish failed"};
    }
    return wait_joint_arrival(target_position, joint_tolerance, timeout_sec);
  }

  std::pair<bool, std::string> move_l_relative_and_wait(
    const std::vector<double> & xyz_rxryrz,
    double position_tolerance = 0.005,
    double orientation_tolerance = 0.02,
    double timeout_sec = 10.0)
  {
    if (xyz_rxryrz.size() < 3) {
      return {false, "xyz_rxryrz length must be at least 3"};
    }
    const auto current_pose = get_tcp_pose();
    if (!current_pose) {
      return {false, "current tcp pose unavailable"};
    }
    const auto target_pose = build_relative_pose(*current_pose, xyz_rxryrz);
    const auto current_mode = get_current_mode();
    if (current_mode == MODE_CARTESIAN_TRACKING) {
      if (!arm2pose(target_pose)) {
        return {false, "arm2pose publish failed"};
      }
    } else if (current_mode == MODE_PLAN_EXECUTION || current_mode == MODE_PRIMITIVE_EXECUTION) {
      if (!move_l(target_pose)) {
        return {false, "move_l failed"};
      }
    } else {
      return {false, "current mode not supported for move_l_relative_and_wait: " + current_mode};
    }
    return wait_pose_arrival(target_pose, position_tolerance, orientation_tolerance, timeout_sec);
  }

  std::pair<bool, std::string> tool_move_l_relative_and_wait(
    const std::vector<double> & xyz_rxryrz,
    double position_tolerance = 0.005,
    double orientation_tolerance = 0.02,
    double timeout_sec = 10.0)
  {
    if (xyz_rxryrz.size() < 3) {
      return {false, "xyz_rxryrz length must be at least 3"};
    }

    geometry_msgs::msg::Pose target_ee_pose;
    
    const auto current_tool_pose = get_tooltcp_pose();
    if (!current_tool_pose) {
        return {false, "current tool tcp pose unavailable"};
    }
    const auto target_tool_pose = build_relative_pose(*current_tool_pose, xyz_rxryrz);
    target_ee_pose = Tool2eePose(target_tool_pose);

    const auto current_mode = get_current_mode();
    if (current_mode == MODE_CARTESIAN_TRACKING) {
      if (!arm2pose(target_ee_pose)) {
        return {false, "arm2pose publish failed"};
      }
    } else if (current_mode == MODE_PLAN_EXECUTION || current_mode == MODE_PRIMITIVE_EXECUTION) {
      if (!move_l(target_ee_pose)) {
        return {false, "move_l failed"};
      }
    } else {
      return {false, "current mode not supported for tool_move_l_relative_and_wait: " + current_mode};
    }
    return wait_pose_arrival(target_ee_pose, position_tolerance, orientation_tolerance, timeout_sec);
  }

  /// 工具坐标系相对移动，强制走 plan execution 路径（move_l → /arm/move_l）
  std::pair<bool, std::string> tool_move_l_relative_plan_and_wait(
    const std::vector<double> & xyz_rxryrz,
    double position_tolerance = 0.005,
    double orientation_tolerance = 0.02,
    double timeout_sec = 10.0)
  {
    if (xyz_rxryrz.size() < 3) {
      return {false, "xyz_rxryrz length must be at least 3"};
    }

    geometry_msgs::msg::Pose target_ee_pose;

    const auto current_tool_pose = get_tooltcp_pose();
    if (!current_tool_pose) {
      return {false, "current tool tcp pose unavailable"};
    }
    const auto target_tool_pose = build_relative_pose(*current_tool_pose, xyz_rxryrz);
    target_ee_pose = Tool2eePose(target_tool_pose);

    RCLCPP_INFO(get_logger(),
      "tool_movel_plan target_ee_pose: pos=[%.4f, %.4f, %.4f] ori=[%.4f, %.4f, %.4f, %.4f]",
      target_ee_pose.position.x, target_ee_pose.position.y, target_ee_pose.position.z,
      target_ee_pose.orientation.x, target_ee_pose.orientation.y,
      target_ee_pose.orientation.z, target_ee_pose.orientation.w);

    if (!move_l(target_ee_pose)) {
      return {false, "move_l failed"};
    }
    return wait_pose_arrival(target_ee_pose, position_tolerance, orientation_tolerance, timeout_sec);
  }

  std::optional<geometry_msgs::msg::Pose> get_tcp_pose() const
  {
    std::lock_guard<std::mutex> lock(tcp_lock_);
    if (!arm_tcp_status_) {
      return std::nullopt;
    }
    return arm_tcp_status_->pose;
  }

  std::optional<geometry_msgs::msg::Pose> get_tooltcp_pose() const
  {
    const auto ee_pose = get_tcp_pose();
    if (!ee_pose) {
      return std::nullopt;
    }
    return transformer_tool::compose_pose(*ee_pose, t_ee_to_tooltcp_);
  }

  geometry_msgs::msg::Pose Tool2eePose(const geometry_msgs::msg::Pose & target_pose) const
  {
    return transformer_tool::solve_parent_pose_from_child_pose(target_pose, t_ee_to_tooltcp_);
  }

  /// 当前工具 TCP 沿工具系 xyz_rxryrz 偏移后，转换到法兰/EE 位姿（与 tool_movel_plan 同一套变换）
  std::optional<geometry_msgs::msg::Pose> tool_relative_target_ee(
    const std::vector<double> & xyz_rxryrz) const
  {
    if (xyz_rxryrz.size() < 3) {
      return std::nullopt;
    }
    const auto current_tool_pose = get_tooltcp_pose();
    if (!current_tool_pose) {
      return std::nullopt;
    }
    return Tool2eePose(build_relative_pose(*current_tool_pose, xyz_rxryrz));
  }

  std::optional<std::vector<double>> get_joint_positions() const
  {
    std::lock_guard<std::mutex> lock(joint_lock_);
    if (!arm_joint_status_) {
      return std::nullopt;
    }
    return arm_joint_status_->position;
  }

  std::string get_mode() const
  {
    std::lock_guard<std::mutex> lock(mode_lock_);
    return arm_mode_status_.value_or("");
  }

private:
  template<typename ServiceT>
  bool call_service(
    const std::shared_ptr<rclcpp::Client<ServiceT>> & client,
    const std::shared_ptr<typename ServiceT::Request> & request,
    const std::string & name)
  {
    if (!client->wait_for_service(std::chrono::seconds(1))) {
      RCLCPP_ERROR(get_logger(), "%s service unavailable", name.c_str());
      return false;
    }
    auto future = client->async_send_request(request);
    if (future.wait_for(std::chrono::seconds(10)) != std::future_status::ready) {
      RCLCPP_ERROR(get_logger(), "%s 服务调用超时", name.c_str());
      return false;
    }
    try {
      const auto response = future.get();
      if (response->success) {
        RCLCPP_INFO(get_logger(), "%s ok: %s", name.c_str(), response->message.c_str());
        return true;
      }
      RCLCPP_WARN(get_logger(), "%s failed: %s", name.c_str(), response->message.c_str());
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "%s 服务调用异常: %s", name.c_str(), e.what());
    }
    return false;
  }

  std::string declare_get(const std::string & name, const std::string & default_value)
  {
    declare_parameter<std::string>(name, default_value);
    const auto value = get_parameter(name).as_string();
    RCLCPP_INFO(get_logger(), "%s: %s", name.c_str(), value.c_str());
    return value;
  }

  std::string get_current_mode() const
  {
    auto mode = get_mode();
    std::transform(mode.begin(), mode.end(), mode.begin(), ::tolower);
    mode.erase(0, mode.find_first_not_of(" \t\n\r") == std::string::npos ? mode.size() : mode.find_first_not_of(" \t\n\r"));
    while (!mode.empty() && std::isspace(static_cast<unsigned char>(mode.back()))) {
      mode.pop_back();
    }
    return mode;
  }

  bool ensure_mode(const std::vector<std::string> & allowed_modes, const std::string & action_name) const
  {
    const auto current_mode = get_current_mode();
    if (std::find(allowed_modes.begin(), allowed_modes.end(), current_mode) != allowed_modes.end()) {
      return true;
    }
    RCLCPP_WARN(get_logger(), "%s: 当前模式为 %s，跳过调用", action_name.c_str(), current_mode.c_str());
    return false;
  }

  geometry_msgs::msg::Pose build_relative_pose(
    const geometry_msgs::msg::Pose & current_pose,
    const std::vector<double> & xyz_rxryrz) const
  {
    const double droll = xyz_rxryrz.size() > 3 ? xyz_rxryrz[3] : 0.0;
    const double dpitch = xyz_rxryrz.size() > 4 ? xyz_rxryrz[4] : 0.0;
    const double dyaw = xyz_rxryrz.size() > 5 ? xyz_rxryrz[5] : 0.0;
    const auto q_delta = transformer_tool::quaternion_from_euler(droll, dpitch, dyaw);
    const auto q_target = transformer_tool::quaternion_multiply(current_pose.orientation, q_delta);
    const auto offset = transformer_tool::rotate_vector(q_target, {xyz_rxryrz[0], xyz_rxryrz[1], xyz_rxryrz[2]});
    auto target_pose = current_pose;
    target_pose.position.x += offset[0];
    target_pose.position.y += offset[1];
    target_pose.position.z += offset[2];
    target_pose.orientation = q_target;
    return target_pose;
  }

  std::optional<std::pair<geometry_msgs::msg::Quaternion, geometry_msgs::msg::Quaternion>>
  get_fixed_orientations() const
  {
    std::lock_guard<std::mutex> lock(fixed_ori_lock_);
    if (!fixed_ee_orientation_ || !fixed_tool_orientation_) {
      return std::nullopt;
    }
    return std::make_pair(*fixed_ee_orientation_, *fixed_tool_orientation_);
  }

  void pose_callback(const flexiv_ros2_interfaces::msg::FlexivTcpState & msg)
  {
    std::lock_guard<std::mutex> lock(tcp_lock_);
    arm_tcp_status_ = msg;
  }

  void joint_callback(const flexiv_ros2_interfaces::msg::FlexivJointState & msg)
  {
    std::lock_guard<std::mutex> lock(joint_lock_);
    arm_joint_status_ = msg;
  }

  void mode_callback(const std_msgs::msg::String & msg)
  {
    std::lock_guard<std::mutex> lock(mode_lock_);
    arm_mode_status_ = msg.data;
  }

  double now_sec() const
  {
    return static_cast<double>(now().nanoseconds()) / 1e9;
  }

  std::string arm_pose_cmd_topicname_;
  std::string arm_joint_cmd_topicname_;
  std::string arm_pose_enable_servername_;
  std::string arm_free_enable_servername_;
  std::string arm_move_l_servername_;
  std::string arm_stop_servername_;
  std::string arm_joint_tracking_servername_;
  std::string arm_zero_torque_servername_;
  transformer_tool::Matrix4 t_ee_to_tooltcp_{};

  mutable std::mutex tcp_lock_;
  mutable std::mutex joint_lock_;
  mutable std::mutex mode_lock_;
  mutable std::mutex fixed_ori_lock_;
  std::optional<flexiv_ros2_interfaces::msg::FlexivTcpState> arm_tcp_status_;
  std::optional<flexiv_ros2_interfaces::msg::FlexivJointState> arm_joint_status_;
  std::optional<std::string> arm_mode_status_;
  std::optional<geometry_msgs::msg::Quaternion> fixed_ee_orientation_;
  std::optional<geometry_msgs::msg::Quaternion> fixed_tool_orientation_;

  rclcpp::Client<flexiv_ros2_interfaces::srv::EnableCartTracking>::SharedPtr arm_pose_client_;
  rclcpp::Client<flexiv_ros2_interfaces::srv::EnableFreeDrive>::SharedPtr arm_free_client_;
  rclcpp::Client<flexiv_ros2_interfaces::srv::MoveL>::SharedPtr arm_move_l_client_;
  rclcpp::Client<flexiv_ros2_interfaces::srv::StopRobot>::SharedPtr arm_stop_client_;
  rclcpp::Client<flexiv_ros2_interfaces::srv::EnableJointTracking>::SharedPtr arm_joint_tracking_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr arm_zero_torque_client_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr arm_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr arm_joint_publisher_;
  rclcpp::Subscription<flexiv_ros2_interfaces::msg::FlexivTcpState>::SharedPtr pose_sub_;
  rclcpp::Subscription<flexiv_ros2_interfaces::msg::FlexivJointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;

  /// 内部专属 executor，用于在独立线程驱动服务客户端响应回调，
  /// 避免 call_service 中的 future.wait_for() 在外部 executor 线程上死锁。
  rclcpp::CallbackGroup::SharedPtr srv_group_;
  rclcpp::executors::SingleThreadedExecutor srv_executor_;
  std::thread srv_executor_thread_;
};

}  // namespace common_utils_cpp
