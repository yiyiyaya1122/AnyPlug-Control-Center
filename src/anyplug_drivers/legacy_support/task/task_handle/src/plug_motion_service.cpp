/// [Step 1] 依赖 — 服务定义、变换工具、数学/进程信息
#include "task_handle/plug_motion_service.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <unistd.h>
#include <vector>

#include "common_utils_cpp/transformer_tool.hpp"

namespace task_handle
{

namespace
{
constexpr auto kReturnServiceTimeout = std::chrono::seconds(125);

const std::array<double, 7> kReturnTarget{
  15.2939, 3.2948, -9.0364, 145.7388, 3.6765, 145.3806, 85.2194};
const std::vector<double> kReturnWaypoints{
  -73.3131, 22.3951, 21.4883, 104.6161, 3.6516, 1.6268, -91.9790,
  5.5812, -15.3530, -14.0421, 133.1741, -20.2588, 153.5464, 99.5521};

/// 复位区域：与 robot_qt_ui/ros_node.py 中 _RESET_REGIONS 保持一致。
/// 第 1 项为默认轨迹，其余项按法兰 XYZ 位置依次匹配。
struct ResetRegion
{
  std::array<std::array<double, 2>, 3> xyz;                 // [[xmin,xmax],[ymin,ymax],[zmin,zmax]]，米
  std::vector<std::array<double, 7>> joint_positions_deg;   // 每项 7 关节角(deg)，最后一项为目标
};

const std::vector<ResetRegion> kResetRegions{
  {
    { {{-0.4, 0.2}, {-0.6, 0.0}, {-1.0, 1.0}} },
    {
      {-73.3131, 22.3951, 21.4883, 104.6161, 3.6516, 1.6268, -91.9790},
      {15.2939, 3.2948, -9.0364, 145.7388, 3.6765, 145.3806, 85.2194},
    },
  },
  {
    { {{0.0, 0.7}, {-0.3, 0.3}, {0.1, 1.0}} },
    {
      {12.7944,-21.3754,-9.6090,127.8497,-0.9413,147.2662,91.8171},
      {15.2939, 3.2948, -9.0364, 145.7388, 3.6765, 145.3806, 85.2194},
    },
  },
  {
    { {{0.0, 0.7}, {-0.3, 0.3}, {-0.2, 0.1}} },
    {
      {19.2592,-37.0308,10.1921,117.4849,-1.3956,67.1853,29.2455},
      {12.7944,-21.3754,-9.6090,127.8497,-0.9413,147.2662,91.8171},
      {15.2939, 3.2948, -9.0364, 145.7388, 3.6765, 145.3806, 85.2194},
    },
  },
};
}  // namespace

/// [Step 2] 构造函数：绑定 arm_control + rgi_rot，注册到位 / 拔插头服务
PlugMotionService::PlugMotionService(
  std::shared_ptr<common_utils_cpp::ArmControl> arm_control,
  std::shared_ptr<common_utils_cpp::RgirotController> rgi_rot)
: rclcpp::Node("plug_motion_service"), arm_control_(std::move(arm_control)), rgi_rot_(std::move(rgi_rot))
{
  declare_parameter<double>("tool_r", 0.042);
  declare_parameter<std::string>("rot_axis", "y");
  move_to_plug_position_up_srv_ = create_service<plug_interface::srv::ArmToPose>(
    "~/move_to_plug_position_up",
    std::bind(&PlugMotionService::handle_move_to_plug_position_up, this,
              std::placeholders::_1, std::placeholders::_2));
  move_to_plug_pose_srv_ = create_service<plug_interface::srv::MoveToPlugPose>(
    "~/move_to_plug_pose",
    std::bind(&PlugMotionService::handle_move_to_plug_pose, this,
              std::placeholders::_1, std::placeholders::_2));
  move_to_tool_rotation_plug_pose_srv_ =
    create_service<plug_interface::srv::MoveToToolRotationPlugPose>(
    "/task_handle_node/move_to_toolR_plug_pose",
    std::bind(&PlugMotionService::handle_move_to_tool_rotation_plug_pose, this,
              std::placeholders::_1, std::placeholders::_2));
  out_plug_srv_ = create_service<plug_interface::srv::ArmMovel>(
    "/out_plug",
    std::bind(&PlugMotionService::handle_out_plug, this,
              std::placeholders::_1, std::placeholders::_2));

  return_client_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant, false);
  return_move_j_client_ = create_client<anyplug_interfaces::srv::MoveJ>(
    "/arm/move_j", rmw_qos_profile_services_default, return_client_group_);
  return_tool_client_ = create_client<plug_interface::srv::ToolDahunnCtrl>(
    "/task_handle_node/tool_dahunn_ctrl", rmw_qos_profile_services_default, return_client_group_);
  return_client_executor_.add_callback_group(return_client_group_, get_node_base_interface());
  return_client_executor_thread_ = std::thread([this]() {return_client_executor_.spin();});
  return_worker_ = std::thread([this]() {
    std::unique_lock<std::mutex> lock(return_worker_mutex_);
    while (true) {
      return_worker_cv_.wait(lock, [this]() {return return_requested_ || return_stopping_;});
      if (return_stopping_) {
        break;
      }
      return_requested_ = false;
      lock.unlock();
      try {
        run_return();
      } catch (const std::exception & e) {
        RCLCPP_ERROR(get_logger(), "Return action exception: %s", e.what());
      } catch (...) {
        RCLCPP_ERROR(get_logger(), "Return action failed with unknown exception");
      }
      return_running_.store(false);
      lock.lock();
    }
  });
  return_srv_ = create_service<std_srvs::srv::Trigger>(
    "/task_handle_node/return",
    std::bind(&PlugMotionService::handle_return, this,
              std::placeholders::_1, std::placeholders::_2));
  reset_worker_ = std::thread([this]() {
    std::unique_lock<std::mutex> lock(reset_worker_mutex_);
    while (true) {
      reset_worker_cv_.wait(lock, [this]() {return reset_requested_ || reset_stopping_;});
      if (reset_stopping_) {
        break;
      }
      reset_requested_ = false;
      lock.unlock();
      try {
        run_arm_joint_reset();
      } catch (const std::exception & e) {
        RCLCPP_ERROR(get_logger(), "Arm joint reset exception: %s", e.what());
      } catch (...) {
        RCLCPP_ERROR(get_logger(), "Arm joint reset failed with unknown exception");
      }
      reset_running_.store(false);
      lock.lock();
    }
  });
  arm_joint_reset_srv_ = create_service<std_srvs::srv::Trigger>(
    "/task_handle_node/arm_joint_reset",
    std::bind(&PlugMotionService::handle_arm_joint_reset, this,
              std::placeholders::_1, std::placeholders::_2));
  RCLCPP_INFO(get_logger(), "PlugMotion service ready! pid=%d instance=%p", getpid(), this);
}

PlugMotionService::~PlugMotionService()
{
  {
    std::lock_guard<std::mutex> lock(return_worker_mutex_);
    return_stopping_ = true;
  }
  return_worker_cv_.notify_one();
  if (return_worker_.joinable()) {
    return_worker_.join();
  }
  {
    std::lock_guard<std::mutex> lock(reset_worker_mutex_);
    reset_stopping_ = true;
  }
  reset_worker_cv_.notify_one();
  if (reset_worker_.joinable()) {
    reset_worker_.join();
  }
  return_client_executor_.cancel();
  if (return_client_executor_thread_.joinable()) {
    return_client_executor_thread_.join();
  }
}

/// [Step 3] 根据工具旋转角度和旋转轴，计算法兰在基坐标系下应运动的位姿（补偿旋转中心偏移）
std::optional<geometry_msgs::msg::Pose> PlugMotionService::compute_flange_for_rot_point(
  const geometry_msgs::msg::Pose & goal_pose, double r, const std::string & rot_axis)
{
  const auto tool_state = rgi_rot_->get_tool_state();
  if (!tool_state || tool_state->size() < 2) {
    RCLCPP_ERROR(get_logger(), "_compute_flange_for_rot_point: 未收到工具状态");
    return std::nullopt;
  }
  return compute_flange_for_rot_point(goal_pose, r, rot_axis, (*tool_state)[1]);
}

std::optional<geometry_msgs::msg::Pose> PlugMotionService::compute_flange_for_rot_point(
  const geometry_msgs::msg::Pose & goal_pose, double r, const std::string & rot_axis,
  double tool_rotation)
{
  const double d_rad = tool_rotation * M_PI / 180.0;
  std::array<double, 3> p_rot_tcp{};
  if (rot_axis == "z") {
    p_rot_tcp = {r * std::cos(d_rad), r * std::sin(d_rad), 0.0};
  } else if (rot_axis == "x") {
    p_rot_tcp = {0.0, r * std::cos(d_rad), r * std::sin(d_rad)};
  } else if (rot_axis == "y") {
    p_rot_tcp = {-r * std::cos(d_rad), 0.0, r * std::sin(d_rad)};
  } else {
    RCLCPP_ERROR(get_logger(), "_compute_flange_for_rot_point: 不支持的旋转轴 %s", rot_axis.c_str());
    return std::nullopt;
  }
  /// [Step 4] 将 TCP 局部偏移旋转到世界坐标系，计算法兰目标位姿
  const auto offset_world = common_utils_cpp::transformer_tool::rotate_vector(goal_pose.orientation, p_rot_tcp);
  auto result = goal_pose;
  result.position.x -= offset_world[0];
  result.position.y -= offset_world[1];
  result.position.z -= offset_world[2];
  RCLCPP_INFO(
    get_logger(), "compute_flange: d=%.1f goal=(%.4f, %.4f, %.4f) -> flange=(%.4f, %.4f, %.4f)",
    d_rad * 180.0 / M_PI, goal_pose.position.x, goal_pose.position.y, goal_pose.position.z,
    result.position.x, result.position.y, result.position.z);
  return result;
}

std::optional<geometry_msgs::msg::Pose> PlugMotionService::compensate_goal_to_flange(
  const geometry_msgs::msg::Pose & goal_pose, std::string & err)
{
  const double tool_r = get_parameter("tool_r").as_double();
  auto rot_axis = get_parameter("rot_axis").as_string();
  std::transform(rot_axis.begin(), rot_axis.end(), rot_axis.begin(), ::tolower);
  if (rot_axis != "x" && rot_axis != "y" && rot_axis != "z") {
    err = "参数 rot_axis 必须为 x/y/z，实际 " + rot_axis;
    return std::nullopt;
  }

  auto plug_goal_pose = goal_pose;
  const auto delta_world = common_utils_cpp::transformer_tool::rotate_vector(
    plug_goal_pose.orientation, {0.0, 0.0, tool_r});
  plug_goal_pose.position.x += delta_world[0];
  plug_goal_pose.position.y += delta_world[1];
  plug_goal_pose.position.z += delta_world[2];

  const auto flange_pose = compute_flange_for_rot_point(plug_goal_pose, tool_r, rot_axis);
  if (!flange_pose) {
    err = "法兰位姿计算失败（工具状态未就绪或旋转轴参数有误）";
    return std::nullopt;
  }
  return flange_pose;
}

std::optional<geometry_msgs::msg::Pose> PlugMotionService::compensate_goal_to_flange(
  const geometry_msgs::msg::Pose & goal_pose, double tool_rotation, std::string & err)
{
  const double tool_r = get_parameter("tool_r").as_double();
  auto rot_axis = get_parameter("rot_axis").as_string();
  std::transform(rot_axis.begin(), rot_axis.end(), rot_axis.begin(), ::tolower);
  if (rot_axis != "x" && rot_axis != "y" && rot_axis != "z") {
    err = "参数 rot_axis 必须为 x/y/z，实际 " + rot_axis;
    return std::nullopt;
  }

  auto plug_goal_pose = goal_pose;
  const auto delta_world = common_utils_cpp::transformer_tool::rotate_vector(
    plug_goal_pose.orientation, {0.0, 0.0, tool_r});
  plug_goal_pose.position.x += delta_world[0];
  plug_goal_pose.position.y += delta_world[1];
  plug_goal_pose.position.z += delta_world[2];

  return compute_flange_for_rot_point(plug_goal_pose, tool_r, rot_axis, tool_rotation);
}

/// [Step 5] 插头位置上移：目标位姿沿 +Z 偏移 tool_r，再按旋转中心补偿后到达法兰位姿
void PlugMotionService::handle_move_to_plug_position_up(
  const std::shared_ptr<plug_interface::srv::ArmToPose::Request> request,
  std::shared_ptr<plug_interface::srv::ArmToPose::Response> response)
{
  std::string err;
  const auto flange_pose = compensate_goal_to_flange(request->target_pose, err);
  if (!flange_pose) {
    response->success = false;
    response->message = err;
    return;
  }
  const auto [ok, message] = arm_control_->arm2pose_plan_and_wait(*flange_pose);
  response->success = ok;
  response->message = message;
}

void PlugMotionService::handle_move_to_plug_pose(
  const std::shared_ptr<plug_interface::srv::MoveToPlugPose::Request> request,
  std::shared_ptr<plug_interface::srv::MoveToPlugPose::Response> response)
{
  std::string err;
  const auto flange_pose = compensate_goal_to_flange(request->target_pose, err);
  if (!flange_pose) {
    response->success = false;
    response->message = err;
    return;
  }

  const double linear_vel = request->linear_vel > 0.0 ? request->linear_vel : 0.2;
  const std::string zone_radius = request->zone_radius.empty() ? "Z50" : request->zone_radius;
  std::vector<geometry_msgs::msg::Pose> waypoints;
  if (request->via_tool_z > 0.0) {
    const auto via_ee = arm_control_->tool_relative_target_ee({0.0, 0.0, request->via_tool_z});
    if (!via_ee) {
      response->success = false;
      response->message = "计算工具Z抬高路点失败（当前工具位姿不可用）";
      return;
    }
    waypoints.push_back(*via_ee);
    RCLCPP_INFO(
      get_logger(),
      "move_to_plug_pose: via_tool_z=%.3f via_ee=(%.4f, %.4f, %.4f) vel=%.2f zone=%s",
      request->via_tool_z, via_ee->position.x, via_ee->position.y, via_ee->position.z,
      linear_vel, zone_radius.c_str());
  } else {
    RCLCPP_INFO(
      get_logger(), "move_to_plug_pose: no via vel=%.2f zone=%s",
      linear_vel, zone_radius.c_str());
  }

  const auto [ok, message] = arm_control_->arm2pose_plan_and_wait(
    *flange_pose, 0.005, 0.02, 10.0, linear_vel, zone_radius, waypoints);
  response->success = ok;
  response->message = message;
}

void PlugMotionService::handle_move_to_tool_rotation_plug_pose(
  const std::shared_ptr<plug_interface::srv::MoveToToolRotationPlugPose::Request> request,
  std::shared_ptr<plug_interface::srv::MoveToToolRotationPlugPose::Response> response)
{
  if (request->tool_rotation < -90 || request->tool_rotation > 270) {
    response->success = false;
    response->message = "tool_rotation 必须在 [-90, 270] 范围内";
    return;
  }

  std::string err;
  const auto flange_pose = compensate_goal_to_flange(
    request->target_pose, request->tool_rotation, err);
  if (!flange_pose) {
    response->success = false;
    response->message = err;
    return;
  }

  const double linear_vel = request->linear_vel > 0.0 ? request->linear_vel : 0.2;
  const std::string zone_radius = request->zone_radius.empty() ? "Z50" : request->zone_radius;
  RCLCPP_INFO(
    get_logger(), "move_to_toolR_plug_pose: rotation=%d vel=%.2f zone=%s",
    request->tool_rotation, linear_vel, zone_radius.c_str());
  const auto [ok, message] = arm_control_->arm2pose_plan_and_wait(
    *flange_pose, 0.005, 0.02, 10.0, linear_vel, zone_radius);
  response->success = ok;
  response->message = message;
}

/// [Step 6] 拔插头：根据工具角度计算 TCP 偏移，沿旋转中心切向退出
void PlugMotionService::handle_return(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  bool expected = false;
  if (!return_running_.compare_exchange_strong(expected, true)) {
    response->success = false;
    response->message = "return is already running";
    return;
  }

  {
    std::lock_guard<std::mutex> lock(return_worker_mutex_);
    if (return_stopping_) {
      return_running_.store(false);
      response->success = false;
      response->message = "return service is stopping";
      return;
    }
    return_requested_ = true;
  }
  return_worker_cv_.notify_one();
  response->success = true;
  response->message = "return accepted";
}

void PlugMotionService::run_return()
{
  RCLCPP_INFO(get_logger(), "Return action started");
  if (!return_move_j_client_->wait_for_service(std::chrono::seconds(5))) {
    RCLCPP_ERROR(get_logger(), "Return failed: /arm/move_j unavailable");
    return;
  }
  if (return_stopping_.load()) {
    return;
  }

  auto move_request = std::make_shared<anyplug_interfaces::srv::MoveJ::Request>();
  move_request->target_jnt_pos_deg = kReturnTarget;
  move_request->waypoints_deg = kReturnWaypoints;
  move_request->jnt_vel_scale = 60;
  move_request->zone_radius = "Z150";
  move_request->target_toler_level = 0;
  move_request->enable_relative_move = false;
  move_request->jnt_acc_multiplier = 3.0;
  auto move_future = return_move_j_client_->async_send_request(move_request);
  if (move_future.wait_for(std::chrono::seconds(30)) != std::future_status::ready) {
    RCLCPP_ERROR(get_logger(), "Return failed: /arm/move_j timed out");
    return;
  }
  const auto move_response = move_future.get();
  if (!move_response->success) {
    RCLCPP_ERROR(get_logger(), "Return failed while moving arm: %s", move_response->message.c_str());
    return;
  }
  if (return_stopping_.load()) {
    return;
  }

  if (!return_tool_client_->wait_for_service(std::chrono::seconds(5))) {
    RCLCPP_ERROR(get_logger(), "Return failed: tool control service unavailable");
    return;
  }
  auto tool_request = std::make_shared<plug_interface::srv::ToolDahunnCtrl::Request>();
  tool_request->grip_position = 950;
  tool_request->rot_degree = 90;
  auto tool_future = return_tool_client_->async_send_request(tool_request);
  if (tool_future.wait_for(kReturnServiceTimeout) != std::future_status::ready) {
    RCLCPP_ERROR(get_logger(), "Return failed: tool control timed out");
    return;
  }
  const auto tool_response = tool_future.get();
  if (!tool_response->success) {
    RCLCPP_ERROR(get_logger(), "Return failed while opening tool: %s", tool_response->message.c_str());
    return;
  }
  RCLCPP_INFO(get_logger(), "Return action completed");
}

void PlugMotionService::handle_arm_joint_reset(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  bool expected = false;
  if (!reset_running_.compare_exchange_strong(expected, true)) {
    response->success = false;
    response->message = "arm_joint_reset is already running";
    return;
  }
  {
    std::lock_guard<std::mutex> lock(reset_worker_mutex_);
    if (reset_stopping_) {
      reset_running_.store(false);
      response->success = false;
      response->message = "arm_joint_reset service is stopping";
      return;
    }
    reset_requested_ = true;
  }
  reset_worker_cv_.notify_one();
  response->success = true;
  response->message = "arm_joint_reset accepted";
}

void PlugMotionService::run_arm_joint_reset()
{
  RCLCPP_INFO(get_logger(), "Arm joint reset started");
  if (!return_move_j_client_->wait_for_service(std::chrono::seconds(5))) {
    RCLCPP_ERROR(get_logger(), "arm_joint_reset failed: /arm/move_j unavailable");
    return;
  }
  if (reset_stopping_.load()) {
    return;
  }

  const auto tcp_pose = arm_control_->get_tcp_pose();
  if (!tcp_pose) {
    RCLCPP_ERROR(get_logger(), "arm_joint_reset failed: 尚未收到机械臂法兰位姿");
    return;
  }

  size_t selected_index = 0;
  for (size_t index = 1; index < kResetRegions.size(); ++index) {
    const auto & xyz = kResetRegions[index].xyz;
    if (tcp_pose->position.x >= xyz[0][0] && tcp_pose->position.x <= xyz[0][1] &&
        tcp_pose->position.y >= xyz[1][0] && tcp_pose->position.y <= xyz[1][1] &&
        tcp_pose->position.z >= xyz[2][0] && tcp_pose->position.z <= xyz[2][1]) {
      selected_index = index;
      break;
    }
  }
  RCLCPP_INFO(get_logger(),
    "arm_joint_reset: 法兰位置 (%.4f, %.4f, %.4f)，选择复位区域 %zu",
    tcp_pose->position.x, tcp_pose->position.y, tcp_pose->position.z, selected_index + 1);

  const auto & joint_positions_deg = kResetRegions[selected_index].joint_positions_deg;
  if (joint_positions_deg.empty()) {
    RCLCPP_ERROR(get_logger(), "arm_joint_reset failed: 未配置预置位");
    return;
  }

  const std::array<double, 7> target = joint_positions_deg.back();
  std::vector<double> waypoints;
  for (size_t i = 0; i + 1 < joint_positions_deg.size(); ++i) {
    waypoints.insert(waypoints.end(), joint_positions_deg[i].begin(), joint_positions_deg[i].end());
  }

  auto move_request = std::make_shared<anyplug_interfaces::srv::MoveJ::Request>();
  move_request->target_jnt_pos_deg = target;
  move_request->waypoints_deg = waypoints;
  auto move_future = return_move_j_client_->async_send_request(move_request);
  if (move_future.wait_for(std::chrono::seconds(30)) != std::future_status::ready) {
    RCLCPP_ERROR(get_logger(), "arm_joint_reset failed: /arm/move_j timed out");
    return;
  }
  const auto move_response = move_future.get();
  if (!move_response->success) {
    RCLCPP_ERROR(get_logger(), "arm_joint_reset failed while moving arm: %s",
      move_response->message.c_str());
    return;
  }
  if (reset_stopping_.load()) {
    return;
  }

  if (!return_tool_client_->wait_for_service(std::chrono::seconds(5))) {
    RCLCPP_ERROR(get_logger(), "arm_joint_reset failed: tool control service unavailable");
    return;
  }
  auto tool_request = std::make_shared<plug_interface::srv::ToolDahunnCtrl::Request>();
  tool_request->grip_position = 950;
  tool_request->rot_degree = 90;
  auto tool_future = return_tool_client_->async_send_request(tool_request);
  if (tool_future.wait_for(kReturnServiceTimeout) != std::future_status::ready) {
    RCLCPP_ERROR(get_logger(), "arm_joint_reset failed: tool control timed out");
    return;
  }
  const auto tool_response = tool_future.get();
  if (!tool_response->success) {
    RCLCPP_ERROR(get_logger(), "arm_joint_reset failed while opening tool: %s",
      tool_response->message.c_str());
    return;
  }
  RCLCPP_INFO(get_logger(), "Arm joint reset completed");
}

void PlugMotionService::handle_out_plug(
  const std::shared_ptr<plug_interface::srv::ArmMovel::Request> request,
  std::shared_ptr<plug_interface::srv::ArmMovel::Response> response)
{
  if (request->xyz_rxryrz.size() < 2) {
    response->success = false;
    response->message = "xyz_rxryrz 长度不足，至少需要 2 个元素";
    return;
  }
  const auto tool_state = rgi_rot_->get_tool_state();
  if (!tool_state || tool_state->size() < 2) {
    response->success = false;
    response->message = "未收到工具状态，无法计算旋转中心方向";
    return;
  }
  const double dy = request->xyz_rxryrz[1];
  const double theta = (*tool_state)[1] * M_PI / 180.0;
  const double dx_tcp = 0.0;
  const double dy_tcp = -dy * std::cos(theta);
  const double dz_tcp = dy * std::sin(theta);
  RCLCPP_INFO(
    get_logger(), "out_plug: θ=%.1f° dy=%.1fcm -> toolTcp偏移 [%.4f, %.4f, %.4f]",
    theta * 180.0 / M_PI, dy * 100.0, dx_tcp, dy_tcp, dz_tcp);
  const auto [ok, message] = arm_control_->tool_move_l_relative_plan_and_wait({dx_tcp, dy_tcp, dz_tcp});//tool_move_l_relative_and_wait
  response->success = ok;
  response->message = message;
}

}  // namespace task_handle
