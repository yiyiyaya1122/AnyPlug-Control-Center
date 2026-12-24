/// [Step 1] 依赖 — 键盘控制头文件（含 arm/rgi）、字符串/时间/线程
#include "task_handle/keyboard_controller.hpp"

#include <algorithm>
#include <chrono>
#include <thread>

namespace task_handle
{

namespace
{
/// [Step 2] 字符串辅助：转小写 + 去首尾空白
std::string lower_trim(std::string text)
{
  text.erase(0, text.find_first_not_of(" \t\n\r") == std::string::npos
    ? text.size() : text.find_first_not_of(" \t\n\r"));
  while (!text.empty() && std::isspace(static_cast<unsigned char>(text.back()))) {
    text.pop_back();
  }
  std::transform(text.begin(), text.end(), text.begin(), ::tolower);
  return text;
}
}  // namespace

/// [Step 3] 构造函数：声明全部快捷键参数，创建数据采集客户端、键盘订阅和 RGI 旋转工具控制器
KeyboardController::KeyboardController(std::shared_ptr<common_utils_cpp::ArmControl> arm_control)
: rclcpp::Node("KeyboardController"), arm_control_(std::move(arm_control))
{
  publish_rate_ = declare_parameter<int>("publish_rate", 15);
  pedal_key_ = declare_parameter<std::string>("pedal_key", "scroll_lock");
  start_key_ = declare_parameter<std::string>("start_key", "f1");
  stop_key_ = declare_parameter<std::string>("stop_key", "f2");
  left_rotation_key_ = declare_parameter<std::string>("left_rotation_key", "f4");
  right_rotation_key_ = declare_parameter<std::string>("right_rotation_key", "f5");
  line_tool_key_ = declare_parameter<std::string>("line_tool_key", "f6");
  tool_2init_key_ = declare_parameter<std::string>("tool_2init_key", "f7");
  arm_pos1_key_ = declare_parameter<std::string>("arm_pos1_key", "f8");
  arm_pos2_key_ = declare_parameter<std::string>("arm_pos2_key", "no work");
  arm_plug2work_key_ = declare_parameter<std::string>("arm_plug2work_key", "f10");
  arm_free_key_ = declare_parameter<std::string>("arm_free_key", "f11");
  arm_pose_key_ = declare_parameter<std::string>("arm_pose_key", "f12");
  arm_joint_key_ = declare_parameter<std::string>("arm_joint_key", "end");

  RCLCPP_INFO(get_logger(), "param publish_rate: %d", publish_rate_);
  start_client_ = create_client<std_srvs::srv::Trigger>("start_collect");
  stop_client_ = create_client<std_srvs::srv::Trigger>("stop_collect");
  keyboard_sub_ = create_subscription<std_msgs::msg::String>(
    "/keyboard_input", 10,
    [this](const std_msgs::msg::String::SharedPtr msg) { on_keyboard_input(msg); });
  /// [Step 4] 创建 RGI 旋转工具控制器节点
  rgi_rot_ = std::make_shared<common_utils_cpp::RgirotController>("rgi_rot_control");
  RCLCPP_INFO(get_logger(), "Keyboard controller ready!");
}

/// [Step 5] 键盘消息处理：单字符进命令缓冲，Enter 执行；功能键直接匹配
void KeyboardController::on_keyboard_input(const std_msgs::msg::String::SharedPtr msg)
{
  const auto key = lower_trim(msg->data);
  try {
    RCLCPP_INFO(get_logger(), "key pressed! %s", key.c_str());
    if (key == "enter") {
      const std::string cmd(cmd_buffer_.begin(), cmd_buffer_.end());
      cmd_buffer_.clear();
      dispatch_cmd(cmd);
      return;
    }
    if (key.size() == 1) {
      cmd_buffer_.push_back(key[0]);
      if (cmd_buffer_.size() > cmd_max_len_) {
        cmd_buffer_.erase(cmd_buffer_.begin());
      }
      return;
    }

    if (key == pedal_key_) {
      rgi_rot_->move_line(tool_line_2_);
    } else if (key == start_key_) {
      start_collection();
    } else if (key == stop_key_) {
      stop_collection();
    } else if (key == left_rotation_key_) {
      right_rotation_cmd_ = true;
      left_rotation_cmd_ ? rgi_rot_->left_rot_end() : rgi_rot_->stop_rot();
      left_rotation_cmd_ = !left_rotation_cmd_;
    } else if (key == right_rotation_key_) {
      left_rotation_cmd_ = true;
      right_rotation_cmd_ ? rgi_rot_->right_rot_end() : rgi_rot_->stop_rot();
      right_rotation_cmd_ = !right_rotation_cmd_;
    } else if (key == line_tool_key_) {
      line_tool_cmd_ ? rgi_rot_->move_line(tool_line_1_) : rgi_rot_->move_line(tool_line_0_);
      line_tool_cmd_ = !line_tool_cmd_;
      left_rotation_cmd_ = right_rotation_cmd_ = true;
    } else if (key == tool_2init_key_) {
      rgi_rot_->init_pos();
      left_rotation_cmd_ = right_rotation_cmd_ = line_tool_cmd_ = true;
    } else if (key == arm_pos1_key_) {
      /// [Step 6] 臂位置1预设：切 Joint 模式 → 发关节 → 等5s → 旋转90° → 推线 → 切 Free
      if (arm_control_->joint_tracking_enable()) {
        arm_control_->arm2joint(arm_control_->joint_1);
        std::this_thread::sleep_for(std::chrono::seconds(5));
        rgi_rot_->move_rot(90);
        std::this_thread::sleep_for(std::chrono::seconds(1));
        rgi_rot_->move_line(tool_line_2_);
        left_rotation_cmd_ = right_rotation_cmd_ = line_tool_cmd_ = true;
        arm_control_->free_enable();
      }
    } else if (key == arm_plug2work_key_) {
      /// [Step 7] 插头→工位：基坐标 +Z 抬 5cm → joint 到1 → 等5s → 旋转90° → 推线 → Free
      if (!arm_control_->move_l_relative_and_wait({0.0, 0.0, 0.05}).first) {
        RCLCPP_WARN(get_logger(), "move_l failed: %s", key.c_str());
        return;
      }
      if (arm_control_->joint_tracking_enable()) {
        arm_control_->arm2joint(arm_control_->joint_1);
        std::this_thread::sleep_for(std::chrono::seconds(5));
        rgi_rot_->move_rot(90);
        std::this_thread::sleep_for(std::chrono::seconds(1));
        rgi_rot_->move_line(tool_line_2_);
        left_rotation_cmd_ = right_rotation_cmd_ = line_tool_cmd_ = true;
        arm_control_->free_enable();
      } else {
        RCLCPP_WARN(get_logger(), "Arm joint tracking enable failed: %s", key.c_str());
      }
    } else if (key == arm_free_key_) {
      dispatch_cmd("armfree");
    } else if (key == arm_pose_key_) {
      dispatch_cmd("armpose");
    } else if (key == arm_joint_key_) {
      dispatch_cmd("armjoint");
    } else {
      RCLCPP_INFO(get_logger(), "Unknown key: %s", key.c_str());
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Error in _on_keyboard_input: %s  %s", key.c_str(), e.what());
  }
}

/// [Step 8] 命令分发：armfree/armpose/armjoint 三模式切换
void KeyboardController::dispatch_cmd(const std::string & cmd)
{
  if (cmd == "armfree") {
    RCLCPP_INFO(get_logger(), "cmd armfree: calling free_enable()");
    if (!arm_control_->free_enable()) {
      RCLCPP_WARN(get_logger(), "armfree: free_enable() failed");
    }
  } else if (cmd == "armpose") {
    RCLCPP_INFO(get_logger(), "cmd armpose: calling pose_enable()");
    if (!arm_control_->pose_enable()) {
      RCLCPP_WARN(get_logger(), "armpose: pose_enable() failed");
    }
  } else if (cmd == "armjoint") {
    RCLCPP_INFO(get_logger(), "cmd armjoint: calling joint()");
    if (!arm_control_->joint_tracking_enable()) {
      RCLCPP_WARN(get_logger(), "armjoint: joint_enable() failed");
    }
  } else {
    RCLCPP_WARN(get_logger(), "Unknown cmd: '%s'", cmd.c_str());
  }
}

/// [Step 9] 异步启动数据采集服务
void KeyboardController::start_collection()
{
  if (!start_client_->wait_for_service(std::chrono::seconds(1))) {
    RCLCPP_ERROR(get_logger(), "Start collection service unavailable");
    return;
  }
  start_client_->async_send_request(
    std::make_shared<std_srvs::srv::Trigger::Request>(),
    [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
      const auto response = future.get();
      if (response->success) {
        RCLCPP_INFO(get_logger(), "Data collection started: %s", response->message.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "Failed to start collection: %s", response->message.c_str());
      }
    });
}

/// [Step 10] 异步停止数据采集服务
void KeyboardController::stop_collection()
{
  if (!stop_client_->wait_for_service(std::chrono::seconds(1))) {
    RCLCPP_ERROR(get_logger(), "Stop collection service unavailable");
    return;
  }
  stop_client_->async_send_request(
    std::make_shared<std_srvs::srv::Trigger::Request>(),
    [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
      const auto response = future.get();
      if (response->success) {
        RCLCPP_INFO(get_logger(), "Data collection stopped: %s", response->message.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "Failed to stop collection: %s", response->message.c_str());
      }
    });
}

}  // namespace task_handle
