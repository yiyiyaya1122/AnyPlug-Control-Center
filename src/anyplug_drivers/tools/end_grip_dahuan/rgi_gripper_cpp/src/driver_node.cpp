/**
 * @brief RGI 夹爪简化驱动（仅行程）。
 */
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <fmt/format.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>

#include <rgi_gripper_interfaces/msg/state.hpp>

#include "common_utils_cpp/coredump.hpp"
#include "common_utils_cpp/ros_spdlog_bridge.hpp"
#include "rgi_gripper_cpp/modbus_session.hpp"
#include "rgi_gripper_cpp/register_map.hpp"

using namespace std::chrono_literals;

namespace {

std::string private_topic(const std::string & suffix)
{
  if (!suffix.empty() && suffix[0] == '/') {
    return "~" + suffix;
  }
  return "~/" + suffix;
}

}  // namespace

class RgiDriverNode : public rclcpp::Node
{
public:
  RgiDriverNode()
  : rclcpp::Node("rgi_gripper_driver")
  {
    declare_parameter("port", "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_BG004OJA-if00-port0");
    declare_parameter("baudrate", 115200);
    declare_parameter("device_id", 1);
    declare_parameter("timeout", 0.3);
    declare_parameter("force", 50);
    declare_parameter("speed", 60);
    declare_parameter("state_pub_hz", 10.0);
    declare_parameter("reconnect_period_s", 1.0);
    declare_parameter("cmd_topic", "/vla/gripper_cmd_raw");
    declare_parameter("state_topic", "/vla/gripper_state_raw");

    force_ = static_cast<int>(get_parameter("force").as_int());
    speed_ = static_cast<int>(get_parameter("speed").as_int());

    const std::string state_topic = get_parameter("state_topic").as_string();
    const std::string cmd_topic = get_parameter("cmd_topic").as_string();

    more_state_pub_ = create_publisher<rgi_gripper_interfaces::msg::State>(
      private_topic(state_topic + "_all"), 1);
    position_state_pub_ = create_publisher<sensor_msgs::msg::JointState>(
      private_topic(state_topic), 1);

    sub_ = create_subscription<std_msgs::msg::Int32MultiArray>(
      private_topic(cmd_topic), 1,
      std::bind(&RgiDriverNode::on_cmd, this, std::placeholders::_1));

    reconnect_timer_ = create_wall_timer(
      std::chrono::duration<double>(get_parameter("reconnect_period_s").as_double()),
      std::bind(&RgiDriverNode::reconnect_tick, this));

    const double hz = std::max(get_parameter("state_pub_hz").as_double(), 1e-3);
    state_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / hz),
      std::bind(&RgiDriverNode::state_tick, this));
  }

private:
  void reconnect_tick()
  {
    if (ready_) {
      return;
    }
    std::lock_guard<std::mutex> lock(io_mutex_);
    try {
      const std::string port = get_parameter("port").as_string();
      const int baud = static_cast<int>(get_parameter("baudrate").as_int());
      const int dev_id = static_cast<int>(get_parameter("device_id").as_int());
      const double timeout = get_parameter("timeout").as_double();

      if (mb_.connect(port, baud, dev_id, timeout)) {
        ready_ = true;
        RCLCPP_INFO(
          get_logger(), "Serial READY (%s@%d)", port.c_str(), baud);
      } else {
        ready_ = false;
        RCLCPP_WARN(get_logger(), "Serial NOT ready (connect failed)");
        mb_.disconnect();
      }
    } catch (const std::exception & e) {
      ready_ = false;
      RCLCPP_WARN(get_logger(), "Serial NOT ready: %s", e.what());
      mb_.disconnect();
    }
  }

  void apply_pos(int pos)
  {
    mb_.write_u16(rgi_gripper_cpp::REG_FORCE, static_cast<uint16_t>(force_));
    mb_.write_mul(
      rgi_gripper_cpp::REG_POS,
      {static_cast<uint16_t>(pos), static_cast<uint16_t>(speed_)});
    last_cmd_pos_ = pos;
  }

  void on_cmd(const std_msgs::msg::Int32MultiArray::SharedPtr msg)
  {
    if (msg->data.empty()) {
      return;
    }

    int pos = rgi_gripper_cpp::IGNORE_POS;
    const int cmd = static_cast<int>(msg->data[0]);
    if (cmd == 1) {
      pos = line_position_1_;
    } else if (cmd == 0) {
      pos = line_position_0_;
    }

    if (init_status_ == 0) {
      RCLCPP_WARN(get_logger(), "not init");
      return;
    }

    std::lock_guard<std::mutex> lock(io_mutex_);
    if (!ready_) {
      return;
    }

    try {
      if (pos != rgi_gripper_cpp::IGNORE_POS) {
        apply_pos(pos);
      }
      last_cmd_ = cmd;
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "command failed -> close & reconnect: %s", e.what());
      ready_ = false;
      mb_.disconnect();
    }
  }

  void state_tick()
  {
    {
      std::unique_lock<std::mutex> lock(io_mutex_);
      if (ready_) {
        try {
          const int start = rgi_gripper_cpp::FB_INIT_STATUS;
          const int count =
            rgi_gripper_cpp::FB_POS - rgi_gripper_cpp::FB_INIT_STATUS + 1;
          auto values = mb_.read_u16s(start, count);
          init_status_ = static_cast<int>(values[0]);
          if (init_status_ == 0) {
            mb_.write_u16(rgi_gripper_cpp::REG_INIT, 1);
            lock.unlock();
            std::this_thread::sleep_for(1s);
            return;
          }
          fb_grip_status_ = static_cast<int>(values[1]);
          fb_pos_ = static_cast<int>(values[2]);
          if (all_status_skip_ % 20 == 0) {
            try {
              const auto force = mb_.read_u16s(rgi_gripper_cpp::REG_FORCE, 1);
              const auto speed = mb_.read_u16s(rgi_gripper_cpp::REG_SPEED, 1);
              if (force.size() == 1) {
                fb_force_ = static_cast<int>(force[0]);
              }
              if (speed.size() == 1) {
                fb_speed_ = static_cast<int>(speed[0]);
              }
            } catch (const std::exception & e) {
              RCLCPP_DEBUG(
                get_logger(), "target force/speed read skipped: %s", e.what());
            }
          }
        } catch (const std::exception & e) {
          RCLCPP_WARN(get_logger(), "feedback read failed -> close & reconnect: %s", e.what());
          ready_ = false;
          mb_.disconnect();
        }
      }
    }

    all_status_skip_ += 1;

    const bool ready_snap = ready_;
    const int init_snap = init_status_;
    const int fb_pos_snap = fb_pos_;
    const int fb_grip_snap = fb_grip_status_;
    const int last_cmd_snap = last_cmd_;
    const int fb_force_snap = fb_force_;
    const int fb_speed_snap = fb_speed_;

    if (all_status_skip_ % 20 == 0) {
      rgi_gripper_interfaces::msg::State st;
      st.driver_node = "rgi_gripper_cpp";
      st.ready = ready_snap;
      st.busy = false;
      st.pos = fb_pos_snap;
      st.rot_deg = init_snap;
      st.alarm = 0;
      st.force = fb_force_snap;
      st.speed = fb_speed_snap;
      st.note = fmt::format(
        "grip={},pos={},force={},speed={}",
        fb_grip_snap, fb_pos_snap, fb_force_snap, fb_speed_snap);
      more_state_pub_->publish(st);
    }

    if (fb_err_ == 0) {
      sensor_msgs::msg::JointState js;
      js.header.stamp = now();
      js.position = {static_cast<double>(last_cmd_snap)};
      position_state_pub_->publish(js);
    }
  }

  rgi_gripper_cpp::ModbusSession mb_;
  std::mutex io_mutex_;

  bool ready_{false};
  int last_cmd_pos_{0};
  int last_cmd_{0};
  const int line_position_0_{0};
  const int line_position_1_{1000};
  int fb_pos_{0};
  int fb_err_{0};
  int fb_grip_status_{0};
  int init_status_{0};
  int all_status_skip_{0};
  int force_{50};
  int speed_{60};
  int fb_force_{0};
  int fb_speed_{0};

  rclcpp::Publisher<rgi_gripper_interfaces::msg::State>::SharedPtr more_state_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr position_state_pub_;
  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr reconnect_timer_;
  rclcpp::TimerBase::SharedPtr state_timer_;
};

int main(int argc, char * argv[])
{
  ros_spdlog_bridge::init_before_rclcpp("rgi_gripper_driver");

  rclcpp::InitOptions init_options;
  init_options.auto_initialize_logging(false);  // 交由 bridge 接管，禁止 rclcpp 自己初始化
  rclcpp::init(argc, argv, init_options);

  ros_spdlog_bridge::init_after_rclcpp();

  auto node = std::make_shared<RgiDriverNode>();
  ROS2_USE_CORE_DUMP(node);
  rclcpp::spin(node);
  spdlog::shutdown();
  rclcpp::shutdown();
  return 0;
}
