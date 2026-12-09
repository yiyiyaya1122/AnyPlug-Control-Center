/**
 * @brief RGI 夹爪旋转驱动（夹取 + 旋转）。
 */
#include <chrono>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <fmt/format.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>

#include <plug_interface/srv/self_test.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <rgi_gripper_interfaces/msg/state.hpp>

#include "common_utils_cpp/coredump.hpp"
#include "common_utils_cpp/ros_spdlog_bridge.hpp"
#include "rgi_gripper_cpp/angle_codec.hpp"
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

const char * init_state_text(int status)
{
  switch (status) {
    case rgi_gripper_cpp::INIT_NOT: return "not initialized";
    case rgi_gripper_cpp::INIT_FINISHED: return "finished";
    case rgi_gripper_cpp::INIT_DOING: return "in progress";
    default: return "unknown";
  }
}

std::string describe_init(int grip_init, int rot_init)
{
  return fmt::format(
    "grip-axis init={}({}), rotation-axis init={}({})",
    init_state_text(grip_init), grip_init,
    init_state_text(rot_init), rot_init);
}

const char * init_source_text(const char * source)
{
  if (source == nullptr) {
    return "unknown";
  }
  if (std::strcmp(source, "auto") == 0) {
    return "power-on auto";
  }
  if (std::strcmp(source, "manual") == 0) {
    return "UI manual";
  }
  if (std::strcmp(source, "clear_alarm") == 0) {
    return "after clear-alarm";
  }
  return source;
}

const char * grip_move_text(int status)
{
  switch (status) {
    case 0: return "moving";
    case 1: return "arrived";
    case 2: return "object caught";
    case 3: return "object dropped";
    default: return "unknown";
  }
}

const char * rot_move_text(int status)
{
  switch (status) {
    case 0: return "rotating";
    case 1: return "arrived";
    case 2: return "blocked";
    case 3: return "was blocked";
    default: return "unknown";
  }
}

static plug::CoreDump coredump_(nullptr);

}  // namespace

class RgiRotDriverNode : public rclcpp::Node
{
public:
  RgiRotDriverNode()
  : rclcpp::Node("rgi_gripper_rot_driver")
  {
    declare_parameter("port", "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_BG004OJA-if00-port0");
    declare_parameter("baudrate", 115200);
    declare_parameter("device_id", 1);
    declare_parameter("timeout", 0.5);
    declare_parameter("cmd_retry_count", 1);
    declare_parameter("cmd_retry_delay_ms", 50);
    declare_parameter("force", 50);
    declare_parameter("speed", 60);
    declare_parameter("rot_force", 50);
    declare_parameter("rot_speed", 5);
    declare_parameter("state_pub_hz", 10.0);
    declare_parameter("reconnect_period_s", 1.0);
    declare_parameter("cmd_topic", "/vla/gripper_cmd_raw");
    declare_parameter("state_topic", "/vla/gripper_state_raw");

    force_ = static_cast<int>(get_parameter("force").as_int());
    speed_ = static_cast<int>(get_parameter("speed").as_int());
    rot_force_ = static_cast<int>(get_parameter("rot_force").as_int());
    rot_speed_ = static_cast<int>(get_parameter("rot_speed").as_int());

    const std::string state_topic = get_parameter("state_topic").as_string();
    const std::string cmd_topic = get_parameter("cmd_topic").as_string();

    more_state_pub_ = create_publisher<rgi_gripper_interfaces::msg::State>(
      private_topic(state_topic + "_all"), 1);
    position_state_pub_ = create_publisher<sensor_msgs::msg::JointState>(
      private_topic(state_topic), 1);

    sub_ = create_subscription<std_msgs::msg::Int32MultiArray>(
      private_topic(cmd_topic), 1,
      std::bind(&RgiRotDriverNode::on_cmd, this, std::placeholders::_1));

    self_test_srv_ = create_service<plug_interface::srv::SelfTest>(
      "~/self_test",
      std::bind(
        &RgiRotDriverNode::handle_self_test, this, std::placeholders::_1,
        std::placeholders::_2));

    manual_init_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/manual_init",
      std::bind(
        &RgiRotDriverNode::handle_manual_init, this, std::placeholders::_1,
        std::placeholders::_2));

    clear_alarm_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/clear_alarm",
      std::bind(
        &RgiRotDriverNode::handle_clear_alarm, this, std::placeholders::_1,
        std::placeholders::_2));

    reconnect_timer_ = create_wall_timer(
      std::chrono::duration<double>(get_parameter("reconnect_period_s").as_double()),
      std::bind(&RgiRotDriverNode::reconnect_tick, this));

    const double hz = std::max(get_parameter("state_pub_hz").as_double(), 1e-3);
    state_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / hz),
      std::bind(&RgiRotDriverNode::state_tick, this));
  }

private:
  void reconnect_tick()
  {
    if (ready_) {
      return;
    }
    std::lock_guard<std::recursive_mutex> lock(io_mutex_);
    try {
      const std::string port = get_parameter("port").as_string();
      const int baud = static_cast<int>(get_parameter("baudrate").as_int());
      const int dev_id = static_cast<int>(get_parameter("device_id").as_int());
      const double timeout = get_parameter("timeout").as_double();

      if (mb_.connect(port, baud, dev_id, timeout)) {
        ready_ = true;
        RCLCPP_INFO(
          get_logger(), "Serial READY (%s@%d)", port.c_str(), baud);
        replay_pending_cmd_locked();
      } else {
        ready_ = false;
        RCLCPP_WARN(get_logger(), "Serial NOT ready (connect failed)");
        mb_.disconnect();
        init_cmd_sent_ = false;
      }
    } catch (const std::exception & e) {
      ready_ = false;
      RCLCPP_WARN(get_logger(), "Serial NOT ready: %s", e.what());
      mb_.disconnect();
      init_cmd_sent_ = false;
    }
  }

  void apply_pos(int pos)
  {
    mb_.write_mul(
      rgi_gripper_cpp::REG_POS,
      {static_cast<uint16_t>(pos), static_cast<uint16_t>(speed_)});
  }

  void apply_abs_rot(int rot_deg)
  {
    const auto enc = rgi_gripper_cpp::encode_abs_deg(rot_deg);
    mb_.write_mul(
      rgi_gripper_cpp::REG_ROT_ABS_L,
      {enc.first, enc.second,
        static_cast<uint16_t>(rot_speed_),
        static_cast<uint16_t>(rot_force_)});
  }

  void stop_rotation()
  {
    mb_.write_u16(rgi_gripper_cpp::REG_ROT_STOP, 1);
  }

  bool init_finished() const
  {
    return init_status_ == rgi_gripper_cpp::INIT_FINISHED &&
           fb_rot_init_status_ != rgi_gripper_cpp::INIT_DOING;
  }

  bool init_in_progress() const
  {
    return init_status_ == rgi_gripper_cpp::INIT_DOING ||
           fb_rot_init_status_ == rgi_gripper_cpp::INIT_DOING;
  }

  void send_init_cmd(const char * source)
  {
    RCLCPP_INFO(
      get_logger(),
      "start init: send 0xA5 + force=%d%%, source=%s, current %s",
      force_,
      init_source_text(source),
      describe_init(init_status_, fb_rot_init_status_).c_str());
    mb_.write_mul(
      rgi_gripper_cpp::REG_INIT,
      {static_cast<uint16_t>(0xA5), static_cast<uint16_t>(force_)}); 
    init_cmd_sent_ = true;
    motion_params_applied_ = false;
    init_sent_at_ = std::chrono::steady_clock::now();
  }

  void apply_motion_params()
  {
    RCLCPP_INFO(
      get_logger(),
      "init finished: %s; write targets grip_force=%d%% grip_speed=%d%% rot_torque=%d%% rot_speed=%d%%",
      describe_init(init_status_, fb_rot_init_status_).c_str(),
      force_, speed_, rot_force_, rot_speed_);
    mb_.write_u16(rgi_gripper_cpp::REG_FORCE, static_cast<uint16_t>(force_));
    mb_.write_u16(rgi_gripper_cpp::REG_SPEED, static_cast<uint16_t>(speed_));
    mb_.write_mul(
      rgi_gripper_cpp::REG_ROT_SPEED,
      {static_cast<uint16_t>(rot_speed_), static_cast<uint16_t>(rot_force_)}); 
    fb_force_ = force_;
    fb_speed_ = speed_;
    fb_rot_force_ = rot_force_;
    fb_rot_speed_ = rot_speed_;
    motion_params_applied_ = true;
    next_target_read_at_ = std::chrono::steady_clock::now() + 1s;
  }

  bool read_feedback_locked()
  {
    const int start = rgi_gripper_cpp::FB_INIT_STATUS;
    const int count = rgi_gripper_cpp::FB_ROT_STATUS - rgi_gripper_cpp::FB_INIT_STATUS + 1;
    std::vector<uint16_t> values;
    try {
      values = mb_.read_u16s(start, count);
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "state feedback read failed, retry 1/1: %s", e.what());
      values = mb_.read_u16s(start, count);
    }
    if (static_cast<int>(values.size()) != count) {
      RCLCPP_WARN(get_logger(), " read data length error :%zu", values.size());
      return false;
    }

    init_status_ = static_cast<int>(values[0]);
    fb_grip_status_ = static_cast<int>(values[1]);
    fb_pos_ = static_cast<int>(values[2]);
    fb_err_ = static_cast<int>(values[5]);
    fb_stable_status_ = static_cast<int>(values[6]);
    fb_rot_ = rgi_gripper_cpp::decode_abs_deg(values[8], values[9]);
    fb_rot_init_status_ = static_cast<int>(values[10]);
    fb_rot_status_ = static_cast<int>(values[11]);

    maybe_read_target_params_locked();
    return true;
  }

  void maybe_read_target_params_locked()
  {
    if (!init_finished() || init_in_progress()) {
      return;
    }
    const auto now_tp = std::chrono::steady_clock::now();
    if (now_tp < next_target_read_at_) {
      return;
    }
    try {
      const auto force = mb_.read_u16s(rgi_gripper_cpp::REG_FORCE, 1);
      const auto speed = mb_.read_u16s(rgi_gripper_cpp::REG_SPEED, 1);
      const auto rot = mb_.read_u16s(rgi_gripper_cpp::REG_ROT_SPEED, 2);
      if (force.size() != 1 || speed.size() != 1 || rot.size() != 2) {
        next_target_read_at_ = now_tp + 5s;
        return;
      }
      fb_force_ = static_cast<int>(force[0]);
      fb_speed_ = static_cast<int>(speed[0]);
      fb_rot_speed_ = static_cast<int>(rot[0]);
      fb_rot_force_ = static_cast<int>(rot[1]);
      next_target_read_at_ = now_tp + 1s;
    } catch (const std::exception & e) {
      next_target_read_at_ = now_tp + 5s;
      RCLCPP_DEBUG(
        get_logger(),
        "target force/speed read skipped, retry in 5s: %s", e.what());
    }
  }

  void maybe_auto_init_locked()
  {
    if (init_finished()) {
      init_cmd_sent_ = false;
      if (!motion_params_applied_) {
        apply_motion_params();
      }
      return;
    }

    if (init_in_progress()) {
      return;
    }

    if (init_status_ != rgi_gripper_cpp::INIT_NOT) {
      return;
    }

    const auto now_tp = std::chrono::steady_clock::now();
    if (init_cmd_sent_) {
      if (now_tp - init_sent_at_ < 20s) {
        return;
      }
      RCLCPP_WARN(
        get_logger(),
        "init still not started after 20s: %s, retry 0xA5",
        describe_init(init_status_, fb_rot_init_status_).c_str());
    }

    send_init_cmd("auto");
  }

  bool run_init_wait_and_apply(const char * source, std::string & message)
  {
    {
      std::lock_guard<std::recursive_mutex> lock(io_mutex_);
      if (!ready_) {
        message = "device not connected";
        return false;
      }
      try {
        const bool already =
          init_in_progress() || (init_cmd_sent_ && !init_finished());
        if (already) {
          RCLCPP_INFO(
            get_logger(),
            "init already in progress: %s, source=%s, wait without resend",
            describe_init(init_status_, fb_rot_init_status_).c_str(),
            init_source_text(source));
        } else {
          send_init_cmd(source);
        }
      } catch (const std::exception & e) {
        ready_ = false;
        mb_.disconnect();
        init_cmd_sent_ = false;
        message = fmt::format("init failed: {}", e.what());
        return false;
      }
    }

    const bool finished = wait_until_init_finished(30s);
    {
      std::lock_guard<std::recursive_mutex> lock(io_mutex_);
      if (!ready_) {
        message = "device disconnected during init";
        return false;
      }
      if (!finished) {
        message = fmt::format(
          "init timeout ({})", describe_init(init_status_, fb_rot_init_status_));
        return false;
      }
      try {
        apply_motion_params();
      } catch (const std::exception & e) {
        ready_ = false;
        mb_.disconnect();
        init_cmd_sent_ = false;
        message = fmt::format("init done but apply force/speed failed: {}", e.what());
        return false;
      }
    }
    message = "init finished, force/speed applied";
    return true;
  }

  bool wait_until_init_finished(std::chrono::milliseconds timeout)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      {
        std::lock_guard<std::recursive_mutex> lock(io_mutex_);
        if (!ready_) {
          return false;
        }
        try {
          if (read_feedback_locked() && init_finished()) {
            return true;
          }
        } catch (const std::exception & e) {
          RCLCPP_WARN(
            get_logger(), "init wait read failed (gripper may be busy): %s", e.what());
        }
      }
      publish_tool_state(true);
      std::this_thread::sleep_for(100ms);
    }
    return false;
  }

  void pulse_clear_alarm()
  {
    mb_.write_u16(rgi_gripper_cpp::REG_CLEAR_ALARM, 0);
    std::this_thread::sleep_for(20ms);
    mb_.write_u16(rgi_gripper_cpp::REG_CLEAR_ALARM, 1);
  }

  void publish_tool_state(bool force_more = false)
  {
    if (force_more || all_status_skip_++ % 20 == 0) {
      std::unique_ptr<rgi_gripper_interfaces::msg::State> state_msg = std::make_unique<rgi_gripper_interfaces::msg::State>();
      state_msg->driver_node = "rgi_gripper_cpp";
      state_msg->ready = ready_;
      state_msg->busy = init_in_progress() || (init_cmd_sent_ && !init_finished());
      state_msg->pos = fb_pos_;
      state_msg->rot_deg = fb_rot_;
      state_msg->alarm = fb_err_;
      state_msg->force = fb_force_;
      state_msg->speed = fb_speed_;
      state_msg->rot_force = fb_rot_force_;
      state_msg->rot_speed = fb_rot_speed_;
      state_msg->note = fmt::format(
        "{}, grip motion={}({}), rotation motion={}({}), target_force={}%, target_speed={}%, rot_torque={}%, rot_speed={}%",
        describe_init(init_status_, fb_rot_init_status_),
        grip_move_text(fb_grip_status_), fb_grip_status_,
        rot_move_text(fb_rot_status_), fb_rot_status_,
        fb_force_, fb_speed_, fb_rot_force_, fb_rot_speed_);
      more_state_pub_->publish(std::move(state_msg));
    }

    if (fb_err_ == 0 && init_finished()) {
      std::unique_ptr<sensor_msgs::msg::JointState> position_msg = std::make_unique<sensor_msgs::msg::JointState>();
      position_msg->header.stamp = now();
      if (rot_move_) {
        position_msg->position = {static_cast<double>(fb_pos_), static_cast<double>(fb_rot_)};
        rot_position_latest_ = static_cast<double>(fb_rot_);
      } else {
        position_msg->position = {static_cast<double>(fb_pos_), rot_position_latest_};
      }
      position_state_pub_->publish(std::move(position_msg));
    } else if (fb_err_ != 0) {
      RCLCPP_WARN_THROTTLE(this->get_logger(),
                           *this->get_clock(),
                           1000,
                           "fb_err_=%d, tool stable status (0x0206)=%d", fb_err_, fb_stable_status_);
    }
  }

  template<typename Func>
  void run_cmd_with_retry(const char * action, Func && func)
  {
    const int retry_count =
      std::max(static_cast<int>(get_parameter("cmd_retry_count").as_int()), 0);
    const auto retry_delay = std::chrono::milliseconds(
      std::max(static_cast<int>(get_parameter("cmd_retry_delay_ms").as_int()), 0));

    for (int attempt = 0; attempt <= retry_count; ++attempt) {
      try {
        func();
        return;
      } catch (const std::exception & e) {
        if (attempt >= retry_count) {
          throw;
        }
        RCLCPP_WARN(
          get_logger(), "%s failed, retry %d/%d: %s", action, attempt + 1,
          retry_count, e.what());
        if (retry_delay.count() > 0) {
          std::this_thread::sleep_for(retry_delay);
        }
      }
    }
  }

  void apply_cmd_parts(int pos, int rot)
  {
    if (pos != rgi_gripper_cpp::IGNORE_POS) {
      run_cmd_with_retry("apply_pos", [this, pos]() { apply_pos(pos); });
    }

    if (rot == rgi_gripper_cpp::IGNORE_ROT)
      return;
    if (pos != rgi_gripper_cpp::IGNORE_POS)
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    
    if (rot == rgi_gripper_cpp::STOP_ROT) {
      run_cmd_with_retry("stop_rotation", [this]() { stop_rotation(); });
      rot_move_ = false;
    } else {
      run_cmd_with_retry("apply_abs_rot", [this, rot]() { apply_abs_rot(rot); });
      rot_move_ = true;
    }
  }

  void replay_pending_cmd_locked()
  {
    if (!has_pending_cmd_) {
      return;
    }

    const int pos = pending_pos_;
    const int rot = pending_rot_;
    has_pending_cmd_ = false;

    RCLCPP_INFO(
      get_logger(), "replay pending cmd: line_pos=%d, rot_target=%d deg", pos, rot);

    try {
      apply_cmd_parts(pos, rot);
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "replay pending cmd failed -> close & reconnect: %s", e.what());
      ready_ = false;
      mb_.disconnect();
      init_cmd_sent_ = false;
    }
  }

  void state_tick()
  {
    if (ready_) {
      std::lock_guard<std::recursive_mutex> lock(io_mutex_);
      try {
        if (read_feedback_locked()) {
          maybe_auto_init_locked();
        }
      } catch (const std::exception & e) {
        if (init_cmd_sent_ || init_in_progress()) {
          RCLCPP_WARN(
            get_logger(),
            "state feedback timeout during init, keep waiting: %s", e.what());
        } else {
          RCLCPP_WARN(get_logger(), " state feedback read failed -> close & reconnect: %s", e.what());
          ready_ = false;
          mb_.disconnect();
          init_cmd_sent_ = false;
        }
      }
    }

    publish_tool_state();
  }

  void on_cmd(const std_msgs::msg::Int32MultiArray::SharedPtr msg)
  {
    if (msg->data.size() < 2) {
      return;
    }

    const int pos = static_cast<int>(msg->data[0]);
    const int rot = static_cast<int>(msg->data[1]);
    const char * line_action =
      (pos == rgi_gripper_cpp::IGNORE_POS) ? "skip" : "move";
    const char * rot_action =
      (rot == rgi_gripper_cpp::STOP_ROT) ? "stop" : "rotate";

    RCLCPP_INFO(
      get_logger(), "cmd line_pos=%d [%s], rot_target=%d deg [%s]",
      pos, line_action, rot, rot_action);

    if (!init_finished()) {
      RCLCPP_WARN(
        get_logger(),
        "cmd rejected: init not finished (%s), grip_pos=%d, rot_target=%d deg",
        describe_init(init_status_, fb_rot_init_status_).c_str(), pos, rot);
      return;
    }

    std::lock_guard<std::recursive_mutex> lock(io_mutex_);
    if (!ready_) {
      pending_pos_ = pos;
      pending_rot_ = rot;
      has_pending_cmd_ = true;
      RCLCPP_WARN(
        get_logger(),
        "cmd deferred (not ready): line_pos=%d, rot_target=%d deg",
        pos, rot);
      return;
    }

    try {
      apply_cmd_parts(pos, rot);
    } catch (const std::exception & e) {
      pending_pos_ = pos;
      pending_rot_ = rot;
      has_pending_cmd_ = true;
      RCLCPP_WARN(get_logger(), "command failed -> close & reconnect, cmd deferred: %s", e.what());
      ready_ = false;
      mb_.disconnect();
      init_cmd_sent_ = false;
    }
  }

  void handle_self_test(
    const std::shared_ptr<plug_interface::srv::SelfTest::Request> request,
    std::shared_ptr<plug_interface::srv::SelfTest::Response> response)
  {
    (void)request;
    std::lock_guard<std::recursive_mutex> lock(io_mutex_);
    if (!ready_) {
      response->success = false;
      response->message = "device not connected";
      return;
    }
    if (!init_finished()) {
      response->success = false;
      response->message = fmt::format(
        "device init not finished ({})", describe_init(init_status_, fb_rot_init_status_));
      return;
    }
    if (fb_err_ != 0) {
      response->success = false;
      response->message = fmt::format("device error code: {}", fb_err_);
      return;
    }
    response->success = true;
    response->message = "ok";
  }

  void handle_manual_init(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    (void)request;
    std::string message;
    const bool ok = run_init_wait_and_apply("manual", message);
    response->success = ok;
    response->message = message;
  }

  void handle_clear_alarm(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    (void)request;
    int prev_alarm = 0;
    {
      std::lock_guard<std::recursive_mutex> lock(io_mutex_);
      if (!ready_) {
        response->success = false;
        response->message = "device not connected";
        return;
      }
      prev_alarm = fb_err_;
      try {
        RCLCPP_INFO(
          get_logger(),
          "clear_alarm: prev_alarm=%d, pulse REG_CLEAR_ALARM 0->1", prev_alarm);
        pulse_clear_alarm();
        try {
          read_feedback_locked();
        } catch (const std::exception & e) {
          RCLCPP_WARN(
            get_logger(), "clear_alarm: read after pulse failed: %s", e.what());
        }
        RCLCPP_INFO(
          get_logger(),
          "clear_alarm after pulse: error_code=%d, %s",
          fb_err_, describe_init(init_status_, fb_rot_init_status_).c_str());
      } catch (const std::exception & e) {
        ready_ = false;
        mb_.disconnect();
        init_cmd_sent_ = false;
        response->success = false;
        response->message = fmt::format("clear alarm pulse failed: {}", e.what());
        return;
      }

      if (fb_err_ == 0 && init_finished()) {
        try {
          apply_motion_params();
        } catch (const std::exception & e) {
          ready_ = false;
          mb_.disconnect();
          init_cmd_sent_ = false;
          response->success = false;
          response->message = fmt::format(
            "alarm cleared but apply force/speed failed: {}", e.what());
          return;
        }
        response->success = true;
        response->message = prev_alarm == 0
          ? "no active alarm, force/speed reapplied"
          : fmt::format("alarm cleared (was {}), force/speed reapplied", prev_alarm);
        return;
      }
    }

    std::string message;
    const bool init_ok = run_init_wait_and_apply("clear_alarm", message);
    int alarm_after = prev_alarm;
    {
      std::lock_guard<std::recursive_mutex> lock(io_mutex_);
      if (ready_) {
        try {
          read_feedback_locked();
        } catch (const std::exception & e) {
          RCLCPP_WARN(
            get_logger(), "clear_alarm: read after init failed: %s", e.what());
        }
        alarm_after = fb_err_;
      }
    }

    if (!init_ok) {
      response->success = false;
      response->message = fmt::format(
        "{}; alarm={} (was {}). If alarm remains, power off gripper 24V for 5-10s then power on",
        message, alarm_after, prev_alarm);
      return;
    }
    if (alarm_after != 0) {
      response->success = false;
      response->message = fmt::format(
        "init finished but alarm still {} (was {}). Software cannot clear it; power off gripper 24V for 5-10s then power on",
        alarm_after, prev_alarm);
      return;
    }
    response->success = true;
    response->message = fmt::format(
      "alarm recovered (was {}), {}", prev_alarm, message);
  }

  rgi_gripper_cpp::ModbusSession mb_;
  std::recursive_mutex io_mutex_;

  bool ready_{false};
  int fb_pos_{0};
  int fb_rot_{0};
  int fb_err_{0};
  int fb_force_{0};
  int fb_speed_{0};
  int fb_rot_force_{0};
  int fb_rot_speed_{0};
  int fb_grip_status_{0};
  int fb_rot_status_{0};
  int fb_rot_init_status_{0};
  int fb_stable_status_{0};
  int init_status_{0};
  bool init_cmd_sent_{false};
  bool motion_params_applied_{false};
  std::chrono::steady_clock::time_point init_sent_at_{};
  std::chrono::steady_clock::time_point next_target_read_at_{};
  bool rot_move_{true};
  double rot_position_latest_{0.0};
  bool has_pending_cmd_{false};
  int pending_pos_{rgi_gripper_cpp::IGNORE_POS};
  int pending_rot_{rgi_gripper_cpp::STOP_ROT};
  int force_{50};
  int speed_{60};
  int rot_force_{50};
  int rot_speed_{5};
  int all_status_skip_{10};

  rclcpp::Publisher<rgi_gripper_interfaces::msg::State>::SharedPtr more_state_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr position_state_pub_;
  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr sub_;
  rclcpp::Service<plug_interface::srv::SelfTest>::SharedPtr self_test_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr manual_init_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_alarm_srv_;
  rclcpp::TimerBase::SharedPtr reconnect_timer_;
  rclcpp::TimerBase::SharedPtr state_timer_;
};

int main(int argc, char * argv[])
{
  ros_spdlog_bridge::init_before_rclcpp("rgi_gripper_rot_driver");

  rclcpp::InitOptions init_options;
  init_options.auto_initialize_logging(false);  // 交由 bridge 接管，禁止 rclcpp 自己初始化
  rclcpp::init(argc, argv, init_options);

  ros_spdlog_bridge::init_after_rclcpp();

  auto node = std::make_shared<RgiRotDriverNode>();
  coredump_.SetLogfunc([node](const std::string &msg) { RCLCPP_ERROR(node->get_logger(), "%s", msg.c_str()); });

  rclcpp::spin(node);
  coredump_.SetLogfunc(nullptr);
  spdlog::shutdown();
  rclcpp::shutdown();
  return 0;
}