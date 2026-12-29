#include <array>
#include <chrono>
#include <cmath>
#include <locale>
#include <sstream>
#include <string>
#include <type_traits>
#include <anyplug_interfaces/action/dpi_start_move.hpp>
#include <future>
#include <anyplug_interfaces/action/execute_dpi_step.hpp>
#include <mutex>
#include <anyplug_interfaces/action/execute_dpi_stage.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>

using namespace std::chrono_literals;
using Step = anyplug_interfaces::action::ExecuteDpiStep;
using Stage = anyplug_interfaces::action::ExecuteDpiStage;
using Move = anyplug_interfaces::action::DpiStartMove;
using Clock = std::chrono::steady_clock;

std::string port_text(BT::TreeNode &node, const char *name) {
  const auto value = node.getInput<std::string>(name);
  return value ? value.value() : std::string();
}

std::string trim_copy(std::string text) {
  const auto first = text.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) return {};
  const auto last = text.find_last_not_of(" \t\r\n");
  return text.substr(first, last - first + 1);
}

double parse_double_port(BT::TreeNode &node, const char *name, double fallback) {
  const auto text = trim_copy(port_text(node, name));
  if (text.empty()) return fallback;
  std::istringstream input(text);
  input.imbue(std::locale::classic());
  double value = 0.;
  if (!(input >> value) || !std::isfinite(value))
    throw BT::RuntimeError(std::string(name) + " must be a finite number");
  input >> std::ws;
  if (!input.eof()) throw BT::RuntimeError(std::string(name) + " must be a finite number");
  return value;
}

int parse_int_port(BT::TreeNode &node, const char *name, int fallback, bool required) {
  const auto text = trim_copy(port_text(node, name));
  if (text.empty()) {
    if (required) throw BT::RuntimeError(std::string(name) + " is required");
    return fallback;
  }
  std::istringstream input(text);
  input.imbue(std::locale::classic());
  int value = 0;
  if (!(input >> value)) throw BT::RuntimeError(std::string(name) + " must be an integer");
  input >> std::ws;
  if (!input.eof()) throw BT::RuntimeError(std::string(name) + " must be an integer");
  return value;
}

std::array<double, 6> parse_six_values(const std::string &text) {
  std::string normalized = text;
  for (char &ch : normalized) {
    if (ch == ',' || ch == ';' || ch == '\t') ch = ' ';
  }
  std::istringstream input(normalized);
  input.imbue(std::locale::classic());
  std::array<double, 6> values{};
  for (auto &value : values) {
    if (!(input >> value) || !std::isfinite(value))
      throw BT::RuntimeError("Start move requires six finite values, comma or semicolon separated");
  }
  input >> std::ws;
  if (!input.eof()) throw BT::RuntimeError("Extra data in start target");
  return values;
}

template<class Action>
class DpiNode : public BT::StatefulActionNode {
  using Handle = rclcpp_action::ClientGoalHandle<Action>;
  static constexpr bool prepare = std::is_same_v<Action, Move>;
  static constexpr bool primitive = std::is_same_v<Action, Step>;
  struct Progress {
    std::mutex mutex;
    std::string text = "connecting";
    Clock::time_point last = Clock::now();
  };
  BT::Blackboard *bb_;
  typename Action::Goal request_;
  typename rclcpp_action::Client<Action>::SharedPtr client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr heartbeat_;
  std::shared_future<typename Handle::SharedPtr> pending_;
  std::shared_future<typename Handle::WrappedResult> result_;
  typename Handle::SharedPtr goal_;
  std::shared_ptr<Progress> progress_;
  Clock::time_point deadline_;
  std::string prefix_;

public:
  DpiNode(const std::string &name, const BT::NodeConfig &config)
    : StatefulActionNode(name, config), bb_(config.blackboard->rootBlackboard()) {}

  static BT::PortsList providedPorts() {
    if constexpr (prepare) {
      // String ports so Groot can leave unused fields empty and UI copies can use commas.
      return {BT::InputPort<std::string>("target_pose", "", "mm and degrees, UI comma copy"),
              BT::InputPort<std::string>("target_joint", "", "J1..J6 in degrees, UI comma copy"),
              BT::InputPort<std::string>("speed", "10", "Linear speed"),
              BT::InputPort<std::string>("acceleration", "5", "Linear acceleration"),
              BT::InputPort<std::string>("velocity_percent", "", "Joint speed percentage"),
              BT::InputPort<std::string>("acceleration_percent", "", "Joint acceleration percentage"),
              BT::InputPort<std::string>("user", "0", "User frame"),
              BT::InputPort<std::string>("tool", "0", "Tool frame"),
              BT::InputPort<std::string>("max_distance_mm", "0", "Maximum pose displacement"),
              BT::InputPort<std::string>("max_rotation_deg", "0", "Maximum rotation"),
              BT::InputPort<std::string>("max_joint_delta_deg", "0", "Maximum change on each joint")};
    }
    if constexpr (primitive) {
      return {BT::InputPort<std::string>("y_reference", "", "flange, tip, initial"),
              BT::InputPort<double>("y_offset_mm", 0., "Signed base Y offset"),
              BT::InputPort<double>("duration_s", 0., "Follow time"),
              BT::InputPort<double>("speed_mm_s", 0., "Speed limit"),
              BT::InputPort<double>("gap_mm", 0., "Standoff"),
              BT::InputPort<double>("depth_mm", 0., "Shallow depth"),
              BT::InputPort<double>("tolerance_mm", 0., "Lateral tolerance")};
    }
    return {BT::InputPort<int>("stage")};
  }

  BT::NodeStatus onStart() override {
    auto node = bb_->get<rclcpp::Node *>("ros_node");
    const auto tree = bb_->get<std::string>("tree_name");
    const int live_stage = tree == "DPI_S1_Live" ? 1 : tree == "DPI_S2_Live" ? 2 : tree == "DPI_S3_Live" ? 3 : 0;
    int stage = live_stage;
    bool simulation = false;
    if constexpr (prepare) {
      if (!live_stage) throw BT::RuntimeError("Start move requires a live DPI tree");
      const bool linear = registrationName() == "MoveL";
      const auto pose = trim_copy(getInput<std::string>("target_pose").value());
      const auto joints = trim_copy(getInput<std::string>("target_joint").value());
      if (pose.empty() == joints.empty() || (linear && !joints.empty()))
        throw BT::RuntimeError("Provide exactly one target. MoveL only accepts target_pose");
      request_.motion = linear ? "move_l" : joints.empty() ? "move_j_pose" : "move_j_joint";
      const auto target = parse_six_values(joints.empty() ? pose : joints);
      for (size_t i = 0; i < request_.target.size(); ++i) request_.target[i] = target[i];
      request_.speed = parse_int_port(*this, linear ? "speed" : "velocity_percent", linear ? 10 : 0, !linear);
      request_.acceleration = parse_int_port(*this, linear ? "acceleration" : "acceleration_percent",
                                             linear ? 5 : 0, !linear);
      request_.user = parse_int_port(*this, "user", 0, false);
      request_.tool = parse_int_port(*this, "tool", 0, false);
      request_.max_distance_mm = parse_double_port(*this, "max_distance_mm", 0.);
      request_.max_rotation_deg = parse_double_port(*this, "max_rotation_deg", 0.);
      request_.max_joint_delta_deg = parse_double_port(*this, "max_joint_delta_deg", 0.);
    } else if constexpr (primitive) {
      if (!live_stage) throw BT::RuntimeError("Live step outside an approved hardware tree");
      request_.operation = registrationName();
      request_.y_reference = getInput<std::string>("y_reference").value();
      request_.y_offset_mm = getInput<double>("y_offset_mm").value();
      request_.duration_s = getInput<double>("duration_s").value();
      request_.speed_mm_s = getInput<double>("speed_mm_s").value();
      request_.gap_mm = getInput<double>("gap_mm").value();
      request_.depth_mm = getInput<double>("depth_mm").value();
      request_.tolerance_mm = getInput<double>("tolerance_mm").value();
    } else {
      stage = getInput<int>("stage").value();
      simulation = true;
      if (stage < 1 || stage > 3 || live_stage != 0)
        throw BT::RuntimeError("Invalid DPI stage or execution mode");
      request_.simulation = simulation;
      request_.standalone = tree != "DPI_Main";
      request_.final_stage = request_.standalone || stage == 3;
    }
    request_.stage = stage;
    request_.session_id = bb_->get<std::string>("session_id");
    prefix_ = std::string(simulation ? "[SIM] " : "[LIVE] ") + "DPI-S" + std::to_string(stage) + " ";
    if constexpr (primitive) prefix_ += request_.operation + " / ";
    if constexpr (prepare) prefix_ += registrationName() + " / ";
    bb_->set("step_index", prepare ? 0 : stage);
    bb_->set("step_message", prefix_ + "connecting");
    auto path = std::string(simulation ? "/dpi/" : "/dpi/live/");
    client_ = rclcpp_action::create_client<Action>(node, path + (prepare ? "start_move" : primitive ? "execute_step" : "execute_stage"));
    heartbeat_ = node->create_publisher<std_msgs::msg::String>(path + "heartbeat", 1);
    progress_ = std::make_shared<Progress>();
    pending_ = {};
    result_ = {};
    goal_.reset();
    deadline_ = Clock::now() + 4s;
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus finish(bool ok, const std::string &detail) {
    bb_->set("step_message", prefix_ + detail);
    bb_->set("task_result", prefix_ + detail);
    return ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

  BT::NodeStatus onRunning() override {
    std_msgs::msg::String pulse;
    pulse.data = request_.session_id;
    heartbeat_->publish(pulse);
    if (Clock::now() > deadline_) {
      onHalted();
      return finish(false, "controller timeout / stop unconfirmed");
    }
    if (!pending_.valid()) {
      if (!client_->action_server_is_ready()) return BT::NodeStatus::RUNNING;
      typename rclcpp_action::Client<Action>::SendGoalOptions opts;
      opts.feedback_callback = [p = progress_](typename Handle::SharedPtr, const typename Action::Feedback::ConstSharedPtr f) {
        std::lock_guard<std::mutex> lock(p->mutex);
        p->last = Clock::now();
        p->text = f->status.state;
      };
      pending_ = client_->async_send_goal(request_, opts);
    }
    if (!goal_) {
      if (pending_.wait_for(0s) != std::future_status::ready) return BT::NodeStatus::RUNNING;
      goal_ = pending_.get();
      if (!goal_) return finish(false, "goal rejected (busy, wrong mode or stage)");
      result_ = client_->async_get_result(goal_);
      deadline_ = Clock::now() + 95s;
    }
    if (result_.wait_for(0s) == std::future_status::ready) {
      auto r = result_.get();
      return finish(r.code == rclcpp_action::ResultCode::SUCCEEDED && r.result && r.result->success,
                    r.result ? r.result->message : "lost result");
    }
    {
      std::lock_guard<std::mutex> lock(progress_->mutex);
      bb_->set("step_message", prefix_ + progress_->text);
      if (Clock::now() - progress_->last < 5s) return BT::NodeStatus::RUNNING;
    }
    onHalted();
    return finish(false, "feedback lost / stop unconfirmed");
  }

  void onHalted() override {
    if (!rclcpp::ok()) return;
    std::string detail = "canceled / stop unconfirmed";
    try {
      if (!goal_ && pending_.valid() && pending_.wait_for(300ms) == std::future_status::ready) {
        goal_ = pending_.get();
        if (goal_) result_ = client_->async_get_result(goal_);
      }
      if (goal_) {
        client_->async_cancel_goal(goal_);
        if (result_.valid() && result_.wait_for(2s) == std::future_status::ready) {
          auto r = result_.get();
          if (r.result) detail = r.result->message;
        }
      }
    } catch (const std::exception &e) {
      detail += std::string(" / ") + e.what();
    }
    bb_->set("task_result", prefix_ + detail);
  }
};

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<DpiNode<Stage>>("ExecuteDpiStage");
  for (const auto *id : {"StartDpiSession", "WaitSocketVisible", "DynamicFollow", "PBVSApproach", "AcquireNearLock",
                         "FineAlignment", "WaitSocketStationary", "ShallowInsertion", "FullInsertion", "EndDpiSession"})
    factory.registerNodeType<DpiNode<Step>>(id);
  factory.registerNodeType<DpiNode<Move>>("MoveL");
  factory.registerNodeType<DpiNode<Move>>("MoveJ");
}
