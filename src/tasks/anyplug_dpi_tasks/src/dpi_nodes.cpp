#include <chrono>
#include <cmath>
#include <sstream>
#include <type_traits>
#include <anyplug_interfaces/action/dpi_move_l.hpp>
#include <future>
#include <mutex>
#include <anyplug_interfaces/action/execute_dpi_stage.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>

using namespace std::chrono_literals;
using Stage = anyplug_interfaces::action::ExecuteDpiStage;
using Move = anyplug_interfaces::action::DpiMoveL;
using Clock = std::chrono::steady_clock;

template<class Action>
class DpiNode : public BT::StatefulActionNode {
  using Handle = rclcpp_action::ClientGoalHandle<Action>;
  static constexpr bool prepare = std::is_same_v<Action, Move>;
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
      return {BT::InputPort<std::string>("target_pose"), BT::InputPort<int>("speed"),
              BT::InputPort<int>("acceleration"), BT::InputPort<int>("user"),
              BT::InputPort<int>("tool")};
    }
    return {BT::InputPort<int>("stage"), BT::InputPort<bool>("live", false, "Hardware S1 or S2")};
  }

  BT::NodeStatus onStart() override {
    auto node = bb_->get<rclcpp::Node *>("ros_node");
    const auto tree = bb_->get<std::string>("tree_name");
    const int live_stage = tree == "DPI_S1_Live" ? 1 : tree == "DPI_S2_Live" ? 2 : 0;
    int stage = live_stage;
    bool simulation = false;
    if constexpr (prepare) {
      if (!live_stage) throw BT::RuntimeError("MoveL requires a live DPI tree");
      std::istringstream input(getInput<std::string>("target_pose").value());
      input.imbue(std::locale::classic());
      for (size_t i = 0; i < request_.target_pose.size(); ++i) {
        char separator;
        if ((i && (!(input >> separator) || separator != ';')) ||
            !(input >> request_.target_pose[i]) || !std::isfinite(request_.target_pose[i]))
          throw BT::RuntimeError("MoveL requires six finite values: X;Y;Z;Rx;Ry;Rz");
      }
      input >> std::ws;
      if (!input.eof()) throw BT::RuntimeError("Extra data in MoveL target_pose");
      request_.speed = getInput<int>("speed").value();
      request_.acceleration = getInput<int>("acceleration").value();
      request_.user = getInput<int>("user").value();
      request_.tool = getInput<int>("tool").value();
      if (request_.speed < 1 || request_.speed > 20 || request_.acceleration < 1 ||
          request_.acceleration > 100 || request_.user != 0 || request_.tool != 0)
        throw BT::RuntimeError("MoveL requires speed 1..20, acceleration 1..100, user/tool 0");
    } else {
      stage = getInput<int>("stage").value();
      simulation = !getInput<bool>("live").value();
      if (stage < 1 || stage > 3 || (simulation ? live_stage != 0 : live_stage != stage))
        throw BT::RuntimeError("Invalid DPI stage or execution mode");
      request_.simulation = simulation;
      request_.standalone = tree != "DPI_Main";
      request_.final_stage = request_.standalone || stage == 3;
    }
    request_.stage = stage;
    request_.session_id = bb_->get<std::string>("session_id");
    prefix_ = std::string(simulation ? "[SIM] " : "[LIVE] ") + "DPI-S" + std::to_string(stage) + " ";
    if (prepare) prefix_ += "start pose / ";
    bb_->set("step_index", prepare ? 0 : stage);
    bb_->set("step_message", prefix_ + "connecting");
    auto path = std::string(simulation ? "/dpi/" : "/dpi/live/");
    client_ = rclcpp_action::create_client<Action>(node, path + (prepare ? "move_l" : "execute_stage"));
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
  factory.registerNodeType<DpiNode<Move>>("MoveL");
}
