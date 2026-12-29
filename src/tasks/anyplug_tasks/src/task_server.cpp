#include <algorithm>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <anyplug_interfaces/action/do_task.hpp>
#include <anyplug_interfaces/msg/task_catalog.hpp>
#include <anyplug_interfaces/msg/task_status.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

using DoTask = anyplug_interfaces::action::DoTask;
using GoalHandle = rclcpp_action::ServerGoalHandle<DoTask>;

namespace {

std::string package_subdir(const std::string &spec) {
  const auto split = spec.find('/');
  if (split == std::string::npos || split == 0 || split + 1 >= spec.size())
    throw std::runtime_error("Expected package/subfolder, got: " + spec);
  return ament_index_cpp::get_package_share_directory(spec.substr(0, split)) + "/" + spec.substr(split + 1);
}

}  // namespace

class TaskServer : public rclcpp::Node {
public:
  TaskServer() : Node("task_server") {
    action_name_ = declare_parameter<std::string>("action_name", "task_action_server");
    default_tree_ = declare_parameter<std::string>("default_tree", "Main");
    tick_frequency_ = declare_parameter<double>("tick_frequency", 30.0);
    const auto plugins = declare_parameter<std::vector<std::string>>(
      "plugins", std::vector<std::string>{"anyplug_tasks/bt_plugins"});
    const auto trees = declare_parameter<std::vector<std::string>>(
      "behavior_trees", std::vector<std::string>{"anyplug_tasks/behavior_trees"});
    task_ids_ = declare_parameter<std::vector<std::string>>(
      "task_ids", std::vector<std::string>{default_tree_});

    load_plugins(plugins);
    load_trees(trees);
    const auto registered = factory_.registeredBehaviorTrees();
    for (const auto &id : task_ids_) {
      if (std::find(registered.begin(), registered.end(), id) == registered.end())
        throw std::invalid_argument("Task refers to an unregistered behavior tree: " + id);
    }
    if (!listed(default_tree_))
      throw std::invalid_argument("The default behavior tree must be in task_ids");

    catalog_pub_ = create_publisher<anyplug_interfaces::msg::TaskCatalog>(
      "/anyplug/task_catalog", rclcpp::QoS(1).transient_local());
    anyplug_interfaces::msg::TaskCatalog catalog;
    catalog.task_ids = task_ids_;
    catalog_pub_->publish(catalog);

    status_pub_ = create_publisher<anyplug_interfaces::msg::TaskStatus>(
      "task_status", rclcpp::QoS(1).transient_local());
    publish_status(0);

    action_server_ = rclcpp_action::create_server<DoTask>(
      this, action_name_,
      std::bind(&TaskServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&TaskServer::handle_cancel, this, std::placeholders::_1),
      std::bind(&TaskServer::handle_accepted, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "Behavior tree task server ready on /%s", action_name_.c_str());
    for (const auto &tree : factory_.registeredBehaviorTrees())
      RCLCPP_INFO(get_logger(), "Registered tree: %s", tree.c_str());
  }

  ~TaskServer() override {
    stopping_ = true;
    if (worker_.joinable()) worker_.join();
  }

private:
  void load_plugins(const std::vector<std::string> &plugins) {
    for (const auto &plugin : plugins) {
      const auto directory = package_subdir(plugin);
      if (!std::filesystem::is_directory(directory)) {
        RCLCPP_WARN(get_logger(), "Plugin directory missing: %s", directory.c_str());
        continue;
      }
      for (const auto &entry : std::filesystem::directory_iterator(directory)) {
        if (entry.path().extension() != ".so") continue;
        factory_.registerFromPlugin(entry.path().string());
        RCLCPP_INFO(get_logger(), "Loaded plugin: %s", entry.path().filename().c_str());
      }
    }
  }

  void load_trees(const std::vector<std::string> &trees) {
    for (const auto &tree_dir : trees) {
      const auto directory = package_subdir(tree_dir);
      if (!std::filesystem::is_directory(directory))
        throw std::runtime_error("Behavior tree directory missing: " + directory);
      for (const auto &entry : std::filesystem::directory_iterator(directory)) {
        if (entry.path().extension() != ".xml") continue;
        factory_.registerBehaviorTreeFromFile(entry.path().string());
        RCLCPP_INFO(get_logger(), "Loaded tree file: %s", entry.path().filename().c_str());
      }
    }
    if (factory_.registeredBehaviorTrees().empty())
      throw std::runtime_error("No behavior trees were loaded");
  }

  bool listed(const std::string &id) const {
    return std::find(task_ids_.begin(), task_ids_.end(), id) != task_ids_.end();
  }

  const std::string &task_id(const DoTask::Goal &goal) const {
    return goal.header.frame_id.empty() ? default_tree_ : goal.header.frame_id;
  }

  rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID &,
                                         std::shared_ptr<const DoTask::Goal> goal) {
    if (!listed(task_id(*goal))) {
      RCLCPP_WARN(get_logger(), "Rejecting unlisted task: %s", task_id(*goal).c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (busy_.exchange(true)) {
      RCLCPP_WARN(get_logger(), "Rejecting DoTask goal because another tree is running");
      return rclcpp_action::GoalResponse::REJECT;
    }
    publish_status(1, task_id(*goal));
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandle>) {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandle> goal_handle) {
    if (worker_.joinable()) worker_.join();
    worker_ = std::thread([this, goal_handle]() { execute(goal_handle); });
  }

  void execute(const std::shared_ptr<GoalHandle> goal_handle) {
    const auto started = std::chrono::steady_clock::now();
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<DoTask::Result>();
    result->robot_id = goal->robot_id;
    result->release = false;
    result->success = false;

    const auto &tree_name = task_id(*goal);

    try {
      auto blackboard = BT::Blackboard::create();
      std::string session;
      for (auto byte : goal_handle->get_goal_id()) {
        session += "0123456789abcdef"[byte >> 4];
        session += "0123456789abcdef"[byte & 15];
      }
      blackboard->set("session_id", session);
      blackboard->set("ros_node", static_cast<rclcpp::Node *>(this));
      blackboard->set("step_index", -1);
      blackboard->set("step_message", tree_name);
      blackboard->set("robot_id", goal->robot_id);
      blackboard->set("task_uuid", goal->task_uuid);
      blackboard->set("type", goal->type);
      blackboard->set("color", goal->color);
      blackboard->set("platform", goal->platform);
      blackboard->set("socket_index", static_cast<int>(goal->socket_index));
      blackboard->set("depth", static_cast<double>(goal->depth));
      blackboard->set("tree_name", tree_name);

      auto tree = factory_.createTree(tree_name, blackboard);
      const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, tick_frequency_));
      BT::NodeStatus status = BT::NodeStatus::RUNNING;
      while (rclcpp::ok() && !stopping_ && !goal_handle->is_canceling() && status == BT::NodeStatus::RUNNING) {
        status = tree.tickOnce();
        auto feedback = std::make_shared<DoTask::Feedback>();
        feedback->robot_id = goal->robot_id;
        feedback->step_index = blackboard->get<int>("step_index");
        feedback->message = blackboard->get<std::string>("step_message");
        goal_handle->publish_feedback(feedback);
        if (status == BT::NodeStatus::RUNNING)
          std::this_thread::sleep_for(period);
      }
      tree.haltTree();

      const auto elapsed = std::chrono::duration<float>(std::chrono::steady_clock::now() - started).count();
      result->task_exec_time = elapsed;
      if (!rclcpp::ok()) return;
      if (goal_handle->is_canceling()) {
        result->message = "canceled";
        (void)blackboard->get("task_result", result->message);
        publish_status(0, tree_name);
        goal_handle->canceled(result);
      } else if (status == BT::NodeStatus::SUCCESS) {
        result->success = true;
        result->message = "success";
        (void)blackboard->get("task_result", result->message);
        publish_status(2, tree_name);
        goal_handle->succeed(result);
      } else {
        result->message = "failure";
        (void)blackboard->get("task_result", result->message);
        publish_status(3, tree_name);
        goal_handle->abort(result);
      }
    } catch (const std::exception &error) {
      result->message = error.what();
      result->task_exec_time = std::chrono::duration<float>(std::chrono::steady_clock::now() - started).count();
      if (rclcpp::ok()) {
        publish_status(3, tree_name);
        RCLCPP_ERROR(get_logger(), "DoTask failed: %s", error.what());
        goal_handle->abort(result);
      }
    }
    busy_ = false;
  }

  void publish_status(int16_t status, const std::string &task = "") {
    anyplug_interfaces::msg::TaskStatus message;
    message.task_type = task;
    message.task_status = status;
    status_pub_->publish(message);
  }

  std::string action_name_;
  std::string default_tree_;
  std::vector<std::string> task_ids_;
  double tick_frequency_{30.0};
  BT::BehaviorTreeFactory factory_;
  rclcpp_action::Server<DoTask>::SharedPtr action_server_;
  rclcpp::Publisher<anyplug_interfaces::msg::TaskStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<anyplug_interfaces::msg::TaskCatalog>::SharedPtr catalog_pub_;
  std::thread worker_;
  std::atomic_bool busy_{false};
  std::atomic_bool stopping_{false};
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<TaskServer>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("anyplug_task_server"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
