#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <future>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#include <map>
#include <optional>
#include <regex>
#include <vector>
#include <stdexcept>
#include <string>

#include <action_msgs/msg/goal_status_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <anyplug_interfaces/action/run_waypoints.hpp>
#include <anyplug_interfaces/msg/waypoint_catalog.hpp>
#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/bt_factory.h>
#include <dobot_msgs_v4/msg/robot_status.hpp>
#include <dobot_msgs_v4/srv/mov_j.hpp>
#include <dobot_msgs_v4/srv/stop.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

using Action = anyplug_interfaces::action::RunWaypoints;
using Handle = rclcpp_action::ServerGoalHandle<Action>;
using MovJ = dobot_msgs_v4::srv::MovJ;
using Stop = dobot_msgs_v4::srv::Stop;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

namespace {
constexpr std::array<double, 6> limits{180, 165, 160, 200, 360, 360};
constexpr std::array<const char *, 6> joint_names{"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};

struct Waypoint {
  std::string label;
  std::vector<double> degrees;
  int speed;
};

struct Task {
  std::string tree;
  std::vector<std::string> steps;
};

class ExecutorLock {
public:
  explicit ExecutorLock(std::size_t domain) {
    const auto path = "/tmp/anyplug-waypoint-" + std::to_string(getuid()) + "-" +
                      std::to_string(domain) + ".lock";
    fd_ = open(path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (fd_ == -1) throw std::runtime_error("Cannot open waypoint executor lock");
    if (flock(fd_, LOCK_EX | LOCK_NB) != 0) {
      close(fd_);
      throw std::runtime_error("A waypoint executor already owns this ROS domain");
    }
  }

  ~ExecutorLock() { close(fd_); }
  ExecutorLock(const ExecutorLock &) = delete;
  ExecutorLock &operator=(const ExecutorLock &) = delete;

private:
  int fd_;
};

class Executor;

class MoveJoint : public BT::StatefulActionNode {
public:
  MoveJoint(const std::string &name, const BT::NodeConfig &config, Executor &executor)
  : BT::StatefulActionNode(name, config), executor_(executor) {}

  static BT::PortsList providedPorts() {
    return {BT::InputPort<int>("index")};
  }

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  BT::NodeStatus fail(const std::string &reason);
  Executor &executor_;
  std::optional<rclcpp::Client<MovJ>::FutureAndRequestId> reply_;
  const Waypoint *point_{nullptr};
  Clock::time_point sent_, settled_;
  bool in_flight_{false};
  int index_{};
};

class Executor : public rclcpp::Node {
public:
  Executor() : Node("anyplug_waypoint_executor"),
               lock_(get_node_base_interface()->get_context()->get_domain_id()) {
    const auto point_ids = declare_parameter<std::vector<std::string>>("point_ids", std::vector<std::string>{});
    for (const auto &name : point_ids) {
      auto prefix = std::string("points.") + name;
      auto angles = declare_parameter<std::vector<double>>(prefix + ".degrees", std::vector<double>{});
      const auto speed = declare_parameter<int>(prefix + ".speed", 0);
      const auto label = declare_parameter<std::string>(prefix + ".label", name);
      if (angles.size() != limits.size() || speed < 1 || speed > 100)
        throw std::invalid_argument("Invalid waypoint: " + prefix);
      for (std::size_t i = 0; i < limits.size(); ++i)
        if (!std::isfinite(angles[i]) || std::abs(angles[i]) > limits[i])
          throw std::invalid_argument("Joint outside PULSA 7 bounds: " + prefix);
      if (!waypoints_.emplace(name, Waypoint{label, std::move(angles), static_cast<int>(speed)}).second)
        throw std::invalid_argument("Duplicate waypoint: " + name);
    }

    move = create_client<MovJ>("/dobot_bringup_ros2/srv/MovJ");
    stop_ = create_client<Stop>("/dobot_bringup_ros2/srv/Stop");
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states_robot", rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::JointState &msg) {
        if (msg.position.size() != joints.size() || msg.name.size() != joints.size() ||
            !std::equal(joint_names.begin(), joint_names.end(), msg.name.begin()) ||
            !std::all_of(msg.position.begin(), msg.position.end(), [](double q) { return std::isfinite(q); }))
          return;
        constexpr double degrees_per_radian = 57.29577951308232;
        std::transform(msg.position.begin(), msg.position.end(), joints.begin(),
                       [](double q) { return q * degrees_per_radian; });
        joint_at = Clock::now();
      });
    status_sub_ = create_subscription<dobot_msgs_v4::msg::RobotStatus>(
      "/dobot_msgs_v4/msg/RobotStatus", rclcpp::SensorDataQoS(),
      [this](const dobot_msgs_v4::msg::RobotStatus &msg) {
        connected = msg.is_connected;
        idle = msg.is_enable;
        status_at = Clock::now();
      });
    mode_sub_ = create_subscription<std_msgs::msg::String>(
      "/dobot_bringup_ros2/msg/FeedInfo", rclcpp::SensorDataQoS(), [this](const std_msgs::msg::String &msg) {
        static const std::regex mode_pattern(R"mode("robot_mode"\s*:\s*([0-9]{1,2}))mode");
        std::smatch match;
        if (std::regex_search(msg.data, match, mode_pattern)) {
          robot_mode = std::stoi(match[1]);
          mode_at_ = Clock::now();
        }
      });
    old_task_sub_ = create_subscription<action_msgs::msg::GoalStatusArray>(
      "/task_action_server/_action/status", rclcpp::QoS(1).transient_local(),
      [this](const action_msgs::msg::GoalStatusArray &msg) {
        old_task_idle_ = std::all_of(msg.status_list.begin(), msg.status_list.end(), [](const auto &status) {
          return status.status >= 4;
        });
      });
    factory_.registerBuilder<MoveJoint>("MoveJoint", [this](const auto &name, const auto &config) {
      return std::make_unique<MoveJoint>(name, config, *this);
    });
    const auto tree_file = declare_parameter<std::string>("tree_file",
      ament_index_cpp::get_package_share_directory("anyplug_tasks") + "/trees/pulsa7_waypoint_test.xml");
    factory_.registerBehaviorTreeFromFile(tree_file);
    const auto tree_ids = factory_.registeredBehaviorTrees();
    const auto task_ids = declare_parameter<std::vector<std::string>>("task_ids", std::vector<std::string>{});
    if (task_ids.empty()) throw std::invalid_argument("Waypoint task catalog is empty");
    anyplug_interfaces::msg::WaypointCatalog catalog;
    for (const auto &id : task_ids) {
      const auto prefix = "tasks." + id;
      anyplug_interfaces::msg::WaypointTask summary;
      summary.id = id;
      summary.title = declare_parameter<std::string>(prefix + ".title", id);
      summary.description = declare_parameter<std::string>(prefix + ".description", "");
      auto tree = declare_parameter<std::string>(prefix + ".tree", "");
      auto steps = declare_parameter<std::vector<std::string>>(prefix + ".steps", std::vector<std::string>{});
      if (steps.empty() || steps.size() > 255 || std::find(tree_ids.begin(), tree_ids.end(), tree) == tree_ids.end())
        throw std::invalid_argument("Invalid task tree or steps: " + id);
      for (const auto &point : steps) {
        const auto &waypoint = waypoints_.at(point);
        summary.steps.push_back(waypoint.label);
        summary.base_speeds.push_back(waypoint.speed);
      }

      auto check = factory_.createTree(tree);
      std::vector<int> indices;
      for (const auto &subtree : check.subtrees)
        for (const auto &node : subtree->nodes)
          if (const auto *move_node = dynamic_cast<const MoveJoint *>(node.get()))
            indices.push_back(move_node->getInput<int>("index").value());
      if (indices.size() != steps.size())
        throw std::invalid_argument("Tree waypoint count differs from configuration: " + id);
      for (std::size_t i = 0; i < indices.size(); ++i)
        if (indices[i] != static_cast<int>(i + 1))
          throw std::invalid_argument("Tree waypoint indices must follow configuration order: " + id);
      if (!tasks_.emplace(id, Task{std::move(tree), std::move(steps)}).second)
        throw std::invalid_argument("Duplicate task ID: " + id);
      catalog.tasks.push_back(std::move(summary));
    }
    catalog_pub_ = create_publisher<anyplug_interfaces::msg::WaypointCatalog>(
      "/anyplug/waypoint_catalog", rclcpp::QoS(1).transient_local());
    catalog_pub_->publish(catalog);
    server_ = rclcpp_action::create_server<Action>(
      this, "/anyplug/waypoint_task",
      [this](const rclcpp_action::GoalUUID &, const std::shared_ptr<const Action::Goal> goal) {
        const auto task = tasks_.find(goal->task_id);
        if (task == tasks_.end() || reserved_ || goal->speed_percent < 1 || goal->speed_percent > 100 ||
            (goal->single_step ? (goal->waypoint < 1 || goal->waypoint > task->second.steps.size()) : goal->waypoint != 0) ||
            !fresh() || !idle || robot_mode != 5 || !task_free() || !move->service_is_ready() || !stop_->service_is_ready())
          return rclcpp_action::GoalResponse::REJECT;
        reserved_ = true;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<Handle>) { return rclcpp_action::CancelResponse::ACCEPT; },
      [this](std::shared_ptr<Handle> handle) {
        goal = std::move(handle);
        tree_.emplace(factory_.createTree(tasks_.at(goal->get_goal()->task_id).tree));
      });
    timer_ = create_wall_timer(50ms, [this] { tick(); });
  }

  bool fresh() const {
    const auto now = Clock::now();
    return connected && now - joint_at < 1s && now - status_at < 1s && now - mode_at_ < 1s;
  }

  bool task_free() const {
    return old_task_idle_ || count_publishers("/task_action_server/_action/status") == 0;
  }

  const Waypoint &waypoint(int index) const {
    return waypoints_.at(tasks_.at(goal->get_goal()->task_id).steps.at(index - 1));
  }

  void feedback(int index, const std::string &name, const std::string &state) {
    auto info = std::make_shared<Action::Feedback>();
    info->waypoint = index;
    info->name = name;
    info->state = state;
    goal->publish_feedback(info);
  }

  void stop_motion() {
    if (stop_->service_is_ready()) {
      stop_->async_send_request(std::make_shared<Stop::Request>(), [this](rclcpp::Client<Stop>::SharedFuture reply) {
        if (reply.get()->res != 0)
          RCLCPP_ERROR(get_logger(), "Dobot rejected waypoint stop. Check the controller.");
      });
    } else {
      RCLCPP_ERROR(get_logger(), "Dobot stop service unavailable. Check the controller.");
    }
  }

  std::shared_ptr<Handle> goal;
  rclcpp::Client<MovJ>::SharedPtr move;
  Clock::time_point joint_at{}, status_at{};
  std::array<double, 6> joints{};
  bool connected{}, idle{};
  int robot_mode{};
  std::string error;

private:
  void tick() {
    if (!goal || !tree_) return;
    auto result = std::make_shared<Action::Result>();
    if (goal->is_canceling()) {
      tree_->haltTree();
      result->message = "Canceled. Verify the arm has stopped.";
      goal->canceled(result);
    } else {
      try {
        const auto status = tree_->tickOnce();
        if (status == BT::NodeStatus::RUNNING) return;
        result->success = status == BT::NodeStatus::SUCCESS;
        result->message = result->success ? "Waypoint run finished" : error;
      } catch (const std::exception &exception) {
        tree_->haltTree();
        result->message = exception.what();
      }
      if (result->success) goal->succeed(result);
      else goal->abort(result);
    }
    error.clear();
    tree_.reset();
    goal.reset();
    reserved_ = false;
  }

  ExecutorLock lock_;
  std::map<std::string, Waypoint> waypoints_;
  std::map<std::string, Task> tasks_;
  rclcpp::Publisher<anyplug_interfaces::msg::WaypointCatalog>::SharedPtr catalog_pub_;
  rclcpp::Client<Stop>::SharedPtr stop_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<dobot_msgs_v4::msg::RobotStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr old_task_sub_;
  Clock::time_point mode_at_{};
  bool old_task_idle_{false};
  BT::BehaviorTreeFactory factory_;
  std::optional<BT::Tree> tree_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool reserved_{false};
};

BT::NodeStatus MoveJoint::onStart() {
  index_ = getInput<int>("index").value();
  point_ = nullptr;
  const auto goal = executor_.goal->get_goal();
  if (goal->single_step && goal->waypoint != index_) return BT::NodeStatus::SUCCESS;
  if (!executor_.fresh() || !executor_.idle || executor_.robot_mode != 5 || !executor_.task_free())
    return fail("Dobot feedback unavailable, another task active or controller not idle");
  point_ = &executor_.waypoint(index_);
  auto request = std::make_shared<MovJ::Request>();
  request->mode = true;
  const auto &q = point_->degrees;
  request->a = q[0]; request->b = q[1]; request->c = q[2];
  request->d = q[3]; request->e = q[4]; request->f = q[5];
  const int speed = std::max(1, static_cast<int>(std::lround(point_->speed * goal->speed_percent / 100.0)));
  request->param_value = {"v=" + std::to_string(speed), "cp=0"};
  reply_.emplace(executor_.move->async_send_request(request));
  sent_ = Clock::now();
  settled_ = {};
  in_flight_ = true;
  executor_.feedback(index_, point_->label, "Moving · v=" + std::to_string(speed) + "%");
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus MoveJoint::onRunning() {
  const auto now = Clock::now();
  if (!executor_.fresh()) return fail("Dobot feedback or TCP channel lost");
  if (executor_.robot_mode != 5 && executor_.robot_mode != 7)
    return fail("Dobot stopped in controller mode " + std::to_string(executor_.robot_mode));
  if (!executor_.task_free()) return fail("Another task acquired the arm");
  if (reply_) {
    if (reply_->wait_for(0s) != std::future_status::ready) {
      if (now - sent_ > 3s) return fail("Dobot did not acknowledge the command");
      return BT::NodeStatus::RUNNING;
    }
    const auto code = reply_->get()->res;
    reply_.reset();
    if (code != 0) return fail("Dobot returned " + std::to_string(code));
  }
  if (now - sent_ > 120s) return fail("Dobot did not reach the waypoint");
  const auto &q = point_->degrees;
  const bool at_target = std::equal(q.begin(), q.end(), executor_.joints.begin(),
                                    [](double target, double actual) { return std::abs(target - actual) <= 0.25; });
  if (executor_.idle && at_target && executor_.joint_at > sent_ && executor_.status_at > sent_) {
    if (settled_ == Clock::time_point{}) settled_ = now;
    if (now - settled_ >= 300ms && executor_.joint_at > settled_ && executor_.status_at > settled_) {
      in_flight_ = false;
      executor_.feedback(index_, point_->label, "Reached");
      return BT::NodeStatus::SUCCESS;
    }
  } else {
    settled_ = {};
  }
  return BT::NodeStatus::RUNNING;
}

void MoveJoint::onHalted() {
  if (reply_) executor_.move->remove_pending_request(*reply_);
  reply_.reset();
  if (in_flight_) executor_.stop_motion();
  in_flight_ = false;
}

BT::NodeStatus MoveJoint::fail(const std::string &reason) {
  executor_.error = (point_ ? point_->label : "Waypoint " + std::to_string(index_)) + ": " + reason;
  onHalted();
  return BT::NodeStatus::FAILURE;
}
}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<Executor>());
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("anyplug_waypoint_executor"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
