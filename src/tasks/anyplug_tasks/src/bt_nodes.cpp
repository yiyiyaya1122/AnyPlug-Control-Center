#include <string>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/bt_factory.h>
#include <rclcpp/rclcpp.hpp>

namespace {

class LogMessage : public BT::SyncActionNode {
public:
  LogMessage(const std::string &name, const BT::NodeConfig &config)
  : BT::SyncActionNode(name, config) {}

  static BT::PortsList providedPorts() {
    return {BT::InputPort<std::string>("message", "framework", "Text written to the task log")};
  }

  BT::NodeStatus tick() override {
    std::string message = "framework";
    getInput("message", message);
    RCLCPP_INFO(rclcpp::get_logger("anyplug_task_server"), "%s", message.c_str());
    return BT::NodeStatus::SUCCESS;
  }
};

}  // namespace

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<LogMessage>("LogMessage");
}
