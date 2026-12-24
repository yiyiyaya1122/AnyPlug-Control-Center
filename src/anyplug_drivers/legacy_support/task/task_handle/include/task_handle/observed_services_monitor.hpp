#pragma once

#include <map>
#include <string>
#include <vector>

#include <plug_interface/msg/service_status.hpp>
#include <plug_interface/srv/check_observed_services.hpp>
#include <rclcpp/rclcpp.hpp>

namespace task_handle
{

struct ObservedStatus
{
  bool is_ok{false};
  std::string msg;
  double last_time_sec{0.0};
};

class ObservedServicesMonitor : public rclcpp::Node
{
public:
  ObservedServicesMonitor();

private:
  std::vector<int> read_observed_service_ids();
  void handle_service_status(const plug_interface::msg::ServiceStatus::SharedPtr msg);
  void handle_check_observed_services(
    const std::shared_ptr<plug_interface::srv::CheckObservedServices::Request> request,
    std::shared_ptr<plug_interface::srv::CheckObservedServices::Response> response);
  std::pair<bool, std::string> check(const std::vector<int16_t> & request_service_ids) const;

  double timeout_sec_{5.0};
  std::vector<int> observed_service_ids_;
  std::map<int, ObservedStatus> statuses_;
  rclcpp::Subscription<plug_interface::msg::ServiceStatus>::SharedPtr sub_;
  rclcpp::Service<plug_interface::srv::CheckObservedServices>::SharedPtr srv_;
};

}  // namespace task_handle
