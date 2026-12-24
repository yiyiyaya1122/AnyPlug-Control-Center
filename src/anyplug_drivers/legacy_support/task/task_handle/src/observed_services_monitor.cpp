/// [Step 1] 依赖 — 服务状态消息/检查服务、字符串流
#include "task_handle/observed_services_monitor.hpp"

#include <algorithm>
#include <functional>
#include <sstream>

namespace task_handle
{

/// [Step 2] 构造函数：声明 topic/service/ids/timeout 参数，订阅 ServiceStatus，注册检查服务
ObservedServicesMonitor::ObservedServicesMonitor() : rclcpp::Node("observed_services_monitor")
{
  declare_parameter<std::string>("topic_name", "/service_status");
  declare_parameter<std::string>("service_name", "/check_observed_services");
  declare_parameter<std::string>("observed_service_ids", "");
  declare_parameter<double>("timeout_sec", 5.0);

  const auto topic_name = get_parameter("topic_name").as_string();
  const auto service_name = get_parameter("service_name").as_string();
  timeout_sec_ = get_parameter("timeout_sec").as_double();
  observed_service_ids_ = read_observed_service_ids();

  rclcpp::QoS qos(10);
  qos.best_effort();
  sub_ = create_subscription<plug_interface::msg::ServiceStatus>(topic_name, qos, [this](const plug_interface::msg::ServiceStatus::SharedPtr msg) { handle_service_status(msg); });
  srv_ =
      create_service<plug_interface::srv::CheckObservedServices>(service_name, std::bind(&ObservedServicesMonitor::handle_check_observed_services, this, std::placeholders::_1, std::placeholders::_2));
  RCLCPP_INFO(get_logger(), "ObservedServicesMonitor ready: topic=%s, service=%s, timeout_sec=%.1f", topic_name.c_str(), service_name.c_str(), timeout_sec_);
}

/// [Step 3] 从逗号分隔字符串解析被观察服务 ID 列表（去重）
std::vector<int> ObservedServicesMonitor::read_observed_service_ids()
{
  const auto value = get_parameter("observed_service_ids").as_string();
  std::vector<int> ids;
  std::stringstream ss(value);
  std::string item;
  while (std::getline(ss, item, ',')) {
    if (item.empty()) continue;
    try {
      const int id = std::stoi(item);
      if (std::find(ids.begin(), ids.end(), id) == ids.end()) {
        ids.push_back(id);
      }
    } catch (const std::exception &) {
      RCLCPP_WARN(get_logger(), "忽略非法 observed_service_ids 项: %s", item.c_str());
    }
  }
  return ids;
}

/// [Step 4] 收到 ServiceStatus 消息后存入状态表
void ObservedServicesMonitor::handle_service_status(const plug_interface::msg::ServiceStatus::SharedPtr msg)
{
  statuses_[msg->service_id] = ObservedStatus{msg->is_ok, msg->msg, static_cast<double>(now().nanoseconds()) / 1e9};
}

/// [Step 5] 检查服务入口：请求中指定 ID 或使用参数默认列表
void ObservedServicesMonitor::handle_check_observed_services(const std::shared_ptr<plug_interface::srv::CheckObservedServices::Request> request,
                                                             std::shared_ptr<plug_interface::srv::CheckObservedServices::Response> response)
{
  const auto [ok, message] = check(request->observed_service_ids);
  response->success = ok;
  response->is_ok = ok;
  response->message = message;
}

/// [Step 6] 核心检查逻辑：遍历 service_ids，校验数据新鲜度和状态标志
std::pair<bool, std::string> ObservedServicesMonitor::check(const std::vector<int16_t> &request_service_ids) const
{
  std::vector<int> service_ids(request_service_ids.begin(), request_service_ids.end());
  if (service_ids.empty()) {
    service_ids = observed_service_ids_;
  }
  if (service_ids.empty()) {
    for (const auto &[id, _] : statuses_) {
      service_ids.push_back(id);
    }
  }
  if (service_ids.empty()) {
    return {false, "未配置观察服务，且尚未收到任何 /service_status 数据"};
  }

  const double now_sec = static_cast<double>(now().nanoseconds()) / 1e9;
  std::vector<std::string> reasons;
  for (int service_id : service_ids) {
    const auto it = statuses_.find(service_id);
    if (it == statuses_.end()) {
      reasons.push_back("service_id=" + std::to_string(service_id) + " 未收到 /service_status 数据");
      continue;
    }
    const double age_sec = now_sec - it->second.last_time_sec;
    if (age_sec > timeout_sec_) {
      reasons.push_back("service_id=" + std::to_string(service_id) + " 超过 " + std::to_string(timeout_sec_) + "s 未收到数据");
      continue;
    }
    if (!it->second.is_ok) {
      reasons.push_back("service_id=" + std::to_string(service_id) + " 不可以执行: " + (it->second.msg.empty() ? "状态显示不可以执行" : it->second.msg));
    }
  }
  if (!reasons.empty()) {
    std::ostringstream oss;
    for (size_t i = 0; i < reasons.size(); ++i) {
      if (i > 0) oss << "; ";
      oss << reasons[i];
    }
    return {false, oss.str()};
  }
  return {true, "全部观察服务状态正常"};
}

}  // namespace task_handle
