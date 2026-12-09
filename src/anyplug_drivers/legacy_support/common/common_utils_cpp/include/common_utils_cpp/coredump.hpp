
#ifndef COMMON_UTILS_CPP__COREDUMP_HPP_
#define COMMON_UTILS_CPP__COREDUMP_HPP_

#include <cstdint>
#include <functional>
#include <string>

#include <rclcpp/rclcpp.hpp>

namespace plug {
class CoreDump {
 public:
  enum : uint8_t {
    IGNORE_CTR_S = 0x01,
    IGNORE_ALL = 0xFF,
  };
  explicit CoreDump(std::function<void(const std::string &message)> log_func, uint8_t attr = IGNORE_CTR_S);
  ~CoreDump();
  void SetLogfunc(std::function<void(const std::string &message)> log_func) { logfunc_ = log_func; }

  /** 在正常线程上下文打印栈（走 logfunc_），用于与 SIGSEGV/SIGABRT 信号路径对照。 */
  void LogManualStackTest(const char * reason = "");

 private:
  std::function<void(const std::string &message)> logfunc_;
};
}  // namespace plug

#define ROS2_USE_CORE_DUMP_ONLY(node) \
  plug::CoreDump core_dump( \
      [node](const std::string &msg) { RCLCPP_ERROR(node->get_logger(), "%s", msg.c_str()); }, 0)

#define ROS2_USE_CORE_DUMP(node) \
  plug::CoreDump core_dump( \
      [node](const std::string &msg) { RCLCPP_ERROR(node->get_logger(), "%s", msg.c_str()); })

#define ROS2_USE_CORE_DUMP_DISABLE_ALL(node) \
  plug::CoreDump core_dump( \
      [node](const std::string &msg) { RCLCPP_ERROR(node->get_logger(), "%s", msg.c_str()); }, \
      plug::CoreDump::IGNORE_ALL)

#endif  // COMMON_UTILS_CPP__COREDUMP_HPP_
