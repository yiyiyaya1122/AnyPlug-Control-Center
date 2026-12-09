#pragma once

/**
 * @file ros_spdlog_bridge.hpp
 * @brief 将 ROS2/rcutils 日志系统桥接到 spdlog，实现滚动文件落盘。
 *
 * 使用方式：
 *   在 main() 最开头，rclcpp::init() 之前调用：
 *     ros_spdlog_bridge::init_before_rclcpp();
 *   在 rclcpp::init() 之后立即调用：
 *     ros_spdlog_bridge::init_after_rclcpp();
 *
 * 日志目录：优先使用环境变量 ROS_SPDLOG_DIR，
 *           否则回退到 ~/.ros/pluglog/<node_name>
 * 文件名：  <node_name>.log，10MB 滚动，保留 10 个
 */

#include <cstdlib>
#include <chrono>
#include <filesystem>
#include <string>

#include <rcl/logging.h>
#include <rcutils/logging.h>
#include <rclcpp/rclcpp.hpp>

#include "spdlog/spdlog.h"
#include "spdlog/sinks/rotating_file_sink.h"
#include "spdlog/sinks/stdout_color_sinks.h"

namespace ros_spdlog_bridge {

namespace detail {

inline spdlog::level::level_enum level_from_env(const char * env_var,
                                               spdlog::level::level_enum default_level) {
  const char * val = std::getenv(env_var);
  if (!val || val[0] == '\0') return default_level;
  std::string s(val);
  for (auto & c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  if (s == "debug")    return spdlog::level::debug;
  if (s == "info")     return spdlog::level::info;
  if (s == "warn" || s == "warning") return spdlog::level::warn;
  if (s == "error")    return spdlog::level::err;
  if (s == "fatal" || s == "critical") return spdlog::level::critical;
  return default_level;
}
inline spdlog::level::level_enum to_spdlog_level(int severity) {
  switch (severity) {
    case RCUTILS_LOG_SEVERITY_DEBUG: return spdlog::level::debug;
    case RCUTILS_LOG_SEVERITY_INFO:  return spdlog::level::info;
    case RCUTILS_LOG_SEVERITY_WARN:  return spdlog::level::warn;
    case RCUTILS_LOG_SEVERITY_ERROR: return spdlog::level::err;
    case RCUTILS_LOG_SEVERITY_FATAL: return spdlog::level::critical;
    default:                         return spdlog::level::info;
  }
}

inline void output_handler(
    const rcutils_log_location_t * location,
    int severity,
    const char * name,
    rcutils_time_point_value_t /*timestamp*/,
    const char * format,
    va_list * args)
{
  char buf[4096];
  vsnprintf(buf, sizeof(buf), format, *args);
  spdlog::log(to_spdlog_level(severity), "[{}] [{}:{}] {}",
              name ? name : "",
              location ? location->function_name : "",
              location ? location->line_number : 0,
              buf);
}

}  // namespace detail

/**
 * @brief 步骤1：在 rclcpp::init() 之前调用。
 *        建立 spdlog rotating logger，并将 ROS_LOG_DIR 重定向到 /dev/null，
 *        阻止 rcl 在 ~/.ros/log/ 下生成 xxx.log 文件。
 *
 * @param node_name  节点名，用于日志文件名和目录名
 * @param log_dir    日志目录，空字符串时从环境变量 ROS_SPDLOG_DIR 读取，
 *                   仍为空则回退到 ~/.ros/pluglog/<node_name>
 * @param max_file_bytes  单文件最大字节数，默认 0.5MB
 * @param max_files       最多保留文件数，默认 5
 */
inline void init_before_rclcpp(
    const std::string & node_name = "ros_node",
    const std::string & log_dir   = "",
    std::size_t max_file_bytes    = 1UL * 1024 * 512,
    std::size_t max_files         = 5)
{
  // 确定日志目录
  std::filesystem::path dir;
  if (!log_dir.empty()) {
    dir = log_dir;
  } else {
    const char * env_dir = std::getenv("ROS_SPDLOG_DIR");
    if (env_dir && env_dir[0] != '\0') {
      dir = env_dir;
    } else {
      const char * home = std::getenv("HOME");
      dir = home
          ? std::filesystem::path(home) / ".ros" / "pluglog" / node_name
          : std::filesystem::path("/tmp") / "pluglog" / node_name;
    }
  }
  std::filesystem::create_directories(dir);
  auto log_path = dir / (node_name + ".log");

  // 文件 sink 级别：ROS_SPDLOG_FILE_LEVEL 控制，默认 debug
  auto file_level = detail::level_from_env("ROS_SPDLOG_FILE_LEVEL", spdlog::level::debug);
  auto file_sink = std::make_shared<spdlog::sinks::rotating_file_sink_mt>(
      log_path.string(), max_file_bytes, max_files);
  file_sink->set_level(file_level);
  file_sink->set_pattern("%Y-%m-%d %H:%M:%S.%e [%l]: %v");

  // 终端 sink 级别：ROS_SPDLOG_CONSOLE_LEVEL 控制，默认 info
  // %^ ... %$ 标记着色区间；无此标记时 ansicolor_sink 不会输出 ANSI 色码
  auto console_level = detail::level_from_env("ROS_SPDLOG_CONSOLE_LEVEL", spdlog::level::info);
  auto console_sink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();
  console_sink->set_color_mode(spdlog::color_mode::always);  // 强制颜色，不依赖 tty 检测
  console_sink->set_color(spdlog::level::debug, "\033[36m");   // DEBUG 青色
  console_sink->set_color(spdlog::level::info, "\033[37m");    // INFO 白色
  console_sink->set_color(spdlog::level::warn, "\033[33m");    // WARN 黄色
  console_sink->set_color(spdlog::level::err, "\033[31m");     // ERROR 红色
  console_sink->set_color(spdlog::level::critical, "\033[35m"); // FATAL 洋红
  console_sink->set_level(console_level);
  console_sink->set_pattern("%^%Y-%m-%d %H:%M:%S.%e [%l]: %v%$");

  auto logger = std::make_shared<spdlog::logger>(
      node_name, spdlog::sinks_init_list{file_sink, console_sink});
  // logger 级别取两者中更低的，保证两个 sink 都能收到自己想要的
  logger->set_level(std::min(file_level, console_level));
  spdlog::set_default_logger(logger);
  spdlog::flush_on(spdlog::level::warn);
  spdlog::flush_every(std::chrono::seconds(3));

  spdlog::info("{} log -> {}  [file={} console={}]",
      node_name, log_path.string(),
      spdlog::level::to_string_view(file_level),
      spdlog::level::to_string_view(console_level));

  // 将 ROS_LOG_DIR 设为 /dev/null，阻止 rcl 在 ~/.ros/log/ 下建文件
  setenv("ROS_LOG_DIR", "/dev/null", 1);
}

/**
 * @brief 步骤2：在 rclcpp::init() 之后立即调用。
 *        通过 rcl_logging_configure_with_output_handler 将所有
 *        RCLCPP_INFO/WARN/ERROR 日志重定向到 spdlog。
 */
inline void init_after_rclcpp() {
  auto ctx = rclcpp::contexts::get_global_default_context();
  auto rcl_ctx_ptr = ctx->get_rcl_context();
  auto alloc = rcl_get_default_allocator();
  // /dev/null 不是目录，rcl 会返回失败，这是预期行为（阻止建文件）
  (void)rcl_logging_configure_with_output_handler(
      &rcl_ctx_ptr->global_arguments, &alloc, detail::output_handler);
  rcutils_reset_error();  // 清理预期内的错误状态

  // 双保险：直接覆盖 rcutils 层 handler
  rcutils_logging_set_output_handler(detail::output_handler);
}

}  // namespace ros_spdlog_bridge
