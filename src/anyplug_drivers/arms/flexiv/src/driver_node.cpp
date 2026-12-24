/**
 * @file driver_node.cpp
 * @brief Flexiv ROS2 driver node
 * @author Yakun Ma
 * @date February 2, 2026
 */
#include <flexiv/rdk/robot.hpp>
#include <flexiv/rdk/safety.hpp>
#include <flexiv/rdk/scheduler.hpp>
#include <flexiv/rdk/utility.hpp>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

#include "common_utils_cpp/coredump.hpp"
#include "common_utils_cpp/ros_spdlog_bridge.hpp"
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>

#include <anyplug_interfaces/msg/flexiv_joint_state.hpp>
#include <anyplug_interfaces/msg/flexiv_tcp_state.hpp>
#include <anyplug_interfaces/msg/flexiv_state.hpp>

#include <anyplug_interfaces/srv/enable_cart_tracking.hpp>
#include <anyplug_interfaces/srv/enable_free_drive.hpp>
#include <anyplug_interfaces/srv/execute_plan.hpp>
#include <anyplug_interfaces/srv/execute_primitive.hpp>
#include <anyplug_interfaces/srv/set_cartesian_impedance.hpp>
#include <anyplug_interfaces/srv/enable_joint_tracking.hpp>
#include <anyplug_interfaces/srv/stop_robot.hpp>
#include <anyplug_interfaces/srv/set_output.hpp>
#include <anyplug_interfaces/srv/self_test.hpp>
#include <anyplug_interfaces/srv/move_ptp.hpp>
#include <anyplug_interfaces/srv/move_j.hpp>
#include <anyplug_interfaces/srv/move_l.hpp>
#include <anyplug_interfaces/srv/force_hybrid.hpp>
#include <anyplug_interfaces/srv/move_ptp_with_force.hpp>
#include <anyplug_interfaces/srv/move_l_with_force.hpp>
#include <anyplug_interfaces/srv/search_hole.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <Eigen/Geometry>
#include <flexiv/rdk/otg.hpp>
#include <optional>
#include <ruckig/ruckig.hpp>
#include <yaml-cpp/yaml.h>
#include "lock_free_queue.hpp"
#include "timerecord.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <pthread.h>
#include <sys/mman.h>

using flexiv::rdk::FlexivDataTypes;

namespace {
constexpr double kDefaultFeedbackRate = 10.0;
constexpr double kDefaultTrackingRate = 1000.0;
constexpr double kDefaultMaxLinearVel = 0.2;
constexpr double kDefaultMaxAngularVel = 1.0;
constexpr double kDefaultMaxLinearAcc = 1.0;
constexpr double kDefaultMaxAngularAcc = 5.0;
constexpr double kDefaultMaxJointVel = 1.0;
constexpr double kDefaultMaxJointAcc = 5.0;
constexpr double kDefaultMaxJointJerk = 400.0;
/** jerk 下限 = max(参数 tracking_max_joint_jerk, 本系数 × max_acc)，与 a_max 成比例 */
constexpr double kDefaultJointJerkPerAcc = 80.0;

/**
 * 单轴 T 型（梯形）速度曲线：加速度为 bang-bang，仅 +a_max / 0 / -a_max，对应加速 → 匀速 → 减速。
 * @param remaining 目标相对当前指令位置的剩余路程 [rad]（可正可负）
 * @param v_cmd 当前指令速度 [rad/s]
 */
inline double jointTrapezoidAcceleration(double remaining, double v_cmd, double v_max,
                                         double a_max) {
  // 仅在数值上已到位时停力，避免用过大 eps 造成“跟不到位”的假死区
  constexpr double kPosTol = 1e-10;
  constexpr double kVelTol = 1e-9;
  const double am = std::max(a_max, 1e-6);

  if (std::abs(remaining) <= kPosTol && std::abs(v_cmd) <= kVelTol) {
    return 0.0;
  }

  constexpr double kVelEps = 1e-7;
  constexpr double kPosBand = 1e-10;

  if (remaining > kPosBand) {
    if (v_cmd < -kVelEps) {
      return am;
    }
    const double brake_dist =
        (v_cmd > kVelEps) ? (v_cmd * v_cmd) / (2.0 * am) : 0.0;
    if (v_cmd > kVelEps && remaining <= brake_dist + kPosBand) {
      return -am;
    }
    if (v_cmd < v_max - kVelEps) {
      return am;
    }
    return 0.0;
  }
  if (remaining < -kPosBand) {
    if (v_cmd > kVelEps) {
      return -am;
    }
    const double brake_dist =
        (v_cmd < -kVelEps) ? (v_cmd * v_cmd) / (2.0 * am) : 0.0;
    if (v_cmd < -kVelEps && (-remaining) <= brake_dist + kPosBand) {
      return am;
    }
    if (v_cmd > -v_max + kVelEps) {
      return -am;
    }
    return 0.0;
  }

  if (v_cmd > kVelEps) {
    return -am;
  }
  if (v_cmd < -kVelEps) {
    return am;
  }
  return 0.0;
}
} // namespace

struct OtgLimits
{
  double max_linear_vel = kDefaultMaxLinearVel;
  double max_angular_vel = kDefaultMaxAngularVel;
  double max_linear_acc = kDefaultMaxLinearAcc;
  double max_angular_acc = kDefaultMaxAngularAcc;
};

enum class TrackingMode
{
  kNone = 0,
  kCartesian = 1,
  kJoint = 2
};

struct JointOtgLimits
{
  double max_vel = kDefaultMaxJointVel;
  double max_acc = kDefaultMaxJointAcc;
  double max_jerk = kDefaultMaxJointJerk;
};

class FlexivDriver : public rclcpp::Node
{
public:
  FlexivDriver() : Node("flexiv_driver")
  {
    // 创建两个独立 callback group：
    //   timer_cbg_   ← feedback_timer / mode_timer / iostate_timer
    //   service_cbg_ ← 所有服务回调（含阻塞型 move_ptp / move_j 等）
    timer_cbg_ = create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    service_cbg_ = create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);

    stop_cbg_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    declare_parameter<std::string>("robot_sn", "");
    declare_parameter<std::vector<std::string>>("network_interface_whitelist",
                                                std::vector<std::string>{});
    declare_parameter<bool>("auto_enable", true);
    declare_parameter<double>("feedback_rate", kDefaultFeedbackRate);
    declare_parameter<double>("tracking_rate", kDefaultTrackingRate);
    declare_parameter<double>("tracking_max_linear_vel", kDefaultMaxLinearVel);
    declare_parameter<double>("tracking_max_angular_vel",
                              kDefaultMaxAngularVel);
    declare_parameter<double>("tracking_max_linear_acc", kDefaultMaxLinearAcc);
    declare_parameter<double>("tracking_max_angular_acc",
                              kDefaultMaxAngularAcc);
    declare_parameter<int>("tracking_cpu_affinity", -1);
    declare_parameter<double>("tracking_max_joint_vel", kDefaultMaxJointVel);
    declare_parameter<double>("tracking_max_joint_acc", kDefaultMaxJointAcc);
    declare_parameter<double>("tracking_max_joint_jerk", kDefaultMaxJointJerk);
    declare_parameter<double>("joint_tracking_jerk_per_acc",
                               kDefaultJointJerkPerAcc);
    /** 为 true 时 StreamJointPosition 速度前馈恒为 0；默认 false（下发规划速度），避免与变位置参考矛盾引发振荡 */
    declare_parameter<bool>("joint_tracking_stream_zero_velocity", false);
    /** true：关节跟踪用 Ruckig 在线 S 曲线（jerk 有界）；false：沿用原 T 型+bang-bang 加速度 */
    declare_parameter<bool>("joint_tracking_use_ruckig", true);
    declare_parameter<double>("mode_feedback_rate", 10.0);
    declare_parameter<std::vector<double>>(
        "joint_impedance_default_Kq",
        std::vector<double>{320.0, 320.0, 320.0, 320.0, 120.0, 120.0, 120.0});
    declare_parameter<std::vector<double>>(
        "joint_impedance_default_Zq",
        std::vector<double>{0.7, 0.7, 0.7, 0.7, 0.7, 0.7, 0.7});
    declare_parameter<bool>("enable_iostat", false);
    declare_parameter<bool>("workspace_guard_enabled", false);
    declare_parameter<std::vector<double>>(
        "workspace_guard_min_xyz",
        std::vector<double>{-std::numeric_limits<double>::infinity(),
                            -std::numeric_limits<double>::infinity(),
                            -std::numeric_limits<double>::infinity()});
    declare_parameter<std::vector<double>>(
        "workspace_guard_max_xyz",
        std::vector<double>{std::numeric_limits<double>::infinity(),
                            std::numeric_limits<double>::infinity(),
                            std::numeric_limits<double>::infinity()});
    declare_parameter<int>("workspace_guard_violation_consecutive", 2);

    auto robot_sn = get_parameter("robot_sn").as_string();
    if (robot_sn.empty())
    {
      throw std::runtime_error("参数robot_sn为空，无法连接Flexiv机器人");
    }
    auto whitelist =
        get_parameter("network_interface_whitelist").as_string_array();
    workspace_guard_enabled_ = get_parameter("workspace_guard_enabled").as_bool();
    workspace_guard_violation_consecutive_ = get_parameter("workspace_guard_violation_consecutive").as_int();
    const auto workspace_guard_min =
        get_parameter("workspace_guard_min_xyz").as_double_array();
    const auto workspace_guard_max =
        get_parameter("workspace_guard_max_xyz").as_double_array();
    if (workspace_guard_min.size() != 3 || workspace_guard_max.size() != 3)
    {
      throw std::runtime_error(
          "workspace_guard_min_xyz/workspace_guard_max_xyz 必须为长度 3 的数组");
    }
    std::copy_n(workspace_guard_min.begin(), 3, workspace_guard_min_xyz_.begin());
    std::copy_n(workspace_guard_max.begin(), 3, workspace_guard_max_xyz_.begin());
    robot_ = std::make_shared<flexiv::rdk::Robot>(robot_sn, whitelist);
    robot_safety_ = std::make_shared<flexiv::rdk::Safety>(*robot_.get(), "flexiv");

    if (get_parameter("enable_iostat").as_bool())
    {
      RCLCPP_INFO(get_logger(), "IO状态发布已启用");
      set_output_srv_ = this->create_service<anyplug_interfaces::srv::SetOutput>(
          "cabinet/set_output", [this](const std::shared_ptr<anyplug_interfaces::srv::SetOutput::Request> request,
                                      std::shared_ptr<anyplug_interfaces::srv::SetOutput::Response> response)
          {
            try
            {
              std::map<unsigned int, bool> digital_outputs;
              for(size_t i = 0; i< request->index.size(); i++)
              {
                if(i < request->data.size())
                {
                  digital_outputs[request->index[i]] = request->data[i];
                }
              }
              if(digital_outputs.empty())
              {
                throw std::invalid_argument("没有有效的输出数据");
              }
              robot_->SetDigitalOutputs(digital_outputs);
            
              response->success = true;
              response->message = "输出设置成功";
            }
            catch (const std::exception &e)
            {
              response->success = false;
              response->message = std::string("设置输出失败: ") + e.what();
            } },
          rmw_qos_profile_services_default,
          service_cbg_);
      rob_io_state_pub_ = create_publisher<anyplug_interfaces::msg::FlexivState>(
          "cabinet/io_stat", 1);
      iostate_timer_ = create_wall_timer(std::chrono::duration<double>(1.0),
                                         std::bind(&FlexivDriver::publishIoState, this),
                                         timer_cbg_);
    }

    if (get_parameter("auto_enable").as_bool())
    {
      startAutoEnableLoop();
    }

    joint_pub_ =
        create_publisher<anyplug_interfaces::msg::FlexivJointState>(
            "/robot/feedback_arm_joint", 10);
    tcp_pub_ = create_publisher<anyplug_interfaces::msg::FlexivTcpState>(
        "/robot/feedback_arm_tcp", 10);
    flange_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
        "/robot/feedback_arm_flange", 10);
    mode_pub_ = create_publisher<std_msgs::msg::String>(
        "/robot/status_mode", 10);

    double feedback_rate = get_parameter("feedback_rate").as_double();
    double feedback_period = 1.0 / std::max(feedback_rate, 1e-3);
    feedback_timer_ =
        create_wall_timer(std::chrono::duration<double>(feedback_period),
                          std::bind(&FlexivDriver::publishFeedback, this),
                          timer_cbg_);

    double mode_rate = get_parameter("mode_feedback_rate").as_double();
    double mode_period = 1.0 / std::max(mode_rate, 0.1);
    mode_timer_ =
        create_wall_timer(std::chrono::duration<double>(mode_period),
                          std::bind(&FlexivDriver::publishMode, this),
                          timer_cbg_);

    target_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/model/target_pose_arm", 10,
        std::bind(&FlexivDriver::onTargetPose, this, std::placeholders::_1));

    target_joint_sub_ =
        create_subscription<sensor_msgs::msg::JointState>(
            "/model/target_joint_arm", 10,
            std::bind(&FlexivDriver::onTargetJoint, this, std::placeholders::_1));

    execute_primitive_srv_ =
        create_service<anyplug_interfaces::srv::ExecutePrimitive>(
            "execute_primitive",
            std::bind(&FlexivDriver::handlePrimitive, this,
                      std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            service_cbg_);
    execute_plan_srv_ =
        create_service<anyplug_interfaces::srv::ExecutePlan>(
            "execute_plan",
            std::bind(&FlexivDriver::handlePlan, this, std::placeholders::_1,
                      std::placeholders::_2),
            rmw_qos_profile_services_default,
            service_cbg_);
    enable_tracking_srv_ =
        create_service<anyplug_interfaces::srv::EnableCartTracking>(
            "enable_cart_tracking",
            std::bind(&FlexivDriver::handleEnableTracking, this,
                      std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            service_cbg_);
    enable_joint_tracking_srv_ =
        create_service<anyplug_interfaces::srv::EnableJointTracking>(
            "enable_joint_tracking",
            std::bind(&FlexivDriver::handleEnableJointTracking, this,
                      std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            service_cbg_);
    enable_free_drive_srv_ =
        create_service<anyplug_interfaces::srv::EnableFreeDrive>(
            "enable_free_drive",
            std::bind(&FlexivDriver::handleEnableFreeDrive, this,
                      std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            service_cbg_);
    set_impedance_srv_ =
        create_service<anyplug_interfaces::srv::SetCartesianImpedance>(
            "set_cartesian_impedance",
            std::bind(&FlexivDriver::handleSetCartesianImpedance, this,
                      std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            service_cbg_);
    stop_srv_ = create_service<anyplug_interfaces::srv::StopRobot>(
        "stop_robot",
        std::bind(&FlexivDriver::handleStop, this,
                  std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        stop_cbg_);

    clear_fault_srv_ = create_service<std_srvs::srv::Trigger>(
        "/arm/clear_fault",
        std::bind(&FlexivDriver::handleClearFault, this,
                  std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        service_cbg_);
    zero_ft_sensors_srv_ = create_service<std_srvs::srv::Trigger>(
        "/arm/zero_force_torque_sensors",
        std::bind(&FlexivDriver::handleZeroFTSensors, this,
                  std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        service_cbg_);
    auto_recovery_srv_ = create_service<std_srvs::srv::Trigger>(
        "/arm/auto_recovery",
        std::bind(&FlexivDriver::handleAutoRecovery, this,
                  std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        service_cbg_);
    enable_srv_ = create_service<std_srvs::srv::Trigger>(
        "/arm/enable",
        std::bind(&FlexivDriver::handleEnable, this,
                  std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        service_cbg_);
    disable_srv_ = create_service<std_srvs::srv::Trigger>(
        "/arm/disable",
        std::bind(&FlexivDriver::handleDisable, this,
                  std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        service_cbg_);
    self_test_srv_ = create_service<anyplug_interfaces::srv::SelfTest>(
        "/arm/self_test",
        std::bind(&FlexivDriver::handleSelfTest, this,
                  std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        service_cbg_);
    move_ptp_srv_ = create_service<anyplug_interfaces::srv::MovePtp>(
        "/arm/move_ptp",
        std::bind(&FlexivDriver::handleMovePTP, this,
                  std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        service_cbg_);
    move_j_srv_ = create_service<anyplug_interfaces::srv::MoveJ>(
        "/arm/move_j",
        std::bind(&FlexivDriver::handleMoveJ, this,
                  std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        service_cbg_);
    force_hybrid_srv_ = create_service<anyplug_interfaces::srv::ForceHybrid>(
        "/arm/force_hybrid",
        std::bind(&FlexivDriver::handleForceHybrid, this,
                  std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        service_cbg_);
    move_l_srv_ = create_service<anyplug_interfaces::srv::MoveL>(
        "/arm/move_l",
        std::bind(&FlexivDriver::handleMoveL, this,
                  std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        service_cbg_);
    move_l_with_force_srv_ = create_service<anyplug_interfaces::srv::MoveLWithForce>(
        "/arm/move_l_with_force",
        std::bind(&FlexivDriver::handleMoveLWithForce, this,
                  std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        service_cbg_);
    move_ptp_with_force_srv_ = create_service<anyplug_interfaces::srv::MovePtpWithForce>(
        "/arm/move_ptp_with_force",
        std::bind(&FlexivDriver::handleMovePtpWithForce, this,
                  std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        service_cbg_);
    search_hole_custom_srv_ = create_service<anyplug_interfaces::srv::SearchHole>(
        "/arm/search_hole_custom",
        std::bind(&FlexivDriver::handleSearchHoleCustom, this,
                  std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        service_cbg_);

    // 初始化无锁位姿队列（容量：4个Pose对象）
    unsigned long queue_size = 4 * sizeof(geometry_msgs::msg::Pose);
    if (!target_pose_queue_.init(queue_size))
    {
      throw std::runtime_error("无法初始化目标位姿队列");
    }
    RCLCPP_INFO(get_logger(), "无锁位姿队列初始化成功 (容量: %lu 字节)", queue_size);
    // 初始化无锁关节目标队列（容量：4 组 7 关节角，单位 rad）
    const unsigned long joint_queue_size =
        4 * flexiv::rdk::kSerialJointDoF * sizeof(double);
    if (!target_joint_queue_.init(joint_queue_size))
    {
      throw std::runtime_error("无法初始化目标关节队列");
    }
    RCLCPP_INFO(get_logger(), "无锁关节队列初始化成功 (容量: %lu 字节)",
                joint_queue_size);
  }

  ~FlexivDriver() override
  {
    enable_thread_stop_.store(true);
    stopTracking();
    if (enable_thread_.joinable())
    {
      enable_thread_.join();
    }
  }

private:
  void startAutoEnableLoop()
  {
    enable_thread_stop_.store(false);
    enable_thread_ = std::thread([this]() { autoEnableLoop(); });
  }

  void onEstopPressed()
  {
    stopTracking();
    tracking_initialized_ = false;
    joint_tracking_initialized_ = false;
    tracking_mode_.store(static_cast<int>(TrackingMode::kNone));
    if (current_mode_ != "estop")
    {
      current_mode_ = "estop";
    }
  }

  static const char *eventLevelName(flexiv::rdk::RobotEvent::Level level)
  {
    switch (level)
    {
      case flexiv::rdk::RobotEvent::INFO:
        return "INFO";
      case flexiv::rdk::RobotEvent::WARNING:
        return "WARN";
      case flexiv::rdk::RobotEvent::ERROR:
        return "ERROR";
      case flexiv::rdk::RobotEvent::CRITICAL:
        return "CRIT";
      default:
        return "?";
    }
  }

  static const char *opStatusName(flexiv::rdk::OperationalStatus status)
  {
    const auto index = static_cast<size_t>(status);
    if (index < flexiv::rdk::kOpStatusNames.size())
    {
      return flexiv::rdk::kOpStatusNames[index].c_str();
    }
    return "Unknown";
  }

  static std::string collapseWs(std::string text)
  {
    for (char &c : text)
    {
      if (c == '\n' || c == '\r' || c == '\t')
      {
        c = ' ';
      }
    }
    return text;
  }

  // 汇总当前 fault 等级 + 最近 WARN/ERROR/CRIT 事件（含 id / 描述 / 可能原因）。
  std::string describeCurrentFault()
  {
    std::string desc;
    try
    {
      const auto op_status = robot_->operational_status();
      desc += "op_status=";
      desc += opStatusName(op_status);
      desc += robot_->recovery() ? " recovery=1" : " recovery=0";
      if (robot_->reduced())
      {
        desc += " reduced=1";
      }
      if (!robot_->estop_released())
      {
        desc += " estop=pressed";
      }

      const auto events = robot_->event_log();
      int shown = 0;
      constexpr int kMaxEvents = 3;
      for (int idx = static_cast<int>(events.size()) - 1;
           idx >= 0 && shown < kMaxEvents; --idx)
      {
        const auto &ev = events[static_cast<size_t>(idx)];
        if (ev.level == flexiv::rdk::RobotEvent::INFO ||
            ev.level == flexiv::rdk::RobotEvent::UNKNOWN)
        {
          continue;
        }
        desc += " | [";
        desc += eventLevelName(ev.level);
        desc += "] id=";
        desc += std::to_string(ev.id);
        if (!ev.description.empty())
        {
          desc += " ";
          desc += collapseWs(ev.description);
        }
        if (!ev.probable_causes.empty())
        {
          desc += " causes=";
          desc += collapseWs(ev.probable_causes);
        }
        if (!ev.recommended_actions.empty())
        {
          desc += " action=";
          desc += collapseWs(ev.recommended_actions);
        }
        ++shown;
      }
      if (shown == 0)
      {
        desc += " | 无 WARN/ERROR/CRIT 事件记录";
      }
    }
    catch (const std::exception &e)
    {
      if (!desc.empty())
      {
        desc += " | ";
      }
      desc += "读取 fault 详情失败: ";
      desc += e.what();
    }
    return desc;
  }

  // 后台使能：急停按下只等待，不 throw、不退出进程；松开后 ClearFault + Enable。
  // 外接安全停不会让 estop_released() 变 false，期间发出的 Enable() 会被控制器丢掉。
  // 状态停在 NOT_ENABLED 时短间隔重发；已经进入 RELEASING_BRAKE 则只等待，避免打断松抱闸。
  void autoEnableLoop()
  {
    bool logged_waiting_estop = false;
    while (!enable_thread_stop_.load() && rclcpp::ok())
    {
      try
      {
        if (!robot_->connected())
        {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                               "RDK 未连接，等待重连...");
          std::this_thread::sleep_for(std::chrono::milliseconds(500));
          continue;
        }

        if (hold_disabled_.load())
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(200));
          continue;
        }

        if (!robot_->estop_released())
        {
          if (!logged_waiting_estop)
          {
            RCLCPP_WARN(get_logger(),
                        "急停按下，驱动保持运行并等待松开后自动使能");
            logged_waiting_estop = true;
          }
          onEstopPressed();
          std::this_thread::sleep_for(std::chrono::milliseconds(200));
          continue;
        }

        if (logged_waiting_estop)
        {
          RCLCPP_INFO(get_logger(), "急停已松开，开始使能机器人");
          logged_waiting_estop = false;
        }

        if (robot_->operational())
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(200));
          continue;
        }

        if (robot_->fault())
        {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                               "机器人有 fault，尝试清除... %s",
                               describeCurrentFault().c_str());
          if (!robot_->ClearFault(3))
          {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000,
                "清除 fault 未成功，稍后重试（节点保持运行）");
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            continue;
          }
        }

        if (enable_thread_stop_.load() || !rclcpp::ok() ||
            !robot_->estop_released())
        {
          continue;
        }

        RCLCPP_INFO(get_logger(), "使能机器人...");
        auto last_enable_at = std::chrono::steady_clock::now();
        robot_->Enable();

        bool became_operational = false;
        // 正常松抱闸约 5.6s，且这段时间状态是 RELEASING_BRAKE。
        // 超过 1s 仍停在 NOT_ENABLED，说明这次 Enable 没被执行（外接安全停仍按下）。
        constexpr auto kIgnoredEnableRetry = std::chrono::seconds(1);
        constexpr auto kReleasingBrakeTimeout = std::chrono::seconds(12);
        std::optional<std::chrono::steady_clock::time_point> releasing_since;

        while (!enable_thread_stop_.load() && rclcpp::ok())
        {
          if (!robot_->connected() || !robot_->estop_released())
          {
            break;
          }
          if (robot_->operational())
          {
            became_operational = true;
            break;
          }

          const auto status = robot_->operational_status();
          if (status == flexiv::rdk::OperationalStatus::MINOR_FAULT ||
              status == flexiv::rdk::OperationalStatus::CRITICAL_FAULT)
          {
            break;
          }

          const auto now = std::chrono::steady_clock::now();
          if (status == flexiv::rdk::OperationalStatus::RELEASING_BRAKE)
          {
            if (!releasing_since.has_value())
            {
              releasing_since = now;
            }
            else if (now - *releasing_since >= kReleasingBrakeTimeout)
            {
              RCLCPP_WARN(get_logger(), "松抱闸超时，重新使能");
              last_enable_at = now;
              releasing_since.reset();
              robot_->Enable();
            }
          }
          else if (status == flexiv::rdk::OperationalStatus::NOT_ENABLED ||
                   status == flexiv::rdk::OperationalStatus::UNKNOWN)
          {
            releasing_since.reset();
            if (now - last_enable_at >= kIgnoredEnableRetry)
            {
              RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                                   "使能未被执行(op_status=%s)，重新发送",
                                   opStatusName(status));
              last_enable_at = now;
              robot_->Enable();
            }
          }
          else
          {
            releasing_since.reset();
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "机器人尚未可操作(op_status=%s)，继续等待",
                                 opStatusName(status));
          }

          std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }

        if (became_operational)
        {
          current_mode_ = "idle";
          RCLCPP_INFO(get_logger(), "机器人已进入可操作状态");
        }
      }
      catch (const std::exception &e)
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "自动使能异常: %s（节点保持运行）", e.what());
        std::this_thread::sleep_for(std::chrono::seconds(1));
      }
    }
  }

  builtin_interfaces::msg::Time toMsgTime(const rclcpp::Time &now)
  {
    builtin_interfaces::msg::Time msg;
    int64_t ns = now.nanoseconds();
    msg.sec = static_cast<int32_t>(ns / 1000000000);
    msg.nanosec = static_cast<uint32_t>(ns % 1000000000);
    return msg;
  }

  void publishFeedback()
  {
    try
    {
      if (!robot_->estop_released())
      {
        onEstopPressed();
      }
      auto states = robot_->states();
      auto joint_msg = anyplug_interfaces::msg::FlexivJointState();
      auto now = get_clock()->now();
      joint_msg.header.stamp = toMsgTime(now);
      joint_msg.position.assign(states.q.begin(), states.q.end());
      joint_msg.velocity.assign(states.dq.begin(), states.dq.end());
      joint_msg.effort.assign(states.tau.begin(), states.tau.end());
      joint_msg.effort_external.assign(states.tau_ext.begin(),
                                       states.tau_ext.end());
      joint_pub_->publish(joint_msg);

      auto tcp_msg = anyplug_interfaces::msg::FlexivTcpState();
      tcp_msg.header.stamp = toMsgTime(now);
      tcp_msg.pose = poseFromTcp(states.tcp_pose);
      tcp_msg.twist = twistFromTcp(states.tcp_vel);
      tcp_msg.wrench_world = states.ext_wrench_in_world;
      tcp_msg.wrench_tcp = states.ext_wrench_in_tcp;
      tcp_pub_->publish(tcp_msg);

      geometry_msgs::msg::PoseStamped flange_msg;
      flange_msg.header.stamp = joint_msg.header.stamp;
      flange_msg.header.frame_id = "world";
      flange_msg.pose = poseFromTcp(states.flange_pose);
      flange_pub_->publish(flange_msg);

      checkWorkspaceGuard(states);
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                            "反馈发布异常: %s", e.what());
    }
  }

  void publishIoState()
  {
    if (!rob_io_state_pub_ || !robot_ || !robot_safety_)
    {
      return;
    }
    try
    {
      auto rob_io_stat = anyplug_interfaces::msg::FlexivState();
      rob_io_stat.head.stamp = this->now();
      rob_io_stat.is_estop = !robot_->estop_released();
      if (rob_io_stat.is_estop)
      {
        onEstopPressed();
      }
      auto safety_inputs = robot_safety_->safety_inputs();
      for (size_t i = 0; i < safety_inputs.size(); i++)
      {
        if (i > rob_io_stat.safety_inputs.size())
          break;
        rob_io_stat.safety_inputs[i] = safety_inputs[i];
      }

      rob_io_stat.is_enable = robot_->operational();
      auto di = robot_->digital_inputs();
      for (size_t i = 0; i < di.size(); i++)
      {
        if (i > rob_io_stat.digital_inputs.size())
          break;
        rob_io_stat.digital_inputs[i] = di[i];
      }

      rob_io_state_pub_->publish(rob_io_stat);
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                            "IO状态发布异常: %s", e.what());
    }
  }

  bool isTcpInsideWorkspace(
      const std::array<double, flexiv::rdk::kPoseSize> &tcp_pose) const
  {
    for (size_t i = 0; i < 3; ++i)
    {
      if (tcp_pose[i] < workspace_guard_min_xyz_[i] ||
          tcp_pose[i] > workspace_guard_max_xyz_[i])
      {
        return false;
      }
    }
    return true;
  }

  void resetWorkspaceGuardState()
  {
    workspace_guard_violation_count_ = 0;
    workspace_guard_triggered_.store(false);
  }

  template <typename StatesT>
  void checkWorkspaceGuard(const StatesT &states)
  {
    if (!workspace_guard_enabled_ || current_mode_ == "free_drive")
    {
      return;
    }
    if (isTcpInsideWorkspace(states.tcp_pose))
    {
      resetWorkspaceGuardState();
      return;
    }

    const int threshold = std::max(1, workspace_guard_violation_consecutive_);
    workspace_guard_violation_count_ += 1;
    if (workspace_guard_violation_count_ < threshold)
    {
      return;
    }
    if (workspace_guard_triggered_.exchange(true))
    {
      return;
    }

    stopTracking();
    current_mode_ = "stopped";
    RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "workspace guard triggered: tcp xyz=(%.4f, %.4f, %.4f), min=(%.4f, %.4f, %.4f), max=(%.4f, %.4f, %.4f)",
        states.tcp_pose[0], states.tcp_pose[1], states.tcp_pose[2],
        workspace_guard_min_xyz_[0], workspace_guard_min_xyz_[1],
        workspace_guard_min_xyz_[2], workspace_guard_max_xyz_[0],
        workspace_guard_max_xyz_[1], workspace_guard_max_xyz_[2]);
    try
    {
      robot_->Stop();
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR(get_logger(), "workspace guard Stop 失败: %s", e.what());
    }
  }

  void publishMode()
  {
    if (!mode_pub_)
    {
      return;
    }
    std_msgs::msg::String msg;
    msg.data = current_mode_;
    mode_pub_->publish(msg);
  }

  void onTargetPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    // 无锁队列写入（生产者）
    const unsigned char *src = reinterpret_cast<const unsigned char *>(&msg->pose);
    unsigned long writeLength = sizeof(geometry_msgs::msg::Pose);
    if (target_pose_queue_.push(src, writeLength) == 0)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                           "目标位姿队列已满，数据被丢弃");
    }
  }

  void onTargetJoint(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    if (msg->position.size() < static_cast<size_t>(flexiv::rdk::kSerialJointDoF))
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                           "目标关节角数量不足 (需要 %zu)",
                           static_cast<size_t>(flexiv::rdk::kSerialJointDoF));
      return;
    }
    const unsigned char *src =
        reinterpret_cast<const unsigned char *>(msg->position.data());
    unsigned long writeLength =
        flexiv::rdk::kSerialJointDoF * sizeof(double);
    if (target_joint_queue_.push(src, writeLength) == 0)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                           "目标关节队列已满，数据被丢弃");
    }
  }

  void handlePrimitive(
      const std::shared_ptr<
          anyplug_interfaces::srv::ExecutePrimitive::Request>
          request,
      std::shared_ptr<anyplug_interfaces::srv::ExecutePrimitive::Response>
          response)
  {
    try
    {
      std::unique_lock<std::mutex> lock(control_mutex_, std::try_to_lock);
      if (!lock.owns_lock())
      {
        response->success = false;
        response->message = "服务忙，请稍后再试";
        return;
      }
      stopTracking();
      robot_->SwitchMode(flexiv::rdk::Mode::NRT_PRIMITIVE_EXECUTION);
      auto params = parseParams(request->params_yaml);
      CheckMotionStop();
      robot_->ExecutePrimitive(request->name, params);
      response->success = true;
      response->message = "primitive已发送";
      current_mode_ = "primitive_execution";
    }
    catch (const std::exception &e)
    {
      response->success = false;
      response->message = std::string("primitive执行失败: ") + e.what();
    }
  }

  void handlePlan(
      const std::shared_ptr<anyplug_interfaces::srv::ExecutePlan::Request>
          request,
      std::shared_ptr<anyplug_interfaces::srv::ExecutePlan::Response>
          response)
  {
    try
    {
      std::unique_lock<std::mutex> lock(control_mutex_, std::try_to_lock);
      if (!lock.owns_lock())
      {
        response->success = false;
        response->message = "服务忙，请稍后再试";
        return;
      }
      stopTracking();
      robot_->SwitchMode(flexiv::rdk::Mode::NRT_PLAN_EXECUTION);
      if (request->use_index)
      {
        robot_->ExecutePlan(request->index, request->keep_running);
      }
      else
      {
        robot_->ExecutePlan(request->name, request->keep_running);
      }
      response->success = true;
      response->message = "plan已发送";
      current_mode_ = "plan_execution";
    }
    catch (const std::exception &e)
    {
      response->success = false;
      response->message = std::string("plan执行失败: ") + e.what();
    }
  }

  void handleEnableTracking(
      const std::shared_ptr<
          anyplug_interfaces::srv::EnableCartTracking::Request>
          request,
      std::shared_ptr<anyplug_interfaces::srv::EnableCartTracking::Response>
          response)
  {
    try
    {
      std::unique_lock<std::mutex> lock(control_mutex_, std::try_to_lock);
      if (!lock.owns_lock())
      {
        response->success = false;
        response->message = "服务忙，请稍后再试";
        return;
      }
      robot_->SwitchMode(flexiv::rdk::Mode::NRT_PRIMITIVE_EXECUTION);
      CheckMotionStop();
      robot_->ExecutePrimitive("Stop", {});
      while (robot_->busy())
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }

      stopTracking();
      robot_->SwitchMode(flexiv::rdk::Mode::RT_CARTESIAN_MOTION_FORCE);
      robot_->SetForceControlAxis(std::array<bool, flexiv::rdk::kCartDoF>{
          false, false, false, false, false, false});

      std::array<double, flexiv::rdk::kCartDoF> stiffness =
          toArray(request->stiffness);
      std::array<double, flexiv::rdk::kCartDoF> max_wrench =
          toArray(request->max_contact_wrench);
      if (isAllZero(stiffness))
      {
        // 与 README 笛卡尔追踪示例一致: [线刚度 xyz, 角刚度 Rxyz] (N/m, Nm/rad)
        stiffness = {5000.0, 5000.0, 5000.0, 500.0, 500.0, 500.0};
      }
      if (isAllZero(max_wrench))
      {
        // 与 README 示例一致: 最大接触力/力矩 (N, Nm)
        max_wrench = {40.0, 20.0, 20.0, 6.0, 6.0, 6.0};
      }
      robot_->SetCartesianImpedance(stiffness);
      robot_->SetMaxContactWrench(max_wrench);

      if (request->max_linear_vel > 0.0)
      {
        tracking_limits_.max_linear_vel = request->max_linear_vel;
      }
      else
      {
        tracking_limits_.max_linear_vel =
            get_parameter("tracking_max_linear_vel").as_double();
      }
      if (request->max_angular_vel > 0.0)
      {
        tracking_limits_.max_angular_vel = request->max_angular_vel;
      }
      else
      {
        tracking_limits_.max_angular_vel =
            get_parameter("tracking_max_angular_vel").as_double();
      }
      if (request->max_linear_acc > 0.0)
      {
        tracking_limits_.max_linear_acc = request->max_linear_acc;
      }
      else
      {
        tracking_limits_.max_linear_acc =
            get_parameter("tracking_max_linear_acc").as_double();
      }
      if (request->max_angular_acc > 0.0)
      {
        tracking_limits_.max_angular_acc = request->max_angular_acc;
      }
      else
      {
        tracking_limits_.max_angular_acc =
            get_parameter("tracking_max_angular_acc").as_double();
      }

      // 清空队列中的旧目标位姿
      target_pose_queue_.reset();

      resetWorkspaceGuardState();
      tracking_initialized_ = false;
      tracking_mode_.store(static_cast<int>(TrackingMode::kCartesian));
      current_mode_ = "cartesian_tracking";
      startTracking();
      response->success = true;
      response->message = "已进入cartesian impedance pose tracking模式";
      publishMode();
    }
    catch (const std::exception &e)
    {
      response->success = false;
      response->message = std::string("启用追踪失败: ") + e.what();
    }
  }

  void handleEnableJointTracking(
      const std::shared_ptr<
          anyplug_interfaces::srv::EnableJointTracking::Request>
          request,
      std::shared_ptr<
          anyplug_interfaces::srv::EnableJointTracking::Response>
          response)
  {
    try
    {
      std::unique_lock<std::mutex> lock(control_mutex_, std::try_to_lock);
      if (!lock.owns_lock())
      {
        response->success = false;
        response->message = "服务忙，请稍后再试";
        return;
      }
      robot_->SwitchMode(flexiv::rdk::Mode::NRT_PRIMITIVE_EXECUTION);
      CheckMotionStop();
      robot_->ExecutePrimitive("Stop", {});

      while (robot_->busy())
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      stopTracking();

      robot_->SwitchMode(flexiv::rdk::Mode::RT_JOINT_IMPEDANCE);

      std::vector<double> k_q(flexiv::rdk::kSerialJointDoF, 0.0);
      std::vector<double> z_q;
      if (request->use_default_joint_impedance) {
        k_q = get_parameter("joint_impedance_default_Kq").as_double_array();
        z_q = get_parameter("joint_impedance_default_Zq").as_double_array();
      } else {
        for (size_t i = 0; i < flexiv::rdk::kSerialJointDoF; ++i) {
          k_q[i] = request->joint_stiffness[i];
        }
        bool any_z = false;
        for (size_t i = 0; i < flexiv::rdk::kSerialJointDoF; ++i) {
          if (request->joint_damping_ratio[i] > 0.0) {
            any_z = true;
            break;
          }
        }
        if (any_z) {
          z_q.resize(flexiv::rdk::kSerialJointDoF);
          for (size_t i = 0; i < flexiv::rdk::kSerialJointDoF; ++i) {
            z_q[i] = request->joint_damping_ratio[i];
          }
        }
      }
      if (k_q.size() != flexiv::rdk::kSerialJointDoF) {
        throw std::runtime_error("joint K_q 长度须为 " +
                                 std::to_string(flexiv::rdk::kSerialJointDoF));
      }
      if (z_q.size() == flexiv::rdk::kSerialJointDoF) {
        robot_->SetJointImpedance(k_q, z_q);
      } else {
        robot_->SetJointImpedance(k_q);
      }

      bool any_tau = false;
      std::vector<double> max_tau(flexiv::rdk::kSerialJointDoF);
      for (size_t i = 0; i < flexiv::rdk::kSerialJointDoF; ++i) {
        max_tau[i] = request->max_contact_torque[i];
        if (max_tau[i] > 0.0) {
          any_tau = true;
        }
      }
      if (any_tau) {
        robot_->SetMaxContactTorque(max_tau);
      }

      if (request->max_joint_vel > 0.0)
      {
        joint_limits_.max_vel = request->max_joint_vel;
      }
      else
      {
        joint_limits_.max_vel =
            get_parameter("tracking_max_joint_vel").as_double();
      }
      if (request->max_joint_acc > 0.0)
      {
        joint_limits_.max_acc = request->max_joint_acc;
      }
      else
      {
        joint_limits_.max_acc =
            get_parameter("tracking_max_joint_acc").as_double();
      }
      // 避免为 0 导致除零或不动
      if (joint_limits_.max_vel <= 0.0)
      {
        joint_limits_.max_vel = kDefaultMaxJointVel;
      }
      if (joint_limits_.max_acc <= 0.0)
      {
        joint_limits_.max_acc = kDefaultMaxJointAcc;
      }
      double jerk = get_parameter("tracking_max_joint_jerk").as_double();
      if (jerk <= 0.0) {
        jerk = kDefaultMaxJointJerk;
      }
      const double jerk_per_acc =
          get_parameter("joint_tracking_jerk_per_acc").as_double();
      if (jerk_per_acc > 0.0) {
        jerk = std::max(jerk, jerk_per_acc * joint_limits_.max_acc);
      }
      joint_limits_.max_jerk = jerk;
      joint_stream_zero_velocity_ =
          get_parameter("joint_tracking_stream_zero_velocity").as_bool();
      joint_use_ruckig_ = get_parameter("joint_tracking_use_ruckig").as_bool();
      if (joint_use_ruckig_) {
        const double tr = get_parameter("tracking_rate").as_double();
        const double period = 1.0 / std::max(tr, 1.0);
        joint_ruckig_.emplace(period);
        joint_ruckig_->reset();
        joint_ruckig_need_input_seed_ = true;
      } else {
        joint_ruckig_.reset();
      }

      resetWorkspaceGuardState();
      joint_tracking_initialized_ = false;
      tracking_mode_.store(static_cast<int>(TrackingMode::kJoint));
      startTracking();
      current_mode_ = "joint_impedance_tracking";
      response->success = true;
      response->message =
          "已进入实时关节阻抗跟踪（RT_JOINT_IMPEDANCE + StreamJointPosition）";
    } catch (const std::exception &e) {
      response->success = false;
      response->message = std::string("启用关节跟踪失败: ") + e.what();
    }
  }

  void handleEnableFreeDrive(
      const std::shared_ptr<anyplug_interfaces::srv::EnableFreeDrive::Request>
          request,
      std::shared_ptr<anyplug_interfaces::srv::EnableFreeDrive::Response>
          response)
  {
    (void)request;
    try
    {
      std::unique_lock<std::mutex> lock(control_mutex_, std::try_to_lock);
      if (!lock.owns_lock())
      {
        response->success = false;
        response->message = "服务忙，请稍后再试";
        return;
      }

      stopTracking();
      resetWorkspaceGuardState();
      current_mode_ = "free_drive";
      robot_->SwitchMode(flexiv::rdk::Mode::NRT_PLAN_EXECUTION);
      robot_->ExecutePlan("PLAN-FloatingSoft", false);

      current_mode_ = "free_drive";
      response->success = true;
      response->message = "已进入自由拖拽模式（PLAN-FloatingSoft）";
      RCLCPP_INFO(get_logger(), "机器人已进入自由拖拽模式，可以手动拖动");
    }
    catch (const std::exception &e)
    {
      response->success = false;
      response->message = std::string("进入自由拖拽失败: ") + e.what();
    }
  }

  void handleSetCartesianImpedance(
      const std::shared_ptr<
          anyplug_interfaces::srv::SetCartesianImpedance::Request>
          request,
      std::shared_ptr<
          anyplug_interfaces::srv::SetCartesianImpedance::Response>
          response)
  {
    try
    {
      std::unique_lock<std::mutex> lock(control_mutex_, std::try_to_lock);
      if (!lock.owns_lock())
      {
        response->success = false;
        response->message = "服务忙，请稍后再试";
        return;
      }

      robot_->SetCartesianImpedance(toArray(request->stiffness));
      robot_->SetMaxContactWrench(toArray(request->max_contact_wrench));

      response->success = true;
      response->message = "笛卡尔阻抗参数已更新";
      RCLCPP_INFO(get_logger(),
                  "笛卡尔阻抗参数已更新:\n"
                  "  Stiffness: [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f]\n"
                  "  Max Contact Wrench: [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f]",
                  request->stiffness[0], request->stiffness[1],
                  request->stiffness[2], request->stiffness[3],
                  request->stiffness[4], request->stiffness[5],
                  request->max_contact_wrench[0], request->max_contact_wrench[1],
                  request->max_contact_wrench[2], request->max_contact_wrench[3],
                  request->max_contact_wrench[4],
                  request->max_contact_wrench[5]);
    }
    catch (const std::exception &e)
    {
      response->success = false;
      response->message = std::string("设置阻抗参数失败: ") + e.what();
    }
  }

  void handleStop(
      const std::shared_ptr<anyplug_interfaces::srv::StopRobot::Request>
          request,
      std::shared_ptr<anyplug_interfaces::srv::StopRobot::Response>
          response)
  {
    (void)request;
    stop_requested_ = true;
    try
    {
      stopTracking();
      robot_->Stop();
      // 等待运动回调检测停止标志退出，避免其再次下发运动。
      std::lock_guard<std::mutex> lock(control_mutex_);
      resetWorkspaceGuardState();
      robot_->Stop();
      response->success = true;
      response->message = "机器人已停止";
      current_mode_ = "stopped";
    }
    catch (const std::exception &e)
    {
      response->success = false;
      response->message = std::string("停止失败: ") + e.what();
    }
    stop_requested_ = false;
  }

  rclcpp::CallbackGroup::SharedPtr stop_cbg_;
  std::atomic_bool stop_requested_{false};

  void CheckMotionStop() const
  {
    if (stop_requested_) throw std::runtime_error("运动被 stop_robot 中断");
  }

  /**
   * @brief 清除机器人 fault（对应 basics2_clear_fault）
   * 服务名: clear_fault
   */
  void handleClearFault(
      const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    try
    {
      if (!robot_->fault())
      {
        response->success = true;
        response->message = "机器人无 fault，无需清除";
        RCLCPP_INFO(get_logger(), "[clear_fault] 机器人无 fault");
        return;
      }
      RCLCPP_WARN(get_logger(), "[clear_fault] 检测到 fault，尝试清除... %s",
                  describeCurrentFault().c_str());
      if (!robot_->ClearFault())
      {
        response->success = false;
        response->message = "fault 无法清除，请检查机器人状态";
        RCLCPP_ERROR(get_logger(), "[clear_fault] fault 无法清除");
        return;
      }
      response->success = true;
      response->message = "fault 已成功清除";
      RCLCPP_INFO(get_logger(), "[clear_fault] fault 已清除");
    }
    catch (const std::exception &e)
    {
      response->success = false;
      response->message = std::string("清除 fault 异常: ") + e.what();
      RCLCPP_ERROR(get_logger(), "[clear_fault] 异常: %s", e.what());
    }
  }

  /**
   * @brief 清零力/力矩传感器（对应 basics5_zero_force_torque_sensors）
   * 服务名: zero_force_torque_sensors
   * 注意：执行期间机器人末端不能接触任何物体，否则清零结果不准确。
   */
  void handleZeroFTSensors(
      const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    try
    {
      // 若有 fault 先尝试清除
      if (robot_->fault())
      {
        RCLCPP_WARN(get_logger(), "[zero_ft] 检测到 fault，尝试清除... %s",
                    describeCurrentFault().c_str());
        if (!robot_->ClearFault())
        {
          response->success = false;
          response->message = "存在 fault 且无法清除，请先处理 fault";
          return;
        }
      }

      // 确保机器人已使能且可操作
      if (!robot_->operational())
      {
        RCLCPP_INFO(get_logger(), "[zero_ft] 机器人未进入可操作状态，等待...");
        robot_->Enable();
        const int kMaxWaitSec = 30;
        for (int i = 0; i < kMaxWaitSec * 2 && !robot_->operational(); ++i)
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
        if (!robot_->operational())
        {
          response->success = false;
          response->message = "等待机器人可操作超时，清零传感器失败";
          return;
        }
      }

      stopTracking();
      RCLCPP_WARN(get_logger(),
                  "[zero_ft] 正在清零力/力矩传感器，请确保末端不接触任何物体！");

      const auto states_before = robot_->states();
      RCLCPP_INFO(get_logger(),
                  "[zero_ft] 清零前 TCP world wrench: %s N-Nm",
                  flexiv::rdk::utility::Arr2Str(states_before.ext_wrench_in_world).c_str());

      robot_->SwitchMode(flexiv::rdk::Mode::NRT_PRIMITIVE_EXECUTION);
      current_mode_ = "primitive_execution";
      publishMode();
      CheckMotionStop();
      robot_->ExecutePrimitive("ZeroFTSensor", {});

      // 等待 ZeroFTSensor 完成
        const int timeout_ms = 5000;
        int waited_ms = 0;
        bool zero_completed = false;
        
        while (waited_ms < timeout_ms) {
            auto pt_states = robot_->primitive_states();
            auto it = pt_states.find("terminated");
            if (it != pt_states.end() && std::holds_alternative<int>(it->second) && std::get<int>(it->second) == 1) {
                RCLCPP_INFO(get_logger(), "外力清零完成");
                zero_completed = true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            waited_ms += 100;
        }

      response->success = zero_completed;
      response->message = "力/力矩传感器清零完成";
      current_mode_ = "primitive_execution";
      publishMode();
    }
    catch (const std::exception &e)
    {
      response->success = false;
      response->message = std::string("清零力矩传感器异常: ") + e.what();
      RCLCPP_ERROR(get_logger(), "[zero_ft] 异常: %s", e.what());
    }
  }

  /**
   * @brief 手臂超限后自动恢复（对应 basics7_auto_recovery）
   * 服务名: auto_recovery
   * 若机器人处于 recovery 状态，受限关节将自动运动回到允许范围内。
   */
  void handleAutoRecovery(
      const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    try
    {
      RCLCPP_INFO(get_logger(), "[auto_recovery] 使能机器人...");
      robot_->Enable();

      // recovery 状态下无法通过 operational() 判断使能完成，固定等待足够时间
      std::this_thread::sleep_for(std::chrono::seconds(8));

      if (!robot_->recovery())
      {
        response->success = true;
        response->message = "机器人不在 recovery 状态，无需执行自动恢复";
        RCLCPP_INFO(get_logger(), "[auto_recovery] 非 recovery 状态，无需操作");
        return;
      }

      RCLCPP_INFO(get_logger(), "[auto_recovery] 检测到 recovery 状态，执行自动恢复...");
      robot_->RunAutoRecovery();

      response->success = true;
      response->message = "自动恢复执行完成，超限关节已移回允许范围";
      RCLCPP_INFO(get_logger(), "[auto_recovery] 自动恢复完成");
    }
    catch (const std::exception &e)
    {
      response->success = false;
      response->message = std::string("自动恢复异常: ") + e.what();
      RCLCPP_ERROR(get_logger(), "[auto_recovery] 异常: %s", e.what());
    }
  }

  void handleEnable(
      const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    try
    {
      std::lock_guard<std::mutex> lock(control_mutex_);
      if (!robot_ || !robot_->connected())
      {
        response->success = false;
        response->message = "Robot is not connected";
        return;
      }
      if (!robot_->estop_released())
      {
        response->success = false;
        response->message = "E-stop is pressed. Release it before enabling.";
        return;
      }
      hold_disabled_.store(false);
      if (robot_->operational())
      {
        response->success = true;
        response->message = "Robot is already enabled";
        return;
      }
      if (robot_->fault())
      {
        RCLCPP_WARN(get_logger(), "[enable] 检测到 fault，尝试清除... %s",
                    describeCurrentFault().c_str());
        if (!robot_->ClearFault())
        {
          response->success = false;
          response->message = "Fault could not be cleared";
          return;
        }
      }

      RCLCPP_INFO(get_logger(), "[enable] 使能机器人...");
      robot_->Enable();
      const auto deadline =
          std::chrono::steady_clock::now() + std::chrono::seconds(15);
      auto last_enable_at = std::chrono::steady_clock::now();
      while (std::chrono::steady_clock::now() < deadline && rclcpp::ok())
      {
        if (!robot_->connected() || !robot_->estop_released())
        {
          response->success = false;
          response->message =
              "Enable interrupted: robot disconnected or E-stop pressed";
          return;
        }
        if (robot_->operational())
        {
          current_mode_ = "idle";
          response->success = true;
          response->message = "Robot enabled";
          RCLCPP_INFO(get_logger(), "[enable] 机器人已进入可操作状态");
          return;
        }
        const auto status = robot_->operational_status();
        if (status == flexiv::rdk::OperationalStatus::MINOR_FAULT ||
            status == flexiv::rdk::OperationalStatus::CRITICAL_FAULT)
        {
          response->success = false;
          response->message =
              std::string("Enable stopped by fault: ") + opStatusName(status);
          return;
        }
        if ((status == flexiv::rdk::OperationalStatus::NOT_ENABLED ||
             status == flexiv::rdk::OperationalStatus::UNKNOWN) &&
            std::chrono::steady_clock::now() - last_enable_at >=
                std::chrono::seconds(1))
        {
          last_enable_at = std::chrono::steady_clock::now();
          robot_->Enable();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
      }
      response->success = false;
      response->message = "Timed out waiting for the robot to become operational";
    }
    catch (const std::exception &e)
    {
      response->success = false;
      response->message = std::string("Enable failed: ") + e.what();
      RCLCPP_ERROR(get_logger(), "[enable] 异常: %s", e.what());
    }
  }

  void handleDisable(
      const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    try
    {
      std::lock_guard<std::mutex> lock(control_mutex_);
      stopTracking();
      robot_->Stop();
      if (!robot_->operational())
      {
        hold_disabled_.store(true);
        response->success = true;
        response->message = "Robot is already disabled";
        return;
      }
      try
      {
        robot_->Brake(true);
      }
      catch (const std::logic_error &e)
      {
        response->success = false;
        response->message =
            std::string("Robot stopped, but this RDK cannot servo-off this model: ") +
            e.what();
        RCLCPP_WARN(get_logger(), "[disable] %s", response->message.c_str());
        return;
      }
      const auto deadline =
          std::chrono::steady_clock::now() + std::chrono::seconds(8);
      while (std::chrono::steady_clock::now() < deadline && robot_->operational())
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
      if (robot_->operational())
      {
        response->success = false;
        response->message = "Timed out waiting for the robot to disable";
        return;
      }
      hold_disabled_.store(true);
      current_mode_ = "stopped";
      response->success = true;
      response->message = "Robot disabled";
      RCLCPP_INFO(get_logger(), "[disable] 机器人已去使能");
    }
    catch (const std::exception &e)
    {
      response->success = false;
      response->message = std::string("Disable failed: ") + e.what();
      RCLCPP_ERROR(get_logger(), "[disable] 异常: %s", e.what());
    }
  }

  /**
   * @brief 手臂综合自检服务（对应 SelfTest.srv）
   * 服务名: self_test
   * request.type:
   *   0 = 基础状态检查（是否就绪可操作，给出不就绪的明确原因）
   *   1 = 详细检查（在基础检查基础上附加最近事件日志）
   */
  void handleSelfTest(
      const std::shared_ptr<anyplug_interfaces::srv::SelfTest::Request> request,
      std::shared_ptr<anyplug_interfaces::srv::SelfTest::Response> response)
  {
    try
    {
      // ---- 1. 获取运行状态 ----
      const bool is_operational  = robot_->operational();
      const bool has_fault       = robot_->fault();
      const bool estop_released  = robot_->estop_released();
      const bool in_recovery     = robot_->recovery();
      const bool in_reduced      = robot_->reduced();
      const auto op_status       = robot_->operational_status();

      // ---- 2. 构建状态描述字符串 ----
      // 使用 RDK 内建映射将枚举转为可读文字
      std::string status_str = opStatusName(op_status);

      std::string detail;
      if (is_operational) {
        detail = "手臂状态正常，已就绪可操作";
      } else {
        // 按优先级逐项给出具体原因
        detail = "手臂未就绪，原因: ";
        switch (op_status) {
          case flexiv::rdk::OperationalStatus::ESTOP_NOT_RELEASED:
            detail += "急停（E-Stop）未松开，请松开急停按钮后重试";
            break;
          case flexiv::rdk::OperationalStatus::NOT_ENABLED:
            detail += "机器人尚未使能，请调用 /clear_fault 后再使能";
            break;
          case flexiv::rdk::OperationalStatus::BOOTING:
            detail += "系统正在启动中，请稍候";
            break;
          case flexiv::rdk::OperationalStatus::RELEASING_BRAKE:
            detail += "刹车正在释放中，请稍候";
            break;
          case flexiv::rdk::OperationalStatus::MINOR_FAULT:
            detail += "发生轻微故障（Minor Fault），可调用 clear_fault 服务尝试清除";
            break;
          case flexiv::rdk::OperationalStatus::CRITICAL_FAULT:
            detail += "发生严重故障（Critical Fault），可调用 clear_fault 服务尝试清除，必要时需重启";
            break;
          case flexiv::rdk::OperationalStatus::IN_REDUCED_STATE:
            detail += "机器人处于减速限制状态（Reduced State），安全输入触发或 TCP 穿越了安全平面";
            break;
          case flexiv::rdk::OperationalStatus::IN_RECOVERY_STATE:
            detail += "机器人处于关节超限恢复状态（Recovery State），请调用 auto_recovery 服务使关节回到允许范围";
            break;
          case flexiv::rdk::OperationalStatus::IN_MANUAL_MODE:
            detail += "控制器处于手动模式（Manual Mode），需切换为自动远程模式（Auto Remote）";
            break;
          case flexiv::rdk::OperationalStatus::IN_AUTO_MODE:
            detail += "控制器处于普通自动模式（Auto Mode），需切换为自动远程模式（Auto Remote）";
            break;
          default:
            detail += status_str;
            break;
        }

        // 补充附加状态说明
        if (!estop_released) {
          detail += "；急停按钮当前处于按下状态";
        }
        if (has_fault) {
          detail += "；当前存在 Fault";
        }
        if (in_recovery) {
          detail += "；关节超限（Recovery State），建议调用 auto_recovery";
        }
        if (in_reduced) {
          detail += "；当前处于 Reduced State（速度/力矩上限降低）";
        }
      }

      // ---- 3. type==1：附加最近事件日志（最多5条错误/警告事件）----
      if (request->type == 1) {
        auto events = robot_->event_log();
        if (!events.empty()) {
          detail += "\n--- 最近事件日志 ---";
          int shown = 0;
          // 从最新往旧遍历，优先展示 ERROR / CRITICAL
          for (int idx = static_cast<int>(events.size()) - 1;
               idx >= 0 && shown < 5; --idx) {
            const auto& ev = events[static_cast<size_t>(idx)];
            if (ev.level == flexiv::rdk::RobotEvent::INFO) {
              continue;  // 跳过纯信息事件，只保留警告/错误
            }
            std::string level_str;
            switch (ev.level) {
              case flexiv::rdk::RobotEvent::WARNING:  level_str = "[WARN] "; break;
              case flexiv::rdk::RobotEvent::ERROR:    level_str = "[ERROR]"; break;
              case flexiv::rdk::RobotEvent::CRITICAL: level_str = "[CRIT] "; break;
              default:                                level_str = "[?]    "; break;
            }
            detail += "\n" + level_str + " ID:" + std::to_string(ev.id) +
                      " " + ev.description;
            if (!ev.recommended_actions.empty()) {
              detail += "（建议: " + ev.recommended_actions + "）";
            }
            ++shown;
          }
          if (shown == 0) {
            detail += "\n  无警告/错误事件记录";
          }
        } else {
          detail += "\n--- 事件日志为空 ---";
        }
      }

      response->success = is_operational;
      response->message = detail;
      RCLCPP_INFO(get_logger(), "[self_test] %s | op_status=%s",
                  is_operational ? "READY" : "NOT READY", status_str.c_str());
    }
    catch (const std::exception& e)
    {
      response->success = false;
      response->message = std::string("自检异常: ") + e.what();
      RCLCPP_ERROR(get_logger(), "[self_test] 异常: %s", e.what());
    }
  }

  /**
   * @brief 笛卡尔空间点到点（MovePTP）运动服务
   * 服务名: move_ptp
   * 通过逆运动学以关节运动方式将 TCP 移动到目标笛卡尔位姿，不保证直线轨迹。
   * 阻塞直到 reachedTarget 或超时（最多 12 秒）。
   * 对应 Flexiv primitive: MovePTP
   */
  void handleMovePTP(
      const std::shared_ptr<anyplug_interfaces::srv::MovePtp::Request> request,
      std::shared_ptr<anyplug_interfaces::srv::MovePtp::Response> response)
  {
    try
    {
      std::unique_lock<std::mutex> lock(control_mutex_, std::try_to_lock);
      if (!lock.owns_lock())
      {
        response->success = false;
        response->message = "服务忙，请稍后再试";
        return;
      }

      stopTracking();
      robot_->SwitchMode(flexiv::rdk::Mode::NRT_PRIMITIVE_EXECUTION);

      // ---- 构建目标 Coord（世界坐标系，四元数转 Euler ZYX deg）----
      const auto& p = request->target_pose;
      Eigen::Quaterniond q_target(p.orientation.w, p.orientation.x,
                                   p.orientation.y, p.orientation.z);
      if (q_target.norm() < 1e-9)
      {
        response->success = false;
        response->message = "target_pose 姿态四元数无效（模接近0）";
        return;
      }
      q_target.normalize();

      // 四元数 → Euler ZYX (度)
      const auto euler_rad = flexiv::rdk::utility::Quat2EulerZYX(
          {q_target.w(), q_target.x(), q_target.y(), q_target.z()});
      const auto euler_deg = flexiv::rdk::utility::Rad2Deg(euler_rad);

      std::array<double, 3> pos = {p.position.x, p.position.y, p.position.z};
      std::array<double, 3> ori = {euler_deg[0], euler_deg[1], euler_deg[2]};
      std::array<std::string, 2> ref_frame = {"WORLD", "WORLD_ORIGIN"};

      flexiv::rdk::Coord target_coord(pos, ori, ref_frame);

      std::map<std::string, flexiv::rdk::FlexivDataTypes> params;
      params["target"] = target_coord;

      // ---- 关节速度等级 默认 20 ----
      int jnt_vel = request->jnt_vel_scale;
      if (jnt_vel <= 0 || jnt_vel > 100)
      {
        jnt_vel = 20;
      }
      params["jntVelScale"] = jnt_vel;

      // ---- 过渡区半径 默认 Z50 ----
      std::string zone = request->zone_radius;
      if (zone.empty())
      {
        zone = "Z50";
      }
      params["zoneRadius"] = zone;

      // ---- 目标点容差等级 默认 1 ----
      int toler = request->target_toler_level;
      if (toler < 0 || toler > 10)
      {
        toler = 1;
      }
      params["targetTolerLevel"] = toler;

      // ---- 是否启用固定关节参考位置 默认 false ----
      params["enableFixRefJntPos"] = static_cast<int>(request->enable_fix_ref_jnt_pos ? 1 : 0);

      // ---- 关节参考位置 默认 [0,-40,0,90,0,40,0] ----
      // 若用户未提供（全零），使用文档默认值
      const std::array<double, 7>& ref_deg = request->ref_jnt_pos_deg;
      bool ref_all_zero = true;
      for (double v : ref_deg)
      {
        if (std::abs(v) > 1e-9) { ref_all_zero = false; break; }
      }
      std::array<double, flexiv::rdk::kSerialJointDoF> ref_q_m{};
      if (ref_all_zero)
      {
        // 文档默认值
        const std::array<double, 7> kDefaultRef = {0.0, -40.0, 0.0, 90.0, 0.0, 40.0, 0.0};
        for (size_t i = 0; i < 7; ++i) ref_q_m[i] = kDefaultRef[i];
      }
      else
      {
        for (size_t i = 0; i < 7; ++i) ref_q_m[i] = ref_deg[i];
      }
      params["refJntPos"] = flexiv::rdk::JPos(ref_q_m);

      // ---- 关节加速度倍率 默认 1.0，范围 [1.0, 4.0] ----
      double acc_mult = request->jnt_acc_multiplier;
      if (acc_mult <= 0.0)
      {
        acc_mult = 1.0;
      }
      params["jntAccMultiplier"] = acc_mult;

      // ---- 中间路径点（可选）----
      if (!request->waypoints.empty())
      {
        std::vector<flexiv::rdk::Coord> waypoints;
        waypoints.reserve(request->waypoints.size());
        for (const auto& wp : request->waypoints)
        {
          Eigen::Quaterniond q_wp(wp.orientation.w, wp.orientation.x,
                                   wp.orientation.y, wp.orientation.z);
          if (q_wp.norm() < 1e-9) continue;  // 跳过无效路径点
          q_wp.normalize();
          const auto wp_euler_rad = flexiv::rdk::utility::Quat2EulerZYX(
              {q_wp.w(), q_wp.x(), q_wp.y(), q_wp.z()});
          const auto wp_euler_deg = flexiv::rdk::utility::Rad2Deg(wp_euler_rad);
          std::array<double, 3> wp_pos = {wp.position.x, wp.position.y, wp.position.z};
          std::array<double, 3> wp_ori = {wp_euler_deg[0], wp_euler_deg[1], wp_euler_deg[2]};
          waypoints.emplace_back(wp_pos, wp_ori, ref_frame);
        }
        if (!waypoints.empty())
        {
          params["waypoints"] = waypoints;
        }
      }

      // ---- 执行 primitive ----
      CheckMotionStop();
      robot_->ExecutePrimitive("MovePTP", params);
      current_mode_ = "move_ptp";
      RCLCPP_INFO(get_logger(), "[move_ptp] MovePTP 已发送，等待到位...");

      // ---- 等待 reachedTarget（最多 12 秒）----
      const int kTimeoutMs = 12000;
      int waited_ms = 0;
      constexpr int kPollMs = 100;
      bool reached = false;
      while (waited_ms < kTimeoutMs)
      {
        CheckMotionStop();
        std::this_thread::sleep_for(std::chrono::milliseconds(kPollMs));
        waited_ms += kPollMs;
        try
        {
          const auto pt_states = robot_->primitive_states();
          auto it = pt_states.find("reachedTarget");
          if (!pt_states.empty() &&
              it != pt_states.end() &&
              std::holds_alternative<int>(it->second) &&
              std::get<int>(it->second) == 1)
          {
            reached = true;
            break;
          }
        }
        catch (const std::exception& /*e*/)
        {
          // 状态读取偶发异常，继续等待
        }
      }

      if (reached)
      {
        response->success = true;
        response->message = "MovePTP 已到达目标位姿";
        RCLCPP_INFO(get_logger(), "[move_ptp] 到位");
      }
      else
      {
        response->success = false;
        response->message = "MovePTP 等待超时（12秒）";
        RCLCPP_WARN(get_logger(), "[move_ptp] 等待 reachedTarget 超时");
      }
      current_mode_ = "idle";
    }
    catch (const std::exception& e)
    {
      response->success = false;
      response->message = std::string("MovePTP 执行异常: ") + e.what();
      RCLCPP_ERROR(get_logger(), "[move_ptp] 异常: %s", e.what());
    }
  }

  void handleMoveJ(
      const std::shared_ptr<anyplug_interfaces::srv::MoveJ::Request> request,
      std::shared_ptr<anyplug_interfaces::srv::MoveJ::Response> response)
  {
    std::lock_guard<std::mutex> lk(control_mutex_);
    try
    {
      // 切换到 primitive 执行模式
      if (current_mode_ != "primitive_execution")
      {
        robot_->SwitchMode(flexiv::rdk::Mode::NRT_PRIMITIVE_EXECUTION);
        current_mode_ = "primitive_execution";
      }

      std::map<std::string, flexiv::rdk::FlexivDataTypes> params;

      // ---- 必填：目标关节位置 (deg) ----
      std::array<double, 7> target_deg;
      for (int i = 0; i < 7; ++i) target_deg[i] = request->target_jnt_pos_deg[i];
      params["target"] = flexiv::rdk::JPos(target_deg);

      // ---- 关节速度等级，默认 20 ----
      int vel_scale = request->jnt_vel_scale;
      if (vel_scale <= 0) vel_scale = 20;
      params["jntVelScale"] = vel_scale;

      // ---- 过渡区半径，默认 Z50 ----
      std::string zone = request->zone_radius;
      if (zone.empty()) zone = "Z50";
      params["zoneRadius"] = zone;

      // ---- 目标点容差等级 [0,10]，0=不检查到位；非法值回退为 1 ----
      int toler = request->target_toler_level;
      if (toler < 0 || toler > 10)
      {
        toler = 1;
      }
      params["targetTolerLevel"] = toler;

      // ---- 相对运动模式，默认 false ----
      params["enableRelativeMove"] = static_cast<int>(request->enable_relative_move ? 1 : 0);

      // ---- 关节加速度倍率，默认 1.0 ----
      double acc_mult = request->jnt_acc_multiplier;
      if (acc_mult <= 0.0) acc_mult = 1.0;
      params["jntAccMultiplier"] = acc_mult;

      // ---- 中间路径点（可选）----
      if (!request->waypoints_deg.empty() && request->waypoints_deg.size() % 7 == 0)
      {
        std::vector<flexiv::rdk::JPos> waypoints;
        for (size_t i = 0; i < request->waypoints_deg.size(); i += 7)
        {
          std::array<double, 7> wp_deg;
          for (int j = 0; j < 7; ++j) wp_deg[j] = request->waypoints_deg[i + j];
          waypoints.emplace_back(wp_deg);
        }
        params["waypoints"] = waypoints;
      }

      // ---- 执行 primitive ----
      CheckMotionStop();
      robot_->ExecutePrimitive("MoveJ", params);
      current_mode_ = "move_j";
      RCLCPP_INFO(get_logger(), "[move_j] MoveJ 已发送，等待到位...");

      // ---- 等待 reachedTarget（最多 12 秒）----
      const int kTimeoutMs = 12000;
      int waited_ms = 0;
      constexpr int kPollMs = 100;
      bool reached = false;
      while (waited_ms < kTimeoutMs)
      {
        CheckMotionStop();
        std::this_thread::sleep_for(std::chrono::milliseconds(kPollMs));
        waited_ms += kPollMs;
        try
        {
          const auto pt_states = robot_->primitive_states();
          auto it = pt_states.find("reachedTarget");
          if (!pt_states.empty() &&
              it != pt_states.end() &&
              std::holds_alternative<int>(it->second) &&
              std::get<int>(it->second) == 1)
          {
            reached = true;
            break;
          }
        }
        catch (const std::exception& /*e*/) {}
      }

      if (reached)
      {
        response->success = true;
        response->message = "MoveJ 已到达目标关节位置";
        RCLCPP_INFO(get_logger(), "[move_j] 到位");
      }
      else
      {
        response->success = false;
        response->message = "MoveJ 等待超时（" +
                            std::to_string(kTimeoutMs / 1000) + "秒）";
        RCLCPP_WARN(get_logger(), "[move_j] 等待 reachedTarget 超时（%d秒）",
                    kTimeoutMs / 1000);
      }
      current_mode_ = "idle";
    }
    catch (const std::exception& e)
    {
      response->success = false;
      response->message = std::string("MoveJ 执行异常: ") + e.what();
      RCLCPP_ERROR(get_logger(), "[move_j] 异常: %s", e.what());
    }
  }

  /**
   * @brief 直线运动 (MoveL) 服务
   *
   * 控制 TCP 沿直线移动至目标位姿，可带路点。
   * 对应 Flexiv primitive: MoveL
   *
   * 参数默认值（对齐文档）：
   *   vel              = 0.25 m/s
   *   acc              = 1.5  m/s^2
   *   angVel           = 150  deg/s
   *   jerk             = 50   m/s^3
   *   zoneRadius       = Z50
   *   targetTolerLevel = 3
   *   jntAccMultiplier = 1.0
   */
  void handleMoveL(
      const std::shared_ptr<anyplug_interfaces::srv::MoveL::Request> request,
      std::shared_ptr<anyplug_interfaces::srv::MoveL::Response> response)
  {
    std::lock_guard<std::mutex> lk(control_mutex_);
    try
    {
      // 切换到 primitive 执行模式
      if (current_mode_ != "primitive_execution")
      {
        robot_->SwitchMode(flexiv::rdk::Mode::NRT_PRIMITIVE_EXECUTION);
        current_mode_ = "primitive_execution";
      }

      std::map<std::string, flexiv::rdk::FlexivDataTypes> params;

      // ---- 必填：目标 TCP 位姿 → Flexiv Coord（世界坐标系位置 m，姿态 deg ZYX）----
      Eigen::Quaterniond q_target(
          request->target_pose.orientation.w, request->target_pose.orientation.x,
          request->target_pose.orientation.y, request->target_pose.orientation.z);
      if (q_target.norm() < 1e-9)
        throw std::runtime_error("MoveL target_pose quaternion is zero");
      q_target.normalize();
      const auto euler_rad = flexiv::rdk::utility::Quat2EulerZYX(
          {q_target.w(), q_target.x(), q_target.y(), q_target.z()});
      const auto euler_deg = flexiv::rdk::utility::Rad2Deg(euler_rad);
      params["target"] = flexiv::rdk::Coord(
          std::array<double, 3>{request->target_pose.position.x,
                                request->target_pose.position.y,
                                request->target_pose.position.z},
          std::array<double, 3>{euler_deg[0], euler_deg[1], euler_deg[2]},
          std::array<std::string, 2>{"WORLD", "WORLD_ORIGIN"});

      // ---- 可选：速度类参数（<=0 时用 primitive 默认值）----
      if (request->linear_vel > 0.0)         params["vel"]             = request->linear_vel;
      if (request->linear_acc > 0.0)         params["acc"]             = request->linear_acc;
      if (request->angular_vel_deg > 0.0)    params["angVel"]          = request->angular_vel_deg;
      if (request->jerk > 0.0)               params["jerk"]            = request->jerk;
      if (!request->zone_radius.empty())     params["zoneRadius"]      = request->zone_radius;
      if (request->target_toler_level > 0)   params["targetTolerLevel"] = request->target_toler_level;
      if (request->jnt_acc_multiplier > 0.0) params["jntAccMultiplier"] = request->jnt_acc_multiplier;

      // ---- 可选：路点 ----
      if (!request->waypoints.empty())
      {
        std::vector<flexiv::rdk::Coord> waypoints;
        for (const auto& wp : request->waypoints)
        {
          Eigen::Quaterniond q_wp(
              wp.orientation.w, wp.orientation.x, wp.orientation.y, wp.orientation.z);
          if (q_wp.norm() < 1e-9) continue;
          q_wp.normalize();
          const auto wp_er = flexiv::rdk::utility::Quat2EulerZYX(
              {q_wp.w(), q_wp.x(), q_wp.y(), q_wp.z()});
          const auto wp_ed = flexiv::rdk::utility::Rad2Deg(wp_er);
          waypoints.emplace_back(
              std::array<double, 3>{wp.position.x, wp.position.y, wp.position.z},
              std::array<double, 3>{wp_ed[0], wp_ed[1], wp_ed[2]},
              std::array<std::string, 2>{"WORLD", "WORLD_ORIGIN"});
        }
        if (!waypoints.empty()) params["waypoints"] = waypoints;
      }

      CheckMotionStop();
      robot_->ExecutePrimitive("MoveL", params);
      current_mode_ = "move_l";
      RCLCPP_INFO(get_logger(), "[move_l] MoveL 已发送，等待到位...");

      // ---- 轮询 reachedTarget / terminated，最多等待 12 秒 ----
      const int kTimeoutMs = 12000;
      int waited_ms = 0;
      constexpr int kPollMs = 100;
      bool reached    = false;
      bool terminated = false;
      while (waited_ms < kTimeoutMs)
      {
        CheckMotionStop();
        std::this_thread::sleep_for(std::chrono::milliseconds(kPollMs));
        waited_ms += kPollMs;
        try
        {
          const auto pt_states = robot_->primitive_states();
          auto it_r = pt_states.find("reachedTarget");
          if (it_r != pt_states.end() &&
              std::holds_alternative<int>(it_r->second) &&
              std::get<int>(it_r->second) == 1)
          {
            reached = true;
            break;
          }
          auto it_t = pt_states.find("terminated");
          if (it_t != pt_states.end() &&
              std::holds_alternative<int>(it_t->second) &&
              std::get<int>(it_t->second) == 1)
          {
            terminated = true;
            break;
          }
        }
        catch (const std::exception& /*e*/) {}
      }

      if (reached)
      {
        response->success = true;
        response->message = "MoveL 已到达目标位姿";
        RCLCPP_INFO(get_logger(), "[move_l] reachedTarget=1");
      }
      else if (terminated)
      {
        response->success = false;
        response->message = "MoveL terminated but reachedTarget!=1";
        RCLCPP_WARN(get_logger(), "[move_l] terminated but reachedTarget!=1");
      }
      else
      {
        response->success = false;
        response->message = "MoveL 等待超时（12秒）";
        RCLCPP_WARN(get_logger(), "[move_l] 等待超时");
      }
      current_mode_ = "idle";
    }
    catch (const std::exception& e)
    {
      response->success = false;
      response->message = std::string("MoveL 执行异常: ") + e.what();
      RCLCPP_ERROR(get_logger(), "[move_l] 异常: %s", e.what());
    }
  }

  void handleForceHybrid(
      const std::shared_ptr<anyplug_interfaces::srv::ForceHybrid::Request> request,
      std::shared_ptr<anyplug_interfaces::srv::ForceHybrid::Response> response)
  {
    std::lock_guard<std::mutex> lk(control_mutex_);
    try
    {
      if (current_mode_ != "primitive_execution")
      {
        robot_->SwitchMode(flexiv::rdk::Mode::NRT_PRIMITIVE_EXECUTION);
        current_mode_ = "primitive_execution";
      }

      std::map<std::string, flexiv::rdk::FlexivDataTypes> params;

      // ---- 必填：目标 TCP 位姿 → Flexiv Coord（世界坐标系，位置 m，姿态 deg ZYX） ----
      Eigen::Quaterniond q_target(
          request->target_pose.orientation.w, request->target_pose.orientation.x,
          request->target_pose.orientation.y, request->target_pose.orientation.z);
      if (q_target.norm() < 1e-9)
        throw std::runtime_error("ForceHybrid target_pose quaternion is zero");
      q_target.normalize();
      const auto euler_rad = flexiv::rdk::utility::Quat2EulerZYX(
          {q_target.w(), q_target.x(), q_target.y(), q_target.z()});
      const auto euler_deg = flexiv::rdk::utility::Rad2Deg(euler_rad);
      params["target"] = flexiv::rdk::Coord(
          std::array<double, 3>{request->target_pose.position.x, request->target_pose.position.y, request->target_pose.position.z},
          std::array<double, 3>{euler_deg[0], euler_deg[1], euler_deg[2]},
          std::array<std::string, 2>{"WORLD", "WORLD_ORIGIN"});

      // ---- 必填：力控轴 ----
      std::vector<int> force_axis(request->force_axis.begin(), request->force_axis.end());
      params["forceAxis"] = force_axis;

      // ---- 必填：目标力/力矩 ----
      std::vector<double> target_wrench(request->target_wrench.begin(), request->target_wrench.end());
      params["targetWrench"] = target_wrench;

      // ---- 可选：力控坐标系（空时用默认 TCP ONLINE）----
      std::string force_coord = request->force_coord.empty() ? "0 0 0 0 0 0 TCP ONLINE" : request->force_coord;
      params["forceCoord"] = force_coord;

      // ---- 可选：运动参数（<=0 时用 Flexiv primitive 默认值）----
      if (request->linear_vel > 0.0)       params["vel"]    = request->linear_vel;
      if (request->linear_acc > 0.0)       params["acc"]    = request->linear_acc;
      if (!request->zone_radius.empty())   params["zoneRadius"]         = request->zone_radius;
      if (request->target_toler_level > 0) params["targetTolerLevel"]  = request->target_toler_level;
      if (request->angular_vel_deg > 0.0)  params["angVel"]  = request->angular_vel_deg;
      if (request->jnt_acc_multiplier > 0.0) params["jntAccMultiplier"] = request->jnt_acc_multiplier;

      // ---- 可选：刚度等级（全为 0 时跳过，使用默认 1.0）----
      {
        bool has_stiff = false;
        for (double v : request->stiffness_scale) if (v > 0.0) { has_stiff = true; break; }
        if (has_stiff)
          params["stiffScale"] = std::vector<double>(request->stiffness_scale.begin(), request->stiffness_scale.end());
      }

      // ---- 可选：最大接触力矩 ----
      {
        bool has_enable = false;
        for (int v : request->enable_max_wrench) if (v != 0) { has_enable = true; break; }
        if (has_enable)
        {
          params["enableMaxWrench"] = std::vector<int>(request->enable_max_wrench.begin(), request->enable_max_wrench.end());
          params["maxContactWrench"] = std::vector<double>(request->max_contact_wrench.begin(), request->max_contact_wrench.end());
        }
      }

      // ---- 可选：力控方向最大速度（全为 0 时跳过）----
      {
        bool has_vel = false;
        for (double v : request->max_vel_force_dir) if (v > 0.0) { has_vel = true; break; }
        if (has_vel)
          params["maxVelForceDir"] = std::vector<double>(request->max_vel_force_dir.begin(), request->max_vel_force_dir.end());
      }

      // ---- 可选：路点 ----
      if (!request->waypoints.empty())
      {
        std::vector<flexiv::rdk::Coord> waypoints;
        for (const auto& wp : request->waypoints)
        {
          Eigen::Quaterniond q_wp(
              wp.orientation.w, wp.orientation.x, wp.orientation.y, wp.orientation.z);
          if (q_wp.norm() < 1e-9) continue;
          q_wp.normalize();
          const auto wp_er = flexiv::rdk::utility::Quat2EulerZYX({q_wp.w(), q_wp.x(), q_wp.y(), q_wp.z()});
          const auto wp_ed = flexiv::rdk::utility::Rad2Deg(wp_er);
          waypoints.emplace_back(
              std::array<double, 3>{wp.position.x, wp.position.y, wp.position.z},
              std::array<double, 3>{wp_ed[0], wp_ed[1], wp_ed[2]},
              std::array<std::string, 2>{"WORLD", "WORLD_ORIGIN"});
        }
        if (!waypoints.empty()) params["waypoint"] = waypoints;
      }

      // ---- 可选：路点力/力矩（与 waypoint 一一对应，每 6 个值一组，展平后作为 wrench 参数下发）----
      if (!request->waypoint_wrenches.empty() && request->waypoint_wrenches.size() % 6 == 0)
      {
        params["wrench"] = std::vector<double>(request->waypoint_wrenches.begin(),
                                                request->waypoint_wrenches.end());
      }

      CheckMotionStop();
      robot_->ExecutePrimitive("ForceHybrid", params);
      current_mode_ = "force_hybrid";
      RCLCPP_INFO(get_logger(), "[force_hybrid] ForceHybrid 已发送，等待到位...");

      // ---- 轮询 reachedTarget / terminated，最多等待 timeout_ms ----
      const int kTimeoutMs = 30000;
      int waited_ms = 0;
      constexpr int kPollMs = 100;
      bool reached    = false;
      bool terminated = false;
      while (waited_ms < kTimeoutMs)
      {
        CheckMotionStop();
        std::this_thread::sleep_for(std::chrono::milliseconds(kPollMs));
        waited_ms += kPollMs;
        try
        {
          const auto pt_states = robot_->primitive_states();
          auto it_r = pt_states.find("reachedTarget");
          if (it_r != pt_states.end() &&
              std::holds_alternative<int>(it_r->second) &&
              std::get<int>(it_r->second) == 1)
          {
            reached = true;
            break;
          }
          auto it_t = pt_states.find("terminated");
          if (it_t != pt_states.end() &&
              std::holds_alternative<int>(it_t->second) &&
              std::get<int>(it_t->second) == 1)
          {
            terminated = true;
            break;
          }
        }
        catch (const std::exception& /*e*/) {}
      }

      if (reached)
      {
        response->success = true;
        response->message = "ForceHybrid reachedTarget=1";
        RCLCPP_INFO(get_logger(), "[force_hybrid] reachedTarget=1");
      }
      else if (terminated)
      {
        response->success = false;
        response->message = "ForceHybrid terminated but reachedTarget!=1";
        RCLCPP_WARN(get_logger(), "[force_hybrid] terminated but reachedTarget!=1");
      }
      else
      {
        response->success = false;
        response->message = "ForceHybrid 等待超时（30秒）";
        RCLCPP_WARN(get_logger(), "[force_hybrid] 等待超时");
      }
      // 函数执行完毕后调用 Stop，清除手臂上残留的力控指令
      robot_->Stop();
      RCLCPP_INFO(get_logger(), "[force_hybrid] Stop 已调用，力控已清除");
      current_mode_ = "idle";
    }
    catch (const std::exception& e)
    {
      response->success = false;
      response->message = std::string("ForceHybrid 执行异常: ") + e.what();
      RCLCPP_ERROR(get_logger(), "[force_hybrid] 异常: %s", e.what());
    }
  }

  void handleMoveLWithForce(
      const std::shared_ptr<anyplug_interfaces::srv::MoveLWithForce::Request> request,
      std::shared_ptr<anyplug_interfaces::srv::MoveLWithForce::Response> response)
  {
    /**
     * 实现：NRT_CARTESIAN_MOTION_FORCE 模式下对目标位姿做逐步插值运动。
     *
     * 插值策略：
     *   - 固定步长 kStepM = 0.002m（2mm）
     *   - 循环周期 dt = kStepM / linear_vel（速度越快周期越短、频率越高）
     *   - 姿态在整段路程上做 Slerp 插值，比例与位置一致
     *
     * 终止条件（满足任意一条即成功）：
     *   1. 位置到达：TCP 与目标点的欧氏距离 < kStepM
     *   2. 力到达：任意有效轴的 |当前力 - 基准力| >= 对应 force_stop_threshold
     *
     * stop_reason 区分：
     *   "reached_target"  — 位置到达
     *   "force_triggered" — 力阈值触发
     *   "timeout"         — 超时未完成
     *   "error"           — 异常
     */
    try
    {
      std::unique_lock<std::mutex> lock(control_mutex_, std::try_to_lock);
      if (!lock.owns_lock())
      {
        response->success = false;
        response->message = "服务忙，请稍后再试";
        response->stop_reason = "error";
        return;
      }

      // ---- 参数解析：目标位姿 ----
      const auto& p = request->target_pose;
      Eigen::Quaterniond q_target(p.orientation.w, p.orientation.x,
                                  p.orientation.y, p.orientation.z);
      if (q_target.norm() < 1e-9)
      {
        response->success = false;
        response->message = "target_pose 姿态四元数无效（模接近0）";
        response->stop_reason = "error";
        return;
      }
      q_target.normalize();
      const Eigen::Vector3d p_target(p.position.x, p.position.y, p.position.z);

      // ---- 力终止条件判断 ----
      bool use_force_stop = false;
      for (double v : request->force_stop_threshold)
      {
        if (v > 0.0) { use_force_stop = true; break; }
      }

      // ---- 切换模式 ----
      stopTracking();
      robot_->SwitchMode(flexiv::rdk::Mode::NRT_CARTESIAN_MOTION_FORCE);
      robot_->SetForceControlAxis({false, false, false, false, false, false});
      robot_->SetMaxContactWrench({150.0, 150.0, 150.0, 40.0, 40.0, 40.0});

      // ---- 采集力基准（启动前） ----
      std::array<double, 6> force_baseline{};
      constexpr int kBaselineSamples = 5;
      for (int s = 0; s < kBaselineSamples; ++s)
      {
        const auto st = robot_->states();
        for (size_t i = 0; i < 6; ++i) force_baseline[i] += st.ext_wrench_in_tcp[i];
        if (s + 1 < kBaselineSamples)
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      for (double& v : force_baseline) v /= kBaselineSamples;
      RCLCPP_INFO(get_logger(),
          "[move_l_with_force] baseline=[%.3f, %.3f, %.3f, %.3f, %.3f, %.3f]",
          force_baseline[0], force_baseline[1], force_baseline[2],
          force_baseline[3], force_baseline[4], force_baseline[5]);

      // ---- 读取当前 TCP 位姿 ----
      const auto init_states = robot_->states();
      const auto& tcp0 = init_states.tcp_pose;  // [x,y,z, qw,qx,qy,qz]
      Eigen::Vector3d p_start(tcp0[0], tcp0[1], tcp0[2]);
      Eigen::Quaterniond q_start(tcp0[3], tcp0[4], tcp0[5], tcp0[6]);
      q_start.normalize();

      const double total_dist = (p_target - p_start).norm();

      // ---- 插值步长与频率 ----
      constexpr double kStepM = 0.002;  // 2mm / 步
      const double lin_vel = (request->linear_vel > 0.0) ? request->linear_vel : 0.05;
      // 每步耗时 dt = step / vel（秒），转为 ms 取整（最低 1ms）
      const int kStepMs = std::max(1, static_cast<int>((kStepM / lin_vel) * 1000.0));

      const int kTimeoutMs = request->timeout_ms > 0 ? request->timeout_ms : 30000;
      int waited_ms = 0;

      // 如果起点已经非常接近目标，直接判位置到达
      if (total_dist < kStepM)
      {
        robot_->Stop();
        response->success = true;
        response->message = "MoveLWithForce 起点已在目标附近（dist=" +
                            std::to_string(total_dist * 1000.0) + " mm）";
        response->stop_reason = "reached_target";
        current_mode_ = "idle";
        return;
      }

      const int total_steps = static_cast<int>(std::ceil(total_dist / kStepM));
      RCLCPP_INFO(get_logger(),
          "[move_l_with_force] dist=%.1fmm steps=%d step_ms=%d vel=%.4fm/s "
          "use_force=%d",
          total_dist * 1000.0, total_steps, kStepMs, lin_vel, use_force_stop);

      current_mode_ = "move_l_with_force";

      std::array<double, flexiv::rdk::kPoseSize> cmd_pose{};
      const std::array<double, flexiv::rdk::kCartDoF> zero_wrench{};

      // ---- 插值主循环 ----
      for (int step = 1; step <= total_steps && waited_ms < kTimeoutMs; ++step)
      {
        // 插值比例：最后一步精确到达目标
        const double alpha = std::min(1.0, static_cast<double>(step) * kStepM / total_dist);
        const Eigen::Vector3d cmd_pos = p_start + alpha * (p_target - p_start);
        const Eigen::Quaterniond cmd_quat = q_start.slerp(alpha, q_target);

        cmd_pose[0] = cmd_pos.x();
        cmd_pose[1] = cmd_pos.y();
        cmd_pose[2] = cmd_pos.z();
        cmd_pose[3] = cmd_quat.w();
        cmd_pose[4] = cmd_quat.x();
        cmd_pose[5] = cmd_quat.y();
        cmd_pose[6] = cmd_quat.z();

        CheckMotionStop();
        robot_->SendCartesianMotionForce(cmd_pose, zero_wrench);

        std::this_thread::sleep_for(std::chrono::milliseconds(kStepMs));
        waited_ms += kStepMs;

        // ---- 检查力终止 ----
        if (use_force_stop)
        {
          try
          {
            const auto st = robot_->states();
            const auto& w = st.ext_wrench_in_tcp;
            for (size_t i = 0; i < 6; ++i)
            {
              if (request->force_stop_threshold[i] <= 0.0) continue;
              const double delta = w[i] - force_baseline[i];
              if (std::abs(delta) >= request->force_stop_threshold[i])
              {
                robot_->Stop();
                response->success = true;
                response->message = "MoveLWithForce 力阈值触发（axis=" +
                                    std::to_string(i) + ", delta=" +
                                    std::to_string(delta) + " N, raw=" +
                                    std::to_string(w[i]) + " N）";
                response->stop_reason = "force_triggered";
                RCLCPP_INFO(get_logger(),
                    "[move_l_with_force] 力触发: axis=%zu delta=%.3f raw=%.3f "
                    "baseline=%.3f threshold=%.3f",
                    i, delta, w[i], force_baseline[i],
                    request->force_stop_threshold[i]);
                current_mode_ = "idle";
                return;
              }
            }
          }
          catch (const std::exception& /*e*/) {}
        }

        // ---- 检查位置到达（最后一步或剩余距离 < 步长） ----
        if (alpha >= 1.0)
        {
          robot_->Stop();
          response->success = true;
          response->message = "MoveLWithForce 已到达目标位姿（插值完成）";
          response->stop_reason = "reached_target";
          RCLCPP_INFO(get_logger(), "[move_l_with_force] 位置到达，步数=%d", step);
          current_mode_ = "idle";
          return;
        }
      }

      // ---- 超时 ----
      robot_->Stop();
      response->success = false;
      response->message = "MoveLWithForce 等待超时（" + std::to_string(kTimeoutMs) + " ms）";
      response->stop_reason = "timeout";
      RCLCPP_WARN(get_logger(), "[move_l_with_force] 超时 %d ms", kTimeoutMs);
      current_mode_ = "idle";
    }
    catch (const std::exception& e)
    {
      response->success = false;
      response->message = std::string("MoveLWithForce 执行异常: ") + e.what();
      response->stop_reason = "error";
      RCLCPP_ERROR(get_logger(), "[move_l_with_force] 异常: %s", e.what());
    }
  }

  void handleMovePtpWithForce(
      const std::shared_ptr<anyplug_interfaces::srv::MovePtpWithForce::Request> request,
      std::shared_ptr<anyplug_interfaces::srv::MovePtpWithForce::Response> response)
  {
    try
    {
      std::unique_lock<std::mutex> lock(control_mutex_, std::try_to_lock);
      if (!lock.owns_lock())
      {
        response->success = false;
        response->message = "服务忙，请稍后再试";
        response->stop_reason = "error";
        return;
      }

      stopTracking();
      robot_->SwitchMode(flexiv::rdk::Mode::NRT_PRIMITIVE_EXECUTION);

      // ---- 构建目标 Coord ----
      const auto& p = request->target_pose;
      Eigen::Quaterniond q_target(p.orientation.w, p.orientation.x,
                                   p.orientation.y, p.orientation.z);
      if (q_target.norm() < 1e-9)
      {
        response->success = false;
        response->message = "target_pose 姿态四元数无效（模接近0）";
        response->stop_reason = "error";
        return;
      }
      q_target.normalize();
      const auto euler_rad = flexiv::rdk::utility::Quat2EulerZYX(
          {q_target.w(), q_target.x(), q_target.y(), q_target.z()});
      const auto euler_deg = flexiv::rdk::utility::Rad2Deg(euler_rad);

      std::array<double, 3> pos = {p.position.x, p.position.y, p.position.z};
      std::array<double, 3> ori = {euler_deg[0], euler_deg[1], euler_deg[2]};
      std::array<std::string, 2> ref_frame = {"WORLD", "WORLD_ORIGIN"};
      flexiv::rdk::Coord target_coord(pos, ori, ref_frame);

      std::map<std::string, flexiv::rdk::FlexivDataTypes> params;
      params["target"] = target_coord;

      // ---- 运动参数 ----
      int jnt_vel = request->jnt_vel_scale;
      if (jnt_vel <= 0 || jnt_vel > 100) jnt_vel = 20;
      params["jntVelScale"] = jnt_vel;

      std::string zone = request->zone_radius;
      if (zone.empty()) zone = "Z50";
      params["zoneRadius"] = zone;

      int toler = request->target_toler_level;
      if (toler < 0 || toler > 10) toler = 1;
      params["targetTolerLevel"] = toler;

      params["enableFixRefJntPos"] = static_cast<int>(request->enable_fix_ref_jnt_pos ? 1 : 0);

      const std::array<double, 7>& ref_deg = request->ref_jnt_pos_deg;
      bool ref_all_zero = true;
      for (double v : ref_deg)
      {
        if (std::abs(v) > 1e-9) { ref_all_zero = false; break; }
      }
      std::array<double, flexiv::rdk::kSerialJointDoF> ref_q_m{};
      if (ref_all_zero)
      {
        const std::array<double, 7> kDefaultRef = {0.0, -40.0, 0.0, 90.0, 0.0, 40.0, 0.0};
        for (size_t i = 0; i < 7; ++i) ref_q_m[i] = kDefaultRef[i];
      }
      else
      {
        for (size_t i = 0; i < 7; ++i) ref_q_m[i] = ref_deg[i];
      }
      params["refJntPos"] = flexiv::rdk::JPos(ref_q_m);

      double acc_mult = request->jnt_acc_multiplier;
      if (acc_mult <= 0.0) acc_mult = 1.0;
      params["jntAccMultiplier"] = acc_mult;

      // ---- 中间路径点（可选）----
      if (!request->waypoints.empty())
      {
        std::vector<flexiv::rdk::Coord> waypoints;
        for (const auto& wp : request->waypoints)
        {
          Eigen::Quaterniond q_wp(wp.orientation.w, wp.orientation.x,
                                   wp.orientation.y, wp.orientation.z);
          if (q_wp.norm() < 1e-9) continue;
          q_wp.normalize();
          const auto wp_er = flexiv::rdk::utility::Quat2EulerZYX(
              {q_wp.w(), q_wp.x(), q_wp.y(), q_wp.z()});
          const auto wp_ed = flexiv::rdk::utility::Rad2Deg(wp_er);
          waypoints.emplace_back(
              std::array<double, 3>{wp.position.x, wp.position.y, wp.position.z},
              std::array<double, 3>{wp_ed[0], wp_ed[1], wp_ed[2]},
              ref_frame);
        }
        if (!waypoints.empty()) params["waypoints"] = waypoints;
      }

      // ---- 检查是否启用力终止 ----
      bool use_force_stop = false;
      for (double v : request->force_stop_threshold)
      {
        if (v > 0.0) { use_force_stop = true; break; }
      }

      // ---- 执行 primitive ----
      CheckMotionStop();
      robot_->ExecutePrimitive("MovePTP", params);
      current_mode_ = "move_ptp_with_force";
      RCLCPP_INFO(get_logger(), "[move_ptp_with_force] MovePTP 已发送，等待到位或力触发...");

      // ---- 轮询等待（到达目标点 OR 六维力触发）----
      const int kTimeoutMs = request->timeout_ms > 0 ? request->timeout_ms : 12000;
      int waited_ms = 0;
      constexpr int kPollMs = 50;

      while (waited_ms < kTimeoutMs)
      {
        CheckMotionStop();
        std::this_thread::sleep_for(std::chrono::milliseconds(kPollMs));
        waited_ms += kPollMs;

        // -- 条件1：到达目标点 --
        try
        {
          const auto pt_states = robot_->primitive_states();
          auto it = pt_states.find("reachedTarget");
          if (it != pt_states.end() &&
              std::holds_alternative<int>(it->second) &&
              std::get<int>(it->second) == 1)
          {
            response->success    = true;
            response->message    = "MovePtpWithForce 已到达目标位姿";
            response->stop_reason = "reached_target";
            RCLCPP_INFO(get_logger(), "[move_ptp_with_force] reachedTarget=1");
            current_mode_ = "idle";
            return;
          }
        }
        catch (const std::exception& /*e*/) {}

        // -- 条件2：六维力触发 --
        if (use_force_stop)
        {
          try
          {
            const auto states = robot_->states();
            const auto& w = states.ext_wrench_in_tcp;  // std::array<double,6>
            for (size_t i = 0; i < 6; ++i)
            {
              if (request->force_stop_threshold[i] > 0.0 &&
                  std::abs(w[i]) >= request->force_stop_threshold[i])
              {
                robot_->Stop();
                response->success    = true;
                response->message    = "MovePtpWithForce 六维力触发停止（axis=" +
                                       std::to_string(i) + ", val=" +
                                       std::to_string(w[i]) + ")";
                response->stop_reason = "force_triggered";
                RCLCPP_INFO(get_logger(), "[move_ptp_with_force] 力触发: axis=%zu val=%.3f threshold=%.3f",
                            i, w[i], request->force_stop_threshold[i]);
                current_mode_ = "idle";
                return;
              }
            }
          }
          catch (const std::exception& /*e*/) {}
        }
      }

      // ---- 超时 ----
      response->success    = false;
      response->message    = "MovePtpWithForce 等待超时（" + std::to_string(kTimeoutMs) + " ms）";
      response->stop_reason = "timeout";
      RCLCPP_WARN(get_logger(), "[move_ptp_with_force] 超时 %d ms", kTimeoutMs);
      current_mode_ = "idle";
    }
    catch (const std::exception& e)
    {
      response->success    = false;
      response->message    = std::string("MovePtpWithForce 执行异常: ") + e.what();
      response->stop_reason = "error";
      RCLCPP_ERROR(get_logger(), "[move_ptp_with_force] 异常: %s", e.what());
    }
  }

  // ============================================================
  // 自适应装配系列 Handler
  // ============================================================

  /**
   * @brief 搜孔自定义实现 (SearchHoleCustom) 服务
   * 服务名: /arm/search_hole_custom
   *
   * 不依赖 SearchHole primitive。NRT_CARTESIAN_MOTION_FORCE + 六轴纯位置，100Hz。
   * phase:
   *   all/空  — Phase1 下压 + Phase2 前滑（兼容旧调用）
   *   contact — 只 Phase1，接触后 Stop 放锁，供中间做左右对齐
   *   slide   — 只 Phase2；从当前 TCP 起步，力不够则短按再滑
   * 找孔判据：|当前接触轴力 - 空载基准| < 0.5 * contact_force
   */
  void handleSearchHoleCustom(
      const std::shared_ptr<anyplug_interfaces::srv::SearchHole::Request> request,
      std::shared_ptr<anyplug_interfaces::srv::SearchHole::Response> response)
  {
    auto normalize_phase = [](std::string raw) {
      raw.erase(raw.begin(), std::find_if(raw.begin(), raw.end(), [](unsigned char c) {
        return !std::isspace(c);
      }));
      raw.erase(std::find_if(raw.rbegin(), raw.rend(), [](unsigned char c) {
                  return !std::isspace(c);
                }).base(),
                raw.end());
      std::transform(raw.begin(), raw.end(), raw.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
      });
      return raw;
    };

    const std::string phase = normalize_phase(request->phase);
    const bool run_contact = phase.empty() || phase == "all" || phase == "contact";
    const bool run_slide = phase.empty() || phase == "all" || phase == "slide";
    if (!run_contact && !run_slide)
    {
      response->success = false;
      response->message = "无效 phase=" + request->phase + "，可用 all/contact/slide";
      return;
    }

    try
    {
      std::unique_lock<std::mutex> lock(control_mutex_, std::try_to_lock);
      if (!lock.owns_lock())
      {
        response->success = false;
        response->message = "服务忙，请稍后再试";
        return;
      }

      int contact_axis_idx  = 2;
      int contact_axis_sign = 1;
      for (int i = 0; i < 3; ++i)
      {
        if (request->contact_axis[i] != 0)
        {
          contact_axis_idx  = i;
          contact_axis_sign = (request->contact_axis[i] > 0) ? 1 : -1;
          break;
        }
      }

      Eigen::Vector3d search_axis_tcp(request->search_axis[0],
                                      request->search_axis[1],
                                      request->search_axis[2]);
      if (search_axis_tcp.norm() < 1e-9)
        search_axis_tcp = Eigen::Vector3d(1.0, 0.0, 0.0);
      search_axis_tcp.normalize();

      Eigen::Vector3d contact_axis_tcp = Eigen::Vector3d::Zero();
      contact_axis_tcp[contact_axis_idx] = static_cast<double>(contact_axis_sign);

      Eigen::Vector3d orth_axis_tcp = contact_axis_tcp.cross(search_axis_tcp);
      if (orth_axis_tcp.norm() < 1e-9)
      {
        Eigen::Vector3d tmp(0.0, 0.0, 1.0);
        if (std::abs(contact_axis_tcp.dot(tmp)) > 0.9) tmp = Eigen::Vector3d(1.0, 0.0, 0.0);
        orth_axis_tcp = contact_axis_tcp.cross(tmp);
      }
      orth_axis_tcp.normalize();
      search_axis_tcp = orth_axis_tcp.cross(contact_axis_tcp);
      search_axis_tcp.normalize();

      const double contact_force = (request->contact_force > 0.0) ? request->contact_force : 5.0;
      const double max_vel_approach = (request->max_vel_force_dir > 0.0)
                                          ? request->max_vel_force_dir : 0.005;
      const int kTimeoutMs  = (request->timeout_ms > 0) ? request->timeout_ms : 60000;
      constexpr int kLoopMs = 10;

      stopTracking();
      robot_->SwitchMode(flexiv::rdk::Mode::NRT_CARTESIAN_MOTION_FORCE);

      const double stiff_ratio = (request->search_stiff_ratio > 0.0 &&
                                   request->search_stiff_ratio <= 1.0)
                                      ? request->search_stiff_ratio : 1.0;
      robot_->SetCartesianImpedance({
          4000.0 * stiff_ratio, 4000.0 * stiff_ratio, 4000.0 * stiff_ratio,
          400.0  * stiff_ratio, 400.0  * stiff_ratio, 400.0  * stiff_ratio});

      {
        bool any_en = false;
        for (auto v : request->enable_max_wrench) if (v != 0) { any_en = true; break; }
        if (any_en)
        {
          std::array<double, flexiv::rdk::kCartDoF> mw{};
          for (size_t i = 0; i < 6; ++i) mw[i] = request->max_contact_wrench[i];
          robot_->SetMaxContactWrench(mw);
        }
        else
        {
          robot_->SetMaxContactWrench({150.0, 150.0, 150.0, 40.0, 40.0, 40.0});
        }
      }

      robot_->SetForceControlAxis({false, false, false, false, false, false});

      const auto pre_states = robot_->states();
      const double force_now = pre_states.ext_wrench_in_tcp[contact_axis_idx];
      // slide 必须沿用 contact 阶段的空载基准；在接触态重采会把力增量归零，马上误判进孔
      const double pre_force = (phase == "slide" && search_hole_has_baseline_)
                                   ? search_hole_pre_force_
                                   : force_now;
      if (phase == "slide" && !search_hole_has_baseline_)
      {
        RCLCPP_WARN(get_logger(),
            "[search_hole_custom] slide 没有 contact 空载基准，改用当前力 %.2fN",
            force_now);
      }
      if (phase != "slide")
      {
        search_hole_pre_force_ = force_now;
        search_hole_has_baseline_ = true;
      }

      const auto& init_tcp = pre_states.tcp_pose;
      Eigen::Quaterniond tcp_quat(init_tcp[3], init_tcp[4], init_tcp[5], init_tcp[6]);
      tcp_quat.normalize();
      Eigen::Matrix3d R = tcp_quat.toRotationMatrix();

      Eigen::Vector3d contact_world = R * contact_axis_tcp;
      Eigen::Vector3d search_world  = R * search_axis_tcp;

      Eigen::Vector3d p_start(init_tcp[0], init_tcp[1], init_tcp[2]);

      std::array<double, flexiv::rdk::kPoseSize> cmd_pose{};
      cmd_pose[3] = init_tcp[3]; cmd_pose[4] = init_tcp[4];
      cmd_pose[5] = init_tcp[5]; cmd_pose[6] = init_tcp[6];

      const std::array<double, flexiv::rdk::kCartDoF> zero_wrench{};
      const double approach_step_m = max_vel_approach * (kLoopMs * 1e-3);
      constexpr double kSearchStepM = 0.002;
      constexpr int kStepSettleMs = 200;
      constexpr int kStepSettlePoll = kStepSettleMs / kLoopMs;

      Eigen::Vector3d cmd_pos = p_start;

      bool   found_hole   = false;
      bool   lost_contact = false;
      double search_resis = std::abs(force_now - pre_force);
      double push_dis     = 0.0;
      double search_offset = 0.0;

      const int kTotalTimeoutSteps = kTimeoutMs / kLoopMs;
      int total_steps = 0;

      current_mode_ = "search_hole_custom";
      RCLCPP_INFO(get_logger(),
          "[search_hole_custom] phase=%s pre_force=%.2fN contact_force=%.2fN",
          phase.empty() ? "all" : phase.c_str(), pre_force, contact_force);

      auto send_cmd = [&]() {
        cmd_pose[0] = cmd_pos.x();
        cmd_pose[1] = cmd_pos.y();
        cmd_pose[2] = cmd_pos.z();
        CheckMotionStop();
        robot_->SendCartesianMotionForce(cmd_pose, zero_wrench);
      };

      auto run_phase1 = [&]() -> bool {
        RCLCPP_INFO(get_logger(),
            "[search_hole_custom] Phase1: 沿接触轴下压，pre_force=%.2fN, 目标力增量=%.2fN",
            pre_force, contact_force);
        while (total_steps < kTotalTimeoutSteps)
        {
          cmd_pos += approach_step_m * contact_world;
          send_cmd();
          std::this_thread::sleep_for(std::chrono::milliseconds(kLoopMs));
          ++total_steps;

          const auto st = robot_->states();
          search_resis = std::abs(st.ext_wrench_in_tcp[contact_axis_idx] - pre_force);
          if (search_resis > contact_force)
          {
            push_dis = contact_world.dot(cmd_pos - p_start);
            RCLCPP_INFO(get_logger(),
                "[search_hole_custom] 接触建立! force_delta=%.2fN, 接触轴指令位移=%.4fm",
                search_resis, push_dis);
            return true;
          }
        }
        return false;
      };

      auto finish_phase1_timeout = [&]() {
        robot_->Stop();
        current_mode_ = "idle";
        if (phase != "slide")
          search_hole_has_baseline_ = false;
        response->success = false;
        response->message = "Phase1 超时：未建立接触";
        response->push_dis = push_dis;
        response->search_resis_force = search_resis;
        response->terminated = true;
        response->lost_contact = true;
        RCLCPP_WARN(get_logger(), "[search_hole_custom] Phase1 超时");
      };

      if (run_contact)
      {
        if (!run_phase1())
        {
          finish_phase1_timeout();
          return;
        }
        if (!run_slide)
        {
          robot_->Stop();
          current_mode_ = "idle";
          response->success = true;
          response->message = "SearchHoleCustom 接触建立, push_dis=" +
                              std::to_string(push_dis * 1000.0) + "mm";
          response->push_dis = push_dis;
          response->search_resis_force = search_resis;
          response->terminated = true;
          response->lost_contact = false;
          RCLCPP_INFO(get_logger(), "[search_hole_custom] contact 完成，已停住并放锁");
          return;
        }
      }

      Eigen::Vector3d contact_cmd_pos = cmd_pos;
      if (phase == "slide")
      {
        const auto st = robot_->states();
        const auto& tcp = st.tcp_pose;
        Eigen::Quaterniond q(tcp[3], tcp[4], tcp[5], tcp[6]);
        q.normalize();
        R = q.toRotationMatrix();
        contact_world = R * contact_axis_tcp;
        search_world  = R * search_axis_tcp;
        p_start = Eigen::Vector3d(tcp[0], tcp[1], tcp[2]);
        cmd_pos = p_start;
        cmd_pose[3] = tcp[3]; cmd_pose[4] = tcp[4];
        cmd_pose[5] = tcp[5]; cmd_pose[6] = tcp[6];
        search_resis = std::abs(st.ext_wrench_in_tcp[contact_axis_idx] - pre_force);
        RCLCPP_INFO(get_logger(),
            "[search_hole_custom] slide 从当前TCP起步, force_delta=%.2fN",
            search_resis);
        if (search_resis < contact_force * 0.5)
        {
          RCLCPP_INFO(get_logger(),
              "[search_hole_custom] slide 接触不足，先短按再滑");
          if (!run_phase1())
          {
            finish_phase1_timeout();
            return;
          }
        }
        contact_cmd_pos = cmd_pos;
      }

      RCLCPP_INFO(get_logger(),
          "[search_hole_custom] Phase2: 沿搜索轴步进搜孔, 每步=%.1fmm",
          kSearchStepM * 1000.0);

      const double max_search_range = (request->max_search_range > 0.0)
                                          ? request->max_search_range : 0.05;
      const int max_search_steps = static_cast<int>(max_search_range / kSearchStepM);

      for (int s = 0; s < max_search_steps && !found_hole && total_steps < kTotalTimeoutSteps; ++s)
      {
        search_offset += kSearchStepM;
        cmd_pos = contact_cmd_pos + search_offset * search_world;
        send_cmd();

        for (int w = 0; w < kStepSettlePoll && total_steps < kTotalTimeoutSteps; ++w)
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(kLoopMs));
          ++total_steps;
          send_cmd();
        }

        const auto st = robot_->states();
        search_resis = std::abs(st.ext_wrench_in_tcp[contact_axis_idx] - pre_force);

        RCLCPP_DEBUG(get_logger(),
            "[search_hole_custom] Phase2 step=%d, search_offset=%.1fmm, "
            "force_delta=%.2fN (threshold=%.2fN)",
            s, search_offset * 1000.0, search_resis, contact_force * 0.5);

        if (search_resis < contact_force * 0.5)
        {
          found_hole = true;
          RCLCPP_INFO(get_logger(),
              "[search_hole_custom] 找到孔位! force_delta=%.2fN, 搜索偏移=%.1fmm",
              search_resis, search_offset * 1000.0);
        }
      }

      if (!found_hole && total_steps >= kTotalTimeoutSteps)
        lost_contact = true;

      robot_->Stop();
      current_mode_ = "idle";
      search_hole_has_baseline_ = false;

      response->terminated         = found_hole || lost_contact;
      response->push_dis           = push_dis;
      response->search_resis_force = search_resis;
      response->lost_contact       = lost_contact;

      if (found_hole)
      {
        response->success = true;
        response->message = "SearchHoleCustom 找到孔位, 搜索偏移=" +
                            std::to_string(search_offset * 1000.0) + "mm";
        RCLCPP_INFO(get_logger(), "[search_hole_custom] 成功");
      }
      else if (lost_contact)
      {
        response->success = false;
        response->message = "SearchHoleCustom 超时未找到孔位 (" +
                            std::to_string(kTimeoutMs) + " ms)";
        RCLCPP_WARN(get_logger(), "[search_hole_custom] 超时");
      }
      else
      {
        response->success = false;
        response->message = "SearchHoleCustom 搜索范围内未找到孔位";
        RCLCPP_WARN(get_logger(), "[search_hole_custom] 范围内未找到");
      }
    }
    catch (const std::exception& e)
    {
      response->success = false;
      response->message = std::string("SearchHoleCustom 执行异常: ") + e.what();
      RCLCPP_ERROR(get_logger(), "[search_hole_custom] 异常: %s", e.what());
      try { robot_->Stop(); } catch (...) {}
      current_mode_ = "idle";
      search_hole_has_baseline_ = false;
    }
  }

  void startTracking()
  {
    RCLCPP_INFO(get_logger(), "start track\n");
    tracking_enabled_.store(true);
    tracking_stop_.store(false);
    timer_record_.reset();

    // only create once to avoid realtime issue
    if (!tracking_task_added_)
    {
      static int thread_id = 0;
      tracking_scheduler_.AddTask(
          std::bind(&FlexivDriver::trackingStep, this), "tracking" + std::to_string(thread_id++), 1,
          tracking_scheduler_.max_priority(),
          get_parameter("tracking_cpu_affinity").as_int());
      tracking_scheduler_.Start();
      tracking_task_added_ = true;
    }
  }

  void stopTracking()
  {
    tracking_enabled_.store(false);
    tracking_stop_.store(true);

    // !!! NO STOPPING TASK. KEEP RUNNING !!!
  }

  void trackingStep()
  {
    timer_record_.timesRecord(0);
    if (tracking_stop_.load() || !rclcpp::ok())
    {
      return;
    }
    if (!tracking_enabled_.load())
    {
      return;
    }

    const int mode = tracking_mode_.load();
    if (mode == static_cast<int>(TrackingMode::kJoint))
    {
      jointTrackingStep();
      return;
    }
    if (mode != static_cast<int>(TrackingMode::kCartesian))
    {
      return;
    }

    double tracking_rate = get_parameter("tracking_rate").as_double();
    double dt = 1.0 / std::max(tracking_rate, 1.0);
    timer_record_.timesRecord(1);
    try
    {
      cartesian_otg::Pose current_pose;
      cartesian_otg::Vector6d current_twist = cartesian_otg::Vector6d::Zero();
      if (!tracking_initialized_)
      {
        auto states = robot_->states();
        current_pose.position = cartesian_otg::Vector3d(
            states.tcp_pose[0], states.tcp_pose[1], states.tcp_pose[2]);
        Eigen::Quaterniond current_quat(states.tcp_pose[3], states.tcp_pose[4],
                                        states.tcp_pose[5], states.tcp_pose[6]);
        current_pose.rotation = current_quat.toRotationMatrix();
        target_pose_ = current_pose;
        tracking_cmd_pose_ = current_pose;
        tracking_cmd_twist_ = cartesian_otg::Vector6d::Zero();
        tracking_initialized_ = true;
      }
      else
      {
        current_pose = tracking_cmd_pose_;
        current_twist = tracking_cmd_twist_;
      }
      timer_record_.timesRecord(2);

      // 从无锁队列读取目标位姿
      geometry_msgs::msg::Pose target_pose_msg;
      unsigned char *dst = reinterpret_cast<unsigned char *>(&target_pose_msg);
      unsigned long readLength = sizeof(geometry_msgs::msg::Pose);

      if (target_pose_queue_.pop(dst, readLength) > 0)
      {
        timer_record_.timesRecord(3);
        // 成功读取到新的目标位姿
        target_pose_.position = cartesian_otg::Vector3d(
            target_pose_msg.position.x, target_pose_msg.position.y,
            target_pose_msg.position.z);
        Eigen::Quaterniond target_quat(
            target_pose_msg.orientation.w, target_pose_msg.orientation.x,
            target_pose_msg.orientation.y, target_pose_msg.orientation.z);
        if (target_quat.norm() < 1e-9)
        {
          target_quat = Eigen::Quaterniond(current_pose.rotation);
        }
        target_pose_.rotation = target_quat.toRotationMatrix();
        timer_record_.timesRecord(4);
      }

      timer_record_.timesRecord(5);
      cartesian_otg::Pose cmd_pose;
      cartesian_otg::Vector6d cmd_twist = cartesian_otg::Vector6d::Zero();
      cartesian_otg::Vector6d target_twist = cartesian_otg::Vector6d::Zero();
      otg_.run(dt, current_pose, current_twist, target_pose_, target_twist,
               tracking_limits_.max_linear_vel,
               tracking_limits_.max_angular_vel,
               tracking_limits_.max_linear_acc,
               tracking_limits_.max_angular_acc, cmd_pose, cmd_twist);
      timer_record_.timesRecord(6);

      tracking_cmd_pose_ = cmd_pose;
      tracking_cmd_twist_ = cmd_twist;

      auto cmd_quat = cmd_pose.getQuat();
      std::array<double, flexiv::rdk::kPoseSize> cmd{};
      cmd[0] = cmd_pose.position.x();
      cmd[1] = cmd_pose.position.y();
      cmd[2] = cmd_pose.position.z();
      cmd[3] = cmd_quat.w();
      cmd[4] = cmd_quat.x();
      cmd[5] = cmd_quat.y();
      cmd[6] = cmd_quat.z();
      robot_->StreamCartesianMotionForce(cmd);
      timer_record_.timesRecord(7);
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR(get_logger(), "追踪循环异常: %s", e.what());
      tracking_enabled_.store(false);
    }

    timer_record_.timerStatistic();
  }

  // 关节：默认 Ruckig 在线 jerk 有界轨迹（同步各轴）；joint_tracking_use_ruckig:=false 时为
  // T 型（±a_max / 0 三段）+ jerk 圆角。
  void jointTrackingStep() {
    const double tracking_rate = get_parameter("tracking_rate").as_double();
    const double dt = 1.0 / std::max(tracking_rate, 1.0);
    const double max_vel = joint_limits_.max_vel;
    const double max_acc = joint_limits_.max_acc;
    const double max_jerk = joint_limits_.max_jerk;

    try
    {
      auto states = robot_->states();
      const std::vector<double>& q = states.q;

      if (q.size() != flexiv::rdk::kSerialJointDoF)
      {
        return;
      }

      if (!joint_tracking_initialized_)
      {
        for (size_t i = 0; i < flexiv::rdk::kSerialJointDoF; ++i)
        {
          target_joint_[i] = q[i];
          joint_cmd_pos_[i] = q[i];
          joint_cmd_vel_[i] = 0.0;
          joint_cmd_acc_[i] = 0.0;
        }
        joint_tracking_initialized_ = true;
      }

      unsigned char buf[flexiv::rdk::kSerialJointDoF * sizeof(double)];
      if (target_joint_queue_.pop(buf, sizeof(buf)) > 0) {
        // 新目标：保持 joint_cmd_{pos,vel,acc}，下一拍起以当前 (p,v,a)→(q*,0,0) 重规划
        std::memcpy(target_joint_.data(), buf, sizeof(buf));
      }

      std::vector<double> positions(flexiv::rdk::kSerialJointDoF);
      std::vector<double> velocities(flexiv::rdk::kSerialJointDoF);
      std::vector<double> accelerations(flexiv::rdk::kSerialJointDoF);

      const double dt_eff = std::max(dt, 1e-4);

      if (joint_use_ruckig_ && joint_ruckig_.has_value()) {
        if (joint_ruckig_need_input_seed_) {
          for (size_t i = 0; i < flexiv::rdk::kSerialJointDoF; ++i) {
            joint_ruckig_in_.current_position[i] = joint_cmd_pos_[i];
            joint_ruckig_in_.current_velocity[i] = joint_cmd_vel_[i];
            joint_ruckig_in_.current_acceleration[i] = joint_cmd_acc_[i];
          }
          joint_ruckig_need_input_seed_ = false;
        } else {
          joint_ruckig_out_.pass_to_input(joint_ruckig_in_);
        }

        const double mv = std::max(max_vel, 1e-6);
        const double ma = std::max(max_acc, 1e-6);
        const double mj = std::max(max_jerk, 1e-6);
        joint_ruckig_in_.control_interface = ruckig::ControlInterface::Position;
        joint_ruckig_in_.synchronization = ruckig::Synchronization::Time;
        joint_ruckig_in_.duration_discretization =
            ruckig::DurationDiscretization::Continuous;

        for (size_t i = 0; i < flexiv::rdk::kSerialJointDoF; ++i) {
          joint_ruckig_in_.target_position[i] = target_joint_[i];
          joint_ruckig_in_.target_velocity[i] = 0.0;
          joint_ruckig_in_.target_acceleration[i] = 0.0;
          joint_ruckig_in_.max_velocity[i] = mv;
          joint_ruckig_in_.max_acceleration[i] = ma;
          joint_ruckig_in_.max_jerk[i] = mj;
        }

        const auto r_res =
            joint_ruckig_->update(joint_ruckig_in_, joint_ruckig_out_);
        if (r_res != ruckig::Result::Working &&
            r_res != ruckig::Result::Finished) {
          RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 2000,
              "关节 Ruckig 计算失败 (%d)，重新对齐输入",
              static_cast<int>(r_res));
          joint_ruckig_->reset();
          joint_ruckig_need_input_seed_ = true;
        }
        for (size_t i = 0; i < flexiv::rdk::kSerialJointDoF; ++i) {
          if (r_res == ruckig::Result::Working ||
              r_res == ruckig::Result::Finished) {
            joint_cmd_pos_[i] = joint_ruckig_out_.new_position[i];
            joint_cmd_vel_[i] = joint_ruckig_out_.new_velocity[i];
            joint_cmd_acc_[i] = joint_ruckig_out_.new_acceleration[i];
          }
          positions[i] = joint_cmd_pos_[i];
          velocities[i] =
              joint_stream_zero_velocity_ ? 0.0 : joint_cmd_vel_[i];
          accelerations[i] = joint_cmd_acc_[i];
        }
      } else {
        if (joint_use_ruckig_ && !joint_ruckig_.has_value()) {
          RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 5000,
              "joint_tracking_use_ruckig 为 true 但未初始化 Ruckig，回退 T 型规划");
        }
        const double j_lim = max_jerk * dt_eff;
        constexpr double kSnapPos = 1e-6;
        constexpr double kSnapVel = 1e-5;

        for (size_t i = 0; i < flexiv::rdk::kSerialJointDoF; ++i) {
          const double remaining = target_joint_[i] - joint_cmd_pos_[i];
          const double v = joint_cmd_vel_[i];
          const double a_prev = joint_cmd_acc_[i];

          const double am = std::max(max_acc, 1e-6);

          const double a_nom =
              jointTrapezoidAcceleration(remaining, v, max_vel, max_acc);

          double a_cmd =
              a_prev + std::max(-j_lim, std::min(j_lim, a_nom - a_prev));

          double v_next = v + a_cmd * dt_eff;
          if (v_next > max_vel) {
            a_cmd = (max_vel - v) / dt_eff;
            v_next = max_vel;
          } else if (v_next < -max_vel) {
            a_cmd = (-max_vel - v) / dt_eff;
            v_next = -max_vel;
          }

          joint_cmd_pos_[i] =
              joint_cmd_pos_[i] + v * dt_eff + 0.5 * a_cmd * dt_eff * dt_eff;
          joint_cmd_vel_[i] = v_next;
          joint_cmd_acc_[i] = a_cmd;

          if (std::abs(target_joint_[i] - joint_cmd_pos_[i]) < kSnapPos &&
              std::abs(joint_cmd_vel_[i]) < kSnapVel &&
              std::abs(joint_cmd_acc_[i]) < std::min(0.02 * am, 0.5)) {
            joint_cmd_pos_[i] = target_joint_[i];
            joint_cmd_vel_[i] = 0.0;
            joint_cmd_acc_[i] = 0.0;
            a_cmd = 0.0;
          }
          positions[i] = joint_cmd_pos_[i];
          velocities[i] =
              joint_stream_zero_velocity_ ? 0.0 : joint_cmd_vel_[i];
          accelerations[i] = a_cmd;
        }
      }

      robot_->StreamJointPosition(positions, velocities, accelerations);

    } catch (const std::exception &e) {
      RCLCPP_ERROR(get_logger(), "关节追踪循环异常: %s", e.what());
      tracking_enabled_.store(false);
    }
  }

  std::array<double, flexiv::rdk::kCartDoF>
  toArray(const std::array<double, flexiv::rdk::kCartDoF> &data)
  {
    return data;
  }

  bool isAllZero(const std::array<double, flexiv::rdk::kCartDoF> &a)
  {
    for (double x : a)
    {
      if (std::abs(x) > 1e-12)
        return false;
    }
    return true;
  }

  geometry_msgs::msg::Pose
  poseFromTcp(const std::array<double, flexiv::rdk::kPoseSize> &pose)
  {
    geometry_msgs::msg::Pose msg;
    msg.position.x = pose[0];
    msg.position.y = pose[1];
    msg.position.z = pose[2];
    msg.orientation.w = pose[3];
    msg.orientation.x = pose[4];
    msg.orientation.y = pose[5];
    msg.orientation.z = pose[6];
    return msg;
  }

  geometry_msgs::msg::Twist
  twistFromTcp(const std::array<double, flexiv::rdk::kCartDoF> &vel)
  {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = vel[0];
    msg.linear.y = vel[1];
    msg.linear.z = vel[2];
    msg.angular.x = vel[3];
    msg.angular.y = vel[4];
    msg.angular.z = vel[5];
    return msg;
  }

  std::map<std::string, FlexivDataTypes>
  parseParams(const std::string &yaml_text)
  {
    std::map<std::string, FlexivDataTypes> result;
    if (yaml_text.empty())
    {
      return result;
    }
    YAML::Node node = YAML::Load(yaml_text);
    if (!node.IsMap())
    {
      throw std::runtime_error("params_yaml必须是字典格式");
    }
    for (const auto &it : node)
    {
      result[it.first.as<std::string>()] = parseValue(it.second);
    }
    return result;
  }

  FlexivDataTypes parseValue(const YAML::Node &node)
  {
    if (node.IsScalar())
    {
      return parseScalar(node);
    }
    if (node.IsSequence())
    {
      return parseSequence(node);
    }
    if (node.IsMap())
    {
      return parseTyped(node);
    }
    throw std::runtime_error("不支持的YAML类型");
  }

  FlexivDataTypes parseScalar(const YAML::Node &node)
  {
    std::string value = node.as<std::string>();
    try
    {
      size_t idx = 0;
      int int_value = std::stoi(value, &idx);
      if (idx == value.size())
      {
        return int_value;
      }
    }
    catch (...)
    {
    }
    try
    {
      size_t idx = 0;
      double dbl_value = std::stod(value, &idx);
      if (idx == value.size())
      {
        return dbl_value;
      }
    }
    catch (...)
    {
    }
    return value;
  }

  FlexivDataTypes parseSequence(const YAML::Node &node)
  {
    if (node.size() == 0)
    {
      return std::vector<double>{};
    }
    if (node[0].IsMap() && node[0]["type"])
    {
      std::string type = node[0]["type"].as<std::string>();
      if (type == "JPos")
      {
        std::vector<flexiv::rdk::JPos> values;
        for (const auto &item : node)
        {
          values.push_back(parseJPos(item));
        }
        return values;
      }
      if (type == "Coord")
      {
        std::vector<flexiv::rdk::Coord> values;
        for (const auto &item : node)
        {
          values.push_back(parseCoord(item));
        }
        return values;
      }
    }

    bool all_int = true;
    bool all_numeric = true;
    for (const auto &item : node)
    {
      if (!item.IsScalar())
      {
        all_numeric = false;
        all_int = false;
        break;
      }
      std::string value = item.as<std::string>();
      char *endptr = nullptr;
      std::strtol(value.c_str(), &endptr, 10);
      if (endptr == value.c_str() || *endptr != '\0')
      {
        all_int = false;
        char *endptr2 = nullptr;
        std::strtod(value.c_str(), &endptr2);
        if (endptr2 == value.c_str() || *endptr2 != '\0')
        {
          all_numeric = false;
          break;
        }
      }
    }

    if (all_numeric)
    {
      if (all_int)
      {
        std::vector<int> values;
        values.reserve(node.size());
        for (const auto &item : node)
        {
          values.push_back(item.as<int>());
        }
        return values;
      }
      std::vector<double> values;
      values.reserve(node.size());
      for (const auto &item : node)
      {
        values.push_back(item.as<double>());
      }
      return values;
    }

    std::vector<std::string> values;
    values.reserve(node.size());
    for (const auto &item : node)
    {
      values.push_back(item.as<std::string>());
    }
    return values;
  }

  FlexivDataTypes parseTyped(const YAML::Node &node)
  {
    if (!node["type"])
    {
      throw std::runtime_error("YAML map必须包含type字段");
    }
    std::string type = node["type"].as<std::string>();
    if (type == "JPos")
    {
      return parseJPos(node);
    }
    if (type == "Coord")
    {
      return parseCoord(node);
    }
    throw std::runtime_error("不支持的type: " + type);
  }

  flexiv::rdk::JPos parseJPos(const YAML::Node &node)
  {
    auto q_m = toArraySize<double, flexiv::rdk::kSerialJointDoF>(node["q_m"]);
    auto q_e = toArraySize<double, flexiv::rdk::kMaxExtAxes>(node["q_e"]);
    return flexiv::rdk::JPos(q_m, q_e);
  }

  flexiv::rdk::Coord parseCoord(const YAML::Node &node)
  {
    auto position = toArraySize<double, 3>(node["position"]);
    auto orientation = toArraySize<double, 3>(node["orientation"]);
    auto ref_frame = toArraySize<std::string, 2>(node["ref_frame"]);
    auto ref_q_m =
        toArraySize<double, flexiv::rdk::kSerialJointDoF>(node["ref_q_m"]);
    auto ref_q_e =
        toArraySize<double, flexiv::rdk::kMaxExtAxes>(node["ref_q_e"]);
    return flexiv::rdk::Coord(position, orientation, ref_frame, ref_q_m,
                              ref_q_e);
  }

  template <typename T, std::size_t N>
  std::array<T, N> toArraySize(const YAML::Node &node)
  {
    std::array<T, N> data{};
    if (!node || !node.IsSequence())
    {
      return data;
    }
    size_t count = std::min<std::size_t>(node.size(), N);
    for (size_t i = 0; i < count; ++i)
    {
      data[i] = node[i].as<T>();
    }
    return data;
  }

  std::shared_ptr<flexiv::rdk::Robot> robot_;
  std::shared_ptr<flexiv::rdk::Safety> robot_safety_;
  rclcpp::Publisher<anyplug_interfaces::msg::FlexivJointState>::SharedPtr
      joint_pub_;
  rclcpp::Publisher<anyplug_interfaces::msg::FlexivTcpState>::SharedPtr
      tcp_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr flange_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_pub_;
  rclcpp::Publisher<anyplug_interfaces::msg::FlexivState>::SharedPtr rob_io_state_pub_;
  rclcpp::Service<anyplug_interfaces::srv::SetOutput>::SharedPtr set_output_srv_;

  rclcpp::TimerBase::SharedPtr feedback_timer_;
  rclcpp::TimerBase::SharedPtr mode_timer_;
  rclcpp::TimerBase::SharedPtr iostate_timer_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
      target_pose_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr
      target_joint_sub_;
  rclcpp::Service<anyplug_interfaces::srv::ExecutePrimitive>::SharedPtr
      execute_primitive_srv_;
  rclcpp::Service<anyplug_interfaces::srv::ExecutePlan>::SharedPtr
      execute_plan_srv_;
  rclcpp::Service<anyplug_interfaces::srv::EnableCartTracking>::SharedPtr
      enable_tracking_srv_;
  rclcpp::Service<anyplug_interfaces::srv::EnableJointTracking>::SharedPtr
      enable_joint_tracking_srv_;
  rclcpp::Service<anyplug_interfaces::srv::EnableFreeDrive>::SharedPtr
      enable_free_drive_srv_;
  rclcpp::Service<anyplug_interfaces::srv::SetCartesianImpedance>::SharedPtr
      set_impedance_srv_;
  rclcpp::Service<anyplug_interfaces::srv::StopRobot>::SharedPtr stop_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_fault_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr zero_ft_sensors_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr auto_recovery_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr enable_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr disable_srv_;
  rclcpp::Service<anyplug_interfaces::srv::SelfTest>::SharedPtr self_test_srv_;
  rclcpp::Service<anyplug_interfaces::srv::MovePtp>::SharedPtr move_ptp_srv_;
  rclcpp::Service<anyplug_interfaces::srv::MoveJ>::SharedPtr move_j_srv_;
  rclcpp::Service<anyplug_interfaces::srv::MoveL>::SharedPtr move_l_srv_;
  rclcpp::Service<anyplug_interfaces::srv::MoveLWithForce>::SharedPtr move_l_with_force_srv_;
  rclcpp::Service<anyplug_interfaces::srv::ForceHybrid>::SharedPtr force_hybrid_srv_;
  rclcpp::Service<anyplug_interfaces::srv::MovePtpWithForce>::SharedPtr move_ptp_with_force_srv_;
  rclcpp::Service<anyplug_interfaces::srv::SearchHole>::SharedPtr search_hole_custom_srv_;

  // callback groups：timer 与服务分离，避免阻塞型服务回调影响定时器触发
  rclcpp::CallbackGroup::SharedPtr timer_cbg_;
  rclcpp::CallbackGroup::SharedPtr service_cbg_;

  std::mutex control_mutex_;
  std::atomic<int> tracking_mode_{static_cast<int>(TrackingMode::kNone)};

  std::string current_mode_{"idle"};
  bool search_hole_has_baseline_{false};
  double search_hole_pre_force_{0.0};
  bool workspace_guard_enabled_{false};
  std::array<double, 3> workspace_guard_min_xyz_{
      -std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity()};
  std::array<double, 3> workspace_guard_max_xyz_{
      std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::infinity()};
  std::atomic<bool> workspace_guard_triggered_{false};
  int workspace_guard_violation_count_{0};
  int workspace_guard_violation_consecutive_{2};

  // 无锁队列（SPSC: 单生产者单消费者，用于目标位姿传递）
  LockFreeQueue target_pose_queue_;
  cartesian_otg::Pose target_pose_;

  // 关节角跟踪
  LockFreeQueue target_joint_queue_;
  std::array<double, flexiv::rdk::kSerialJointDoF> target_joint_{};
  std::array<double, flexiv::rdk::kSerialJointDoF> joint_cmd_pos_{};
  std::array<double, flexiv::rdk::kSerialJointDoF> joint_cmd_vel_{};
  std::array<double, flexiv::rdk::kSerialJointDoF> joint_cmd_acc_{};
  bool joint_tracking_initialized_ = false;
  bool joint_stream_zero_velocity_ = false;
  bool joint_use_ruckig_{false};
  bool joint_ruckig_need_input_seed_{false};
  std::optional<ruckig::Ruckig<flexiv::rdk::kSerialJointDoF>> joint_ruckig_;
  ruckig::InputParameter<flexiv::rdk::kSerialJointDoF> joint_ruckig_in_;
  ruckig::OutputParameter<flexiv::rdk::kSerialJointDoF> joint_ruckig_out_;
  JointOtgLimits joint_limits_;

  std::atomic<bool> tracking_enabled_{false};
  std::atomic<bool> tracking_stop_{false};
  flexiv::rdk::Scheduler tracking_scheduler_;
  bool tracking_task_added_ = false;
  bool tracking_initialized_ = false;
  cartesian_otg::Pose tracking_cmd_pose_;
  cartesian_otg::Vector6d tracking_cmd_twist_ = cartesian_otg::Vector6d::Zero();
  cartesian_otg::CartesianOTG otg_;
  OtgLimits tracking_limits_;

  helper::TimeRecord timer_record_;

  std::thread enable_thread_;
  std::atomic<bool> enable_thread_stop_{false};
  std::atomic<bool> hold_disabled_{false};
};

int main(int argc, char *argv[])
{
  ros_spdlog_bridge::init_before_rclcpp("flexiv_driver");
  rclcpp::InitOptions init_options;
  init_options.auto_initialize_logging(false);  // 交由 bridge 接管，禁止 rclcpp 自己初始化
  rclcpp::init(argc, argv, init_options);
  ros_spdlog_bridge::init_after_rclcpp();

  try
  {
    auto node = std::make_shared<FlexivDriver>();
    ROS2_USE_CORE_DUMP(node);

    mlockall(MCL_CURRENT | MCL_FUTURE);
    // 使用多线程 Executor，允许阻塞型服务回调（move_ptp / move_j 等）与
    // feedback_timer / mode_timer 并行调度，确保运动期间状态持续发布。
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
  }
  catch (const std::exception &e)
  {
    RCLCPP_FATAL(rclcpp::get_logger("flexiv_driver"),
                 "驱动启动失败: %s", e.what());
    spdlog::shutdown();
    rclcpp::shutdown();
    return 1;
  }
  spdlog::shutdown();
  rclcpp::shutdown();
  return 0;
}
