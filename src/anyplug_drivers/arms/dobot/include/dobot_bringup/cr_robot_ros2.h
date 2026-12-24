/**
 ***********************************************************************************************************************
 *
 * @author qiufengwu FTX
 * @date   2024/01/23
 * @date   2025/02/27
 *
 ***********************************************************************************************************************
 */

#ifndef CRROBOTROS2_H
#define CRROBOTROS2_H

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/executor.hpp>
#include <nlohmann/json.hpp>
#include <string>
#include <memory>
#include <dobot_bringup/parseTool.h>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_action/create_server.hpp>
#include <std_msgs/msg/string.hpp>
#include <dobot_bringup/command.h>
#include <sensor_msgs/msg/joint_state.hpp>
#include <anyplug_interfaces/srv/enable_robot.hpp>
#include <anyplug_interfaces/srv/disable_robot.hpp>
#include <anyplug_interfaces/srv/clear_error.hpp>
#include <anyplug_interfaces/srv/speed_factor.hpp>
#include <anyplug_interfaces/srv/user.hpp>
#include <anyplug_interfaces/srv/tool.hpp>
#include <anyplug_interfaces/srv/robot_mode.hpp>
#include <anyplug_interfaces/srv/set_payload.hpp>
#include <anyplug_interfaces/srv/do.hpp>
#include <anyplug_interfaces/srv/do_instant.hpp>
#include <anyplug_interfaces/srv/tool_do.hpp>
#include <anyplug_interfaces/srv/tool_do_instant.hpp>
#include <anyplug_interfaces/srv/ao.hpp>
#include <anyplug_interfaces/srv/ao_instant.hpp>
#include <anyplug_interfaces/srv/acc_j.hpp>
#include <anyplug_interfaces/srv/acc_l.hpp>
#include <anyplug_interfaces/srv/vel_j.hpp>
#include <anyplug_interfaces/srv/vel_l.hpp>
#include <anyplug_interfaces/srv/cp.hpp>
#include <anyplug_interfaces/srv/power_on.hpp>
#include <anyplug_interfaces/srv/run_script.hpp>
#include <anyplug_interfaces/srv/stop.hpp>
#include <anyplug_interfaces/srv/pause.hpp>
#include <anyplug_interfaces/srv/continue.hpp>
#include <anyplug_interfaces/srv/set_collision_level.hpp>
#include <anyplug_interfaces/srv/enable_safe_skin.hpp>
#include <anyplug_interfaces/srv/set_safe_skin.hpp>
#include <anyplug_interfaces/srv/start_path.hpp>
#include <anyplug_interfaces/srv/get_start_pose.hpp>
#include <anyplug_interfaces/srv/positive_kin.hpp>
#include <anyplug_interfaces/srv/get_pose.hpp>
#include <anyplug_interfaces/srv/inverse_kin.hpp>
#include <anyplug_interfaces/srv/get_angle.hpp>
#include <anyplug_interfaces/srv/emergency_stop.hpp>
#include <anyplug_interfaces/srv/modbus_rtu_create.hpp>
#include <anyplug_interfaces/srv/modbus_create.hpp>
#include <anyplug_interfaces/srv/modbus_close.hpp>
#include <anyplug_interfaces/srv/get_in_bits.hpp>
#include <anyplug_interfaces/srv/get_in_regs.hpp>
#include <anyplug_interfaces/srv/get_coils.hpp>
#include <anyplug_interfaces/srv/set_coils.hpp>
#include <anyplug_interfaces/srv/get_hold_regs.hpp>
#include <anyplug_interfaces/srv/set_hold_regs.hpp>
#include <anyplug_interfaces/srv/get_error_id.hpp>
#include <anyplug_interfaces/srv/di.hpp>
#include <anyplug_interfaces/srv/tool_di.hpp>
#include <anyplug_interfaces/srv/ai.hpp>
#include <anyplug_interfaces/srv/tool_ai.hpp>
#include <anyplug_interfaces/srv/di_group.hpp>
#include <anyplug_interfaces/srv/do_group.hpp>
#include <anyplug_interfaces/srv/brake_control.hpp>
#include <anyplug_interfaces/srv/start_drag.hpp>
#include <anyplug_interfaces/srv/stop_drag.hpp>
#include <anyplug_interfaces/srv/drag_sensivity.hpp>
#include <anyplug_interfaces/srv/get_do.hpp>
#include <anyplug_interfaces/srv/get_ao.hpp>
#include <anyplug_interfaces/srv/get_do_group.hpp>
#include <anyplug_interfaces/srv/set_tool485.hpp>
#include <anyplug_interfaces/srv/set_safe_wall_enable.hpp>
#include <anyplug_interfaces/srv/set_tool_power.hpp>
#include <anyplug_interfaces/srv/set_tool_mode.hpp>
#include <anyplug_interfaces/srv/set_back_distance.hpp>
#include <anyplug_interfaces/srv/set_post_collision_mode.hpp>
#include <anyplug_interfaces/srv/set_user.hpp>
#include <anyplug_interfaces/srv/set_tool.hpp>
#include <anyplug_interfaces/srv/calc_user.hpp>
#include <anyplug_interfaces/srv/calc_tool.hpp>
#include <anyplug_interfaces/srv/get_input_bool.hpp>
#include <anyplug_interfaces/srv/get_input_int.hpp>
#include <anyplug_interfaces/srv/get_input_float.hpp>
#include <anyplug_interfaces/srv/get_output_bool.hpp>
#include <anyplug_interfaces/srv/get_output_int.hpp>
#include <anyplug_interfaces/srv/get_output_float.hpp>
#include <anyplug_interfaces/srv/set_output_bool.hpp>
#include <anyplug_interfaces/srv/set_output_int.hpp>
#include <anyplug_interfaces/srv/set_output_float.hpp>
#include <anyplug_interfaces/srv/mov_lio.hpp>
#include <anyplug_interfaces/srv/mov_jio.hpp>
#include <anyplug_interfaces/srv/arc.hpp>
#include <anyplug_interfaces/srv/circle.hpp>
#include <anyplug_interfaces/srv/move_jog.hpp>
#include <anyplug_interfaces/srv/stop_move_jog.hpp>
#include <anyplug_interfaces/srv/rel_mov_j_tool.hpp>
#include <anyplug_interfaces/srv/rel_mov_l_tool.hpp>
#include <anyplug_interfaces/srv/rel_mov_j_user.hpp>
#include <anyplug_interfaces/srv/rel_mov_l_user.hpp>
#include <anyplug_interfaces/srv/mov_j.hpp>
#include <anyplug_interfaces/srv/mov_l.hpp>
#include <anyplug_interfaces/srv/rel_joint_mov_j.hpp>
#include <anyplug_interfaces/srv/get_current_command_id.hpp>
#include <anyplug_interfaces/srv/servo_j.hpp>
#include <anyplug_interfaces/srv/servo_p.hpp>
#include <anyplug_interfaces/srv/enable_ft_sensor.hpp>
#include <anyplug_interfaces/srv/six_force_home.hpp>
#include <anyplug_interfaces/srv/get_force.hpp>
#include <anyplug_interfaces/srv/force_drive_mode.hpp>
#include <anyplug_interfaces/srv/force_drive_speed.hpp>
#include <anyplug_interfaces/srv/fc_force_mode.hpp>
#include <anyplug_interfaces/srv/fc_set_deviation.hpp>
#include <anyplug_interfaces/srv/fc_set_force_limit.hpp>
#include <anyplug_interfaces/srv/fc_set_mass.hpp>
#include <anyplug_interfaces/srv/fc_set_stiffness.hpp>
#include <anyplug_interfaces/srv/fc_set_damping.hpp>
#include <anyplug_interfaces/srv/fc_off.hpp>
#include <anyplug_interfaces/srv/fc_set_force_speed_limit.hpp>
#include <anyplug_interfaces/srv/fc_set_force.hpp>
#include <anyplug_interfaces/srv/set_fc_collision.hpp>
#include <anyplug_interfaces/srv/fc_collision_switch.hpp>
#include <anyplug_interfaces/srv/set_work_zone_enable.hpp>
#include <anyplug_interfaces/srv/get_tool_do.hpp>
#include <anyplug_interfaces/srv/reset_robot.hpp>
#include <anyplug_interfaces/srv/run_to.hpp>
#include <anyplug_interfaces/srv/start_rt_offset.hpp>
#include <anyplug_interfaces/srv/end_rt_offset.hpp>
#include <anyplug_interfaces/srv/get_error.hpp>
#include <anyplug_interfaces/srv/do_group_dec.hpp>
#include <anyplug_interfaces/srv/get_do_group_dec.hpp>
#include <anyplug_interfaces/srv/di_group_dec.hpp>
#include <anyplug_interfaces/srv/request_control.hpp>
#include <anyplug_interfaces/srv/check_odd_mov_l.hpp>
#include <anyplug_interfaces/srv/check_odd_mov_j.hpp>
#include <anyplug_interfaces/srv/check_odd_mov_c.hpp>

class CRRobotRos2 : public rclcpp::Node
{
public:
    CRRobotRos2();
    void init();
    void getJointState(double *point);
    bool isEnable() const;
    void checkDashboard();
    void enableOnStartup();
    bool isConnected() const;
    std::shared_ptr<const RealTimeData> feedback() const;
    void getToolVectorActual(double *val);

protected:
    /**
     * TCP
     */
    bool EnableRobot(const std::shared_ptr<anyplug_interfaces::srv::EnableRobot::Request> request, const std::shared_ptr<anyplug_interfaces::srv::EnableRobot::Response> response);
    bool DisableRobot(const std::shared_ptr<anyplug_interfaces::srv::DisableRobot::Request> request, const std::shared_ptr<anyplug_interfaces::srv::DisableRobot::Response> response);
    bool ClearError(const std::shared_ptr<anyplug_interfaces::srv::ClearError::Request> request, const std::shared_ptr<anyplug_interfaces::srv::ClearError::Response> response);
    bool SpeedFactor(const std::shared_ptr<anyplug_interfaces::srv::SpeedFactor::Request> request, const std::shared_ptr<anyplug_interfaces::srv::SpeedFactor::Response> response);
    bool User(const std::shared_ptr<anyplug_interfaces::srv::User::Request> request, const std::shared_ptr<anyplug_interfaces::srv::User::Response> response);
    bool Tool(const std::shared_ptr<anyplug_interfaces::srv::Tool::Request> request, const std::shared_ptr<anyplug_interfaces::srv::Tool::Response> response);
    bool RobotMode(const std::shared_ptr<anyplug_interfaces::srv::RobotMode::Request> request, const std::shared_ptr<anyplug_interfaces::srv::RobotMode::Response> response);
    bool SetPayload(const std::shared_ptr<anyplug_interfaces::srv::SetPayload::Request> request, const std::shared_ptr<anyplug_interfaces::srv::SetPayload::Response> response);
    bool DO(const std::shared_ptr<anyplug_interfaces::srv::DO::Request> request, const std::shared_ptr<anyplug_interfaces::srv::DO::Response> response);
    bool DOInstant(const std::shared_ptr<anyplug_interfaces::srv::DOInstant::Request> request, const std::shared_ptr<anyplug_interfaces::srv::DOInstant::Response> response);
    bool ToolDO(const std::shared_ptr<anyplug_interfaces::srv::ToolDO::Request> request, const std::shared_ptr<anyplug_interfaces::srv::ToolDO::Response> response);
    bool ToolDOInstant(const std::shared_ptr<anyplug_interfaces::srv::ToolDOInstant::Request> request, const std::shared_ptr<anyplug_interfaces::srv::ToolDOInstant::Response> response);
    bool AO(const std::shared_ptr<anyplug_interfaces::srv::AO::Request> request, const std::shared_ptr<anyplug_interfaces::srv::AO::Response> response);
    bool AOInstant(const std::shared_ptr<anyplug_interfaces::srv::AOInstant::Request> request, const std::shared_ptr<anyplug_interfaces::srv::AOInstant::Response> response);
    bool AccJ(const std::shared_ptr<anyplug_interfaces::srv::AccJ::Request> request, const std::shared_ptr<anyplug_interfaces::srv::AccJ::Response> response);
    bool AccL(const std::shared_ptr<anyplug_interfaces::srv::AccL::Request> request, const std::shared_ptr<anyplug_interfaces::srv::AccL::Response> response);
    bool VelJ(const std::shared_ptr<anyplug_interfaces::srv::VelJ::Request> request, const std::shared_ptr<anyplug_interfaces::srv::VelJ::Response> response);
    bool VelL(const std::shared_ptr<anyplug_interfaces::srv::VelL::Request> request, const std::shared_ptr<anyplug_interfaces::srv::VelL::Response> response);
    bool CP(const std::shared_ptr<anyplug_interfaces::srv::CP::Request> request, const std::shared_ptr<anyplug_interfaces::srv::CP::Response> response);
    bool PowerOn(const std::shared_ptr<anyplug_interfaces::srv::PowerOn::Request> request, const std::shared_ptr<anyplug_interfaces::srv::PowerOn::Response> response);
    bool RunScript(const std::shared_ptr<anyplug_interfaces::srv::RunScript::Request> request, const std::shared_ptr<anyplug_interfaces::srv::RunScript::Response> response);
    bool Stop(const std::shared_ptr<anyplug_interfaces::srv::Stop::Request> request, const std::shared_ptr<anyplug_interfaces::srv::Stop::Response> response);
    bool Pause(const std::shared_ptr<anyplug_interfaces::srv::Pause::Request> request, const std::shared_ptr<anyplug_interfaces::srv::Pause::Response> response);
    bool Continue(const std::shared_ptr<anyplug_interfaces::srv::Continue::Request> request, const std::shared_ptr<anyplug_interfaces::srv::Continue::Response> response);
    bool EnableSafeSkin(const std::shared_ptr<anyplug_interfaces::srv::EnableSafeSkin::Request> request, const std::shared_ptr<anyplug_interfaces::srv::EnableSafeSkin::Response> response);
    bool SetSafeSkin(const std::shared_ptr<anyplug_interfaces::srv::SetSafeSkin::Request> request, const std::shared_ptr<anyplug_interfaces::srv::SetSafeSkin::Response> response);
    bool GetStartPose(const std::shared_ptr<anyplug_interfaces::srv::GetStartPose::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetStartPose::Response> response);
    bool StartPath(const std::shared_ptr<anyplug_interfaces::srv::StartPath::Request> request, const std::shared_ptr<anyplug_interfaces::srv::StartPath::Response> response);
    bool PositiveKin(const std::shared_ptr<anyplug_interfaces::srv::PositiveKin::Request> request, const std::shared_ptr<anyplug_interfaces::srv::PositiveKin::Response> response);
    bool InverseKin(const std::shared_ptr<anyplug_interfaces::srv::InverseKin::Request> request, const std::shared_ptr<anyplug_interfaces::srv::InverseKin::Response> response);
    bool GetAngle(const std::shared_ptr<anyplug_interfaces::srv::GetAngle::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetAngle::Response> response);
    bool GetPose(const std::shared_ptr<anyplug_interfaces::srv::GetPose::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetPose::Response> response);
    bool EmergencyStop(const std::shared_ptr<anyplug_interfaces::srv::EmergencyStop::Request> request, const std::shared_ptr<anyplug_interfaces::srv::EmergencyStop::Response> response);
    bool SetCollisionLevel(const std::shared_ptr<anyplug_interfaces::srv::SetCollisionLevel::Request> request, const std::shared_ptr<anyplug_interfaces::srv::SetCollisionLevel::Response> response);
    bool ModbusRTUCreate(const std::shared_ptr<anyplug_interfaces::srv::ModbusRTUCreate::Request> request, const std::shared_ptr<anyplug_interfaces::srv::ModbusRTUCreate::Response> response);
    bool ModbusCreate(const std::shared_ptr<anyplug_interfaces::srv::ModbusCreate::Request> request, const std::shared_ptr<anyplug_interfaces::srv::ModbusCreate::Response> response);
    bool ModbusClose(const std::shared_ptr<anyplug_interfaces::srv::ModbusClose::Request> request, const std::shared_ptr<anyplug_interfaces::srv::ModbusClose::Response> response);
    bool GetInBits(const std::shared_ptr<anyplug_interfaces::srv::GetInBits::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetInBits::Response> response);
    bool GetInRegs(const std::shared_ptr<anyplug_interfaces::srv::GetInRegs::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetInRegs::Response> response);
    bool GetCoils(const std::shared_ptr<anyplug_interfaces::srv::GetCoils::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetCoils::Response> response);
    bool SetCoils(const std::shared_ptr<anyplug_interfaces::srv::SetCoils::Request> request, const std::shared_ptr<anyplug_interfaces::srv::SetCoils::Response> response);
    bool GetHoldRegs(const std::shared_ptr<anyplug_interfaces::srv::GetHoldRegs::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetHoldRegs::Response> response);
    bool SetHoldRegs(const std::shared_ptr<anyplug_interfaces::srv::SetHoldRegs::Request> request, const std::shared_ptr<anyplug_interfaces::srv::SetHoldRegs::Response> response);
    bool GetErrorID(const std::shared_ptr<anyplug_interfaces::srv::GetErrorID::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetErrorID::Response> response);
    bool DI(const std::shared_ptr<anyplug_interfaces::srv::DI::Request> request, const std::shared_ptr<anyplug_interfaces::srv::DI::Response> response);
    bool ToolDI(const std::shared_ptr<anyplug_interfaces::srv::ToolDI::Request> request, const std::shared_ptr<anyplug_interfaces::srv::ToolDI::Response> response);
    bool AI(const std::shared_ptr<anyplug_interfaces::srv::AI::Request> request, const std::shared_ptr<anyplug_interfaces::srv::AI::Response> response);
    bool ToolAI(const std::shared_ptr<anyplug_interfaces::srv::ToolAI::Request> request, const std::shared_ptr<anyplug_interfaces::srv::ToolAI::Response> response);
    bool DIGroup(const std::shared_ptr<anyplug_interfaces::srv::DIGroup::Request> request, const std::shared_ptr<anyplug_interfaces::srv::DIGroup::Response> response);
    bool DOGroup(const std::shared_ptr<anyplug_interfaces::srv::DOGroup::Request> request, const std::shared_ptr<anyplug_interfaces::srv::DOGroup::Response> response);
    bool BrakeControl(const std::shared_ptr<anyplug_interfaces::srv::BrakeControl::Request> request, const std::shared_ptr<anyplug_interfaces::srv::BrakeControl::Response> response);
    bool StartDrag(const std::shared_ptr<anyplug_interfaces::srv::StartDrag::Request> request, const std::shared_ptr<anyplug_interfaces::srv::StartDrag::Response> response);
    bool StopDrag(const std::shared_ptr<anyplug_interfaces::srv::StopDrag::Request> request, const std::shared_ptr<anyplug_interfaces::srv::StopDrag::Response> response);
    bool DragSensivity(const std::shared_ptr<anyplug_interfaces::srv::DragSensivity::Request> request, const std::shared_ptr<anyplug_interfaces::srv::DragSensivity::Response> response);
    bool GetDO(const std::shared_ptr<anyplug_interfaces::srv::GetDO::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetDO::Response> response);
    bool GetAO(const std::shared_ptr<anyplug_interfaces::srv::GetAO::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetAO::Response> response);
    bool GetDOGroup(const std::shared_ptr<anyplug_interfaces::srv::GetDOGroup::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetDOGroup::Response> response);
    bool SetTool485(const std::shared_ptr<anyplug_interfaces::srv::SetTool485::Request> request, const std::shared_ptr<anyplug_interfaces::srv::SetTool485::Response> response);
    bool SetSafeWallEnable(const std::shared_ptr<anyplug_interfaces::srv::SetSafeWallEnable::Request> request, const std::shared_ptr<anyplug_interfaces::srv::SetSafeWallEnable::Response> response);
    bool SetToolPower(const std::shared_ptr<anyplug_interfaces::srv::SetToolPower::Request> request, const std::shared_ptr<anyplug_interfaces::srv::SetToolPower::Response> response);
    bool SetToolMode(const std::shared_ptr<anyplug_interfaces::srv::SetToolMode::Request> request, const std::shared_ptr<anyplug_interfaces::srv::SetToolMode::Response> response);
    bool SetBackDistance(const std::shared_ptr<anyplug_interfaces::srv::SetBackDistance::Request> request, const std::shared_ptr<anyplug_interfaces::srv::SetBackDistance::Response> response);
    bool SetPostCollisionMode(const std::shared_ptr<anyplug_interfaces::srv::SetPostCollisionMode::Request> request, const std::shared_ptr<anyplug_interfaces::srv::SetPostCollisionMode::Response> response);
    bool SetUser(const std::shared_ptr<anyplug_interfaces::srv::SetUser::Request> request, const std::shared_ptr<anyplug_interfaces::srv::SetUser::Response> response);
    bool SetTool(const std::shared_ptr<anyplug_interfaces::srv::SetTool::Request> request, const std::shared_ptr<anyplug_interfaces::srv::SetTool::Response> response);
    bool CalcUser(const std::shared_ptr<anyplug_interfaces::srv::CalcUser::Request> request, const std::shared_ptr<anyplug_interfaces::srv::CalcUser::Response> response);
    bool CalcTool(const std::shared_ptr<anyplug_interfaces::srv::CalcTool::Request> request, const std::shared_ptr<anyplug_interfaces::srv::CalcTool::Response> response);
    bool GetInputBool(const std::shared_ptr<anyplug_interfaces::srv::GetInputBool::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetInputBool::Response> response);
    bool GetInputInt(const std::shared_ptr<anyplug_interfaces::srv::GetInputInt::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetInputInt::Response> response);
    bool GetInputFloat(const std::shared_ptr<anyplug_interfaces::srv::GetInputFloat::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetInputFloat::Response> response);
    bool GetOutputBool(const std::shared_ptr<anyplug_interfaces::srv::GetOutputBool::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetOutputBool::Response> response);
    bool GetOutputInt(const std::shared_ptr<anyplug_interfaces::srv::GetOutputInt::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetOutputInt::Response> response);
    bool GetOutputFloat(const std::shared_ptr<anyplug_interfaces::srv::GetOutputFloat::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetOutputFloat::Response> response);
    bool SetOutputBool(const std::shared_ptr<anyplug_interfaces::srv::SetOutputBool::Request> request, const std::shared_ptr<anyplug_interfaces::srv::SetOutputBool::Response> response);
    bool SetOutputInt(const std::shared_ptr<anyplug_interfaces::srv::SetOutputInt::Request> request, const std::shared_ptr<anyplug_interfaces::srv::SetOutputInt::Response> response);
    bool SetOutputFloat(const std::shared_ptr<anyplug_interfaces::srv::SetOutputFloat::Request> request, const std::shared_ptr<anyplug_interfaces::srv::SetOutputFloat::Response> response);
    bool MovJ(const std::shared_ptr<anyplug_interfaces::srv::MovJ::Request> request, const std::shared_ptr<anyplug_interfaces::srv::MovJ::Response> response);
    bool MovL(const std::shared_ptr<anyplug_interfaces::srv::MovL::Request> request, const std::shared_ptr<anyplug_interfaces::srv::MovL::Response> response);
    bool MovLIO(const std::shared_ptr<anyplug_interfaces::srv::MovLIO::Request> request, const std::shared_ptr<anyplug_interfaces::srv::MovLIO::Response> response);
    bool MovJIO(const std::shared_ptr<anyplug_interfaces::srv::MovJIO::Request> request, const std::shared_ptr<anyplug_interfaces::srv::MovJIO::Response> response);
    bool Arc(const std::shared_ptr<anyplug_interfaces::srv::Arc::Request> request, const std::shared_ptr<anyplug_interfaces::srv::Arc::Response> response);
    bool Circle(const std::shared_ptr<anyplug_interfaces::srv::Circle::Request> request, const std::shared_ptr<anyplug_interfaces::srv::Circle::Response> response);
    bool MoveJog(const std::shared_ptr<anyplug_interfaces::srv::MoveJog::Request> request, const std::shared_ptr<anyplug_interfaces::srv::MoveJog::Response> response);
    bool StopMoveJog(const std::shared_ptr<anyplug_interfaces::srv::StopMoveJog::Request> request, const std::shared_ptr<anyplug_interfaces::srv::StopMoveJog::Response> response);
    bool RelMovJTool(const std::shared_ptr<anyplug_interfaces::srv::RelMovJTool::Request> request, const std::shared_ptr<anyplug_interfaces::srv::RelMovJTool::Response> response);
    bool RelMovLTool(const std::shared_ptr<anyplug_interfaces::srv::RelMovLTool::Request> request, const std::shared_ptr<anyplug_interfaces::srv::RelMovLTool::Response> response);
    bool RelMovJUser(const std::shared_ptr<anyplug_interfaces::srv::RelMovJUser::Request> request, const std::shared_ptr<anyplug_interfaces::srv::RelMovJUser::Response> response);
    bool RelMovLUser(const std::shared_ptr<anyplug_interfaces::srv::RelMovLUser::Request> request, const std::shared_ptr<anyplug_interfaces::srv::RelMovLUser::Response> response);
    bool RelJointMovJ(const std::shared_ptr<anyplug_interfaces::srv::RelJointMovJ::Request> request, const std::shared_ptr<anyplug_interfaces::srv::RelJointMovJ::Response> response);
    bool GetCurrentCommandId(const std::shared_ptr<anyplug_interfaces::srv::GetCurrentCommandId::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetCurrentCommandId::Response> response);
    bool ServoJ(const std::shared_ptr<anyplug_interfaces::srv::ServoJ::Request> request, const std::shared_ptr<anyplug_interfaces::srv::ServoJ::Response> response);
    bool ServoP(const std::shared_ptr<anyplug_interfaces::srv::ServoP::Request> request, const std::shared_ptr<anyplug_interfaces::srv::ServoP::Response> response);
    bool EnableFTSensor(const std::shared_ptr<anyplug_interfaces::srv::EnableFTSensor::Request> request, const std::shared_ptr<anyplug_interfaces::srv::EnableFTSensor::Response> response);
    bool SixForceHome(const std::shared_ptr<anyplug_interfaces::srv::SixForceHome::Request> request, const std::shared_ptr<anyplug_interfaces::srv::SixForceHome::Response> response);
    bool GetForce(const std::shared_ptr<anyplug_interfaces::srv::GetForce::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetForce::Response> response);
    bool ForceDriveMode(const std::shared_ptr<anyplug_interfaces::srv::ForceDriveMode::Request> request, const std::shared_ptr<anyplug_interfaces::srv::ForceDriveMode::Response> response);
    bool ForceDriveSpeed(const std::shared_ptr<anyplug_interfaces::srv::ForceDriveSpeed::Request> request, const std::shared_ptr<anyplug_interfaces::srv::ForceDriveSpeed::Response> response);
    bool FCForceMode(const std::shared_ptr<anyplug_interfaces::srv::FCForceMode::Request> request, const std::shared_ptr<anyplug_interfaces::srv::FCForceMode::Response> response);
    bool FCSetDeviation(const std::shared_ptr<anyplug_interfaces::srv::FCSetDeviation::Request> request, const std::shared_ptr<anyplug_interfaces::srv::FCSetDeviation::Response> response);
    bool FCSetForceLimit(const std::shared_ptr<anyplug_interfaces::srv::FCSetForceLimit::Request> request, const std::shared_ptr<anyplug_interfaces::srv::FCSetForceLimit::Response> response);
    bool FCSetMass(const std::shared_ptr<anyplug_interfaces::srv::FCSetMass::Request> request, const std::shared_ptr<anyplug_interfaces::srv::FCSetMass::Response> response);
    bool FCSetStiffness(const std::shared_ptr<anyplug_interfaces::srv::FCSetStiffness::Request> request, const std::shared_ptr<anyplug_interfaces::srv::FCSetStiffness::Response> response);
    bool FCSetDamping(const std::shared_ptr<anyplug_interfaces::srv::FCSetDamping::Request> request, const std::shared_ptr<anyplug_interfaces::srv::FCSetDamping::Response> response);
    bool FCOff(const std::shared_ptr<anyplug_interfaces::srv::FCOff::Request> request, const std::shared_ptr<anyplug_interfaces::srv::FCOff::Response> response);
    bool FCSetForceSpeedLimit(const std::shared_ptr<anyplug_interfaces::srv::FCSetForceSpeedLimit::Request> request, const std::shared_ptr<anyplug_interfaces::srv::FCSetForceSpeedLimit::Response> response);
    bool FCSetForce(const std::shared_ptr<anyplug_interfaces::srv::FCSetForce::Request> request, const std::shared_ptr<anyplug_interfaces::srv::FCSetForce::Response> response);
    bool SetFCCollision(const std::shared_ptr<anyplug_interfaces::srv::SetFCCollision::Request> request, const std::shared_ptr<anyplug_interfaces::srv::SetFCCollision::Response> response);
    bool FCCollisionSwitch(const std::shared_ptr<anyplug_interfaces::srv::FCCollisionSwitch::Request> request, const std::shared_ptr<anyplug_interfaces::srv::FCCollisionSwitch::Response> response);
    bool SetWorkZoneEnable(const std::shared_ptr<anyplug_interfaces::srv::SetWorkZoneEnable::Request> request, const std::shared_ptr<anyplug_interfaces::srv::SetWorkZoneEnable::Response> response);
    bool GetToolDO(const std::shared_ptr<anyplug_interfaces::srv::GetToolDO::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetToolDO::Response> response);
    bool ResetRobot(const std::shared_ptr<anyplug_interfaces::srv::ResetRobot::Request> request, const std::shared_ptr<anyplug_interfaces::srv::ResetRobot::Response> response);
    bool RunTo(const std::shared_ptr<anyplug_interfaces::srv::RunTo::Request> request, const std::shared_ptr<anyplug_interfaces::srv::RunTo::Response> response);
    bool StartRTOffset(const std::shared_ptr<anyplug_interfaces::srv::StartRTOffset::Request> request, const std::shared_ptr<anyplug_interfaces::srv::StartRTOffset::Response> response);
    bool EndRTOffset(const std::shared_ptr<anyplug_interfaces::srv::EndRTOffset::Request> request, const std::shared_ptr<anyplug_interfaces::srv::EndRTOffset::Response> response);
    bool GetError(const std::shared_ptr<anyplug_interfaces::srv::GetError::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetError::Response> response);
    bool DOGroupDEC(const std::shared_ptr<anyplug_interfaces::srv::DOGroupDEC::Request> request, const std::shared_ptr<anyplug_interfaces::srv::DOGroupDEC::Response> response);
    bool GetDOGroupDEC(const std::shared_ptr<anyplug_interfaces::srv::GetDOGroupDEC::Request> request, const std::shared_ptr<anyplug_interfaces::srv::GetDOGroupDEC::Response> response);
    bool DIGroupDEC(const std::shared_ptr<anyplug_interfaces::srv::DIGroupDEC::Request> request, const std::shared_ptr<anyplug_interfaces::srv::DIGroupDEC::Response> response);
    bool RequestControl(const std::shared_ptr<anyplug_interfaces::srv::RequestControl::Request> request, const std::shared_ptr<anyplug_interfaces::srv::RequestControl::Response> response);
    bool CheckOddMovL(const std::shared_ptr<anyplug_interfaces::srv::CheckOddMovL::Request> request, const std::shared_ptr<anyplug_interfaces::srv::CheckOddMovL::Response> response);
    bool CheckOddMovJ(const std::shared_ptr<anyplug_interfaces::srv::CheckOddMovJ::Request> request, const std::shared_ptr<anyplug_interfaces::srv::CheckOddMovJ::Response> response);
    bool CheckOddMovC(const std::shared_ptr<anyplug_interfaces::srv::CheckOddMovC::Request> request, const std::shared_ptr<anyplug_interfaces::srv::CheckOddMovC::Response> response);

private:
    rclcpp::TimerBase::SharedPtr kTimer;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr kPublisherInfo;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::EnableRobot>> kServiceEnableRobot;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::DisableRobot>> kServiceDisableRobot;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::ClearError>> kServiceClearError;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::SpeedFactor>> kServiceSpeedFactor;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::User>> kServiceUser;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::Tool>> kServiceTool;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::RobotMode>> kServiceRobotMode;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::SetPayload>> kServiceSetPayload;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::DO>> kServiceDO;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::DOInstant>> kServiceDOInstant;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::ToolDO>> kServiceToolDO;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::ToolDOInstant>> kServiceToolDOInstant;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::AO>> kServiceAO;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::AOInstant>> kServiceAOInstant;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::AccJ>> kServiceAccJ;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::AccL>> kServiceAccL;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::VelJ>> kServiceVelJ;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::VelL>> kServiceVelL;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::CP>> kServiceCP;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::PowerOn>> kServicePowerOn;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::RunScript>> kServiceRunScript;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::Stop>> kServiceStop;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::Pause>> kServicePause;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::Continue>> kServiceContinue;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::EnableSafeSkin>> kServiceEnableSafeSkin;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::SetSafeSkin>> kServiceSetSafeSkin;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetStartPose>> kServiceGetStartPose;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::StartPath>> kServiceStartPath;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::PositiveKin>> kServicePositiveKin;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::InverseKin>> kServiceInverseKin;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetPose>> kServiceGetPose;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetAngle>> kServiceGetAngle;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::SetCollisionLevel>> kServiceSetCollisionLevel;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::EmergencyStop>> kServiceEmergencyStop;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::ModbusRTUCreate>> kServiceModbusRTUCreate;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::ModbusCreate>> kServiceModbusCreate;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::ModbusClose>> kServiceModbusClose;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetInBits>> kServiceGetInBits;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetInRegs>> kServiceGetInRegs;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetCoils>> kServiceGetCoils;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::SetCoils>> kServiceSetCoils;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetHoldRegs>> kServiceGetHoldRegs;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::SetHoldRegs>> kServiceSetHoldRegs;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetErrorID>> kServiceGetErrorID;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::DI>> kServiceDI;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::ToolDI>> kServiceToolDI;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::AI>> kServiceAI;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::ToolAI>> kServiceToolAI;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::DIGroup>> kServiceDIGroup;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::DOGroup>> kServiceDOGroup;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::BrakeControl>> kServiceBrakeControl;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::StartDrag>> kServiceStartDrag;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::StopDrag>> kServiceStopDrag;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::DragSensivity>> kServiceDragSensivity;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetDO>> kServiceGetDO;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetAO>> kServiceGetAO;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetDOGroup>> kServiceGetDOGroup;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::SetTool485>> kServiceSetTool485;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::SetSafeWallEnable>> kServiceSetSafeWallEnable;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::SetToolPower>> kServiceSetToolPower;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::SetToolMode>> kServiceSetToolMode;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::SetBackDistance>> kServiceSetBackDistance;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::SetPostCollisionMode>> kServiceSetPostCollisionMode;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::SetUser>> kServiceSetUser;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::SetTool>> kServiceSetTool;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::CalcUser>> kServiceCalcUser;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::CalcTool>> kServiceCalcTool;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetInputBool>> kServiceGetInputBool;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetInputInt>> kServiceGetInputInt;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetInputFloat>> kServiceGetInputFloat;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetOutputBool>> kServiceGetOutputBool;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetOutputInt>> kServiceGetOutputInt;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetOutputFloat>> kServiceGetOutputFloat;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::SetOutputBool>> kServiceSetOutputBool;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::SetOutputInt>> kServiceSetOutputInt;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::SetOutputFloat>> kServiceSetOutputFloat;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::MovJ>> kServiceMovJ;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::MovL>> kServiceMovL;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::MovLIO>> kServiceMovLIO;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::MovJIO>> kServiceMovJIO;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::Arc>> kServiceArc;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::Circle>> kServiceCircle;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::MoveJog>> kServiceMoveJog;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::StopMoveJog>> kServiceStopMoveJog;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::RelMovJTool>> kServiceRelMovJTool;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::RelMovLTool>> kServiceRelMovLTool;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::RelMovJUser>> kServiceRelMovJUser;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::RelMovLUser>> kServiceRelMovLUser;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::RelJointMovJ>> kServiceRelJointMovJ;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetCurrentCommandId>> kServiceGetCurrentCommandId;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::ServoJ>> kServiceServoJ;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::ServoP>> kServiceServoP;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::EnableFTSensor>> kServiceEnableFTSensor;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::SixForceHome>> kServiceSixForceHome;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetForce>> kServiceGetForce;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::ForceDriveMode>> kServiceForceDriveMode;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::ForceDriveSpeed>> kServiceForceDriveSpeed;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::FCForceMode>> kServiceFCForceMode;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::FCSetDeviation>> kServiceFCSetDeviation;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::FCSetForceLimit>> kServiceFCSetForceLimit;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::FCSetMass>> kServiceFCSetMass;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::FCSetStiffness>> kServiceFCSetStiffness;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::FCSetDamping>> kServiceFCSetDamping;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::FCOff>> kServiceFCOff;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::FCSetForceSpeedLimit>> kServiceFCSetForceSpeedLimit;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::FCSetForce>> kServiceFCSetForce;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::SetFCCollision>> kServiceSetFCCollision;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::FCCollisionSwitch>> kServiceFCCollisionSwitch;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::SetWorkZoneEnable>> kServiceSetWorkZoneEnable;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetToolDO>> kServiceGetToolDO;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::ResetRobot>> kServiceResetRobot;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::RunTo>> kServiceRunTo;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::StartRTOffset>> kServiceStartRTOffset;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::EndRTOffset>> kServiceEndRTOffset;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetError>> kServiceGetError;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::DOGroupDEC>> kServiceDOGroupDEC;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::GetDOGroupDEC>> kServiceGetDOGroupDEC;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::DIGroupDEC>> kServiceDIGroupDEC;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::RequestControl>> kServiceRequestControl;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::CheckOddMovL>> kServiceCheckOddMovL;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::CheckOddMovJ>> kServiceCheckOddMovJ;
    std::shared_ptr<rclcpp::Service<anyplug_interfaces::srv::CheckOddMovC>> kServiceCheckOddMovC;

private:
    void pubFeedBackInfo();
    std::string kRobotName;
    std::shared_ptr<CRCommanderRos2> commander_;
    std::thread threadPubFeedBackInfo;
};

#endif // CRROBOTROS2_H
