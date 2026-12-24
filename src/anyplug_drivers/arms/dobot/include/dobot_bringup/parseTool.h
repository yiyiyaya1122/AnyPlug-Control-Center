/**
 ***********************************************************************************************************************
 *
 * @author qiufengwu TX_F
 * @date   2024/01/23
 * @date   2025/02/27
 *
 ***********************************************************************************************************************
 */
#ifndef PARSETOOL_HPP
#define PARSETOOL_HPP

#include <string>
#include <sstream>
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

namespace parseTool
{

    std::string parserenableRobotRequest2String(const std::shared_ptr<anyplug_interfaces::srv::EnableRobot::Request> request);

    std::string parserdisableRobotRequest2String(const std::shared_ptr<anyplug_interfaces::srv::DisableRobot::Request> request);

    std::string parserclearErrorRequest2String(const std::shared_ptr<anyplug_interfaces::srv::ClearError::Request> request);

    std::string parserspeedFactorRequest2String(const std::shared_ptr<anyplug_interfaces::srv::SpeedFactor::Request> request);

    std::string parseruserRequest2String(const std::shared_ptr<anyplug_interfaces::srv::User::Request> request);

    std::string parsertoolRequest2String(const std::shared_ptr<anyplug_interfaces::srv::Tool::Request> request);

    std::string parserrobotModeRequest2String(const std::shared_ptr<anyplug_interfaces::srv::RobotMode::Request> request);

    std::string parsersetPayloadRequest2String(const std::shared_ptr<anyplug_interfaces::srv::SetPayload::Request> request);

    std::string parserDORequest2String(const std::shared_ptr<anyplug_interfaces::srv::DO::Request> request);

    std::string parserDOInstantRequest2String(const std::shared_ptr<anyplug_interfaces::srv::DOInstant::Request> request);

    std::string parsertoolDORequest2String(const std::shared_ptr<anyplug_interfaces::srv::ToolDO::Request> request);

    std::string parsertoolDOInstantRequest2String(const std::shared_ptr<anyplug_interfaces::srv::ToolDOInstant::Request> request);

    std::string parserAORequest2String(const std::shared_ptr<anyplug_interfaces::srv::AO::Request> request);

    std::string parserAOInstantRequest2String(const std::shared_ptr<anyplug_interfaces::srv::AOInstant::Request> request);

    std::string parseraccJRequest2String(const std::shared_ptr<anyplug_interfaces::srv::AccJ::Request> request);

    std::string parseraccLRequest2String(const std::shared_ptr<anyplug_interfaces::srv::AccL::Request> request);

    std::string parservelJRequest2String(const std::shared_ptr<anyplug_interfaces::srv::VelJ::Request> request);

    std::string parservelLRequest2String(const std::shared_ptr<anyplug_interfaces::srv::VelL::Request> request);

    std::string parsercpRequest2String(const std::shared_ptr<anyplug_interfaces::srv::CP::Request> request);

    std::string parserpowerOnRequest2String(const std::shared_ptr<anyplug_interfaces::srv::PowerOn::Request> request);

    std::string parserrunScriptRequest2String(const std::shared_ptr<anyplug_interfaces::srv::RunScript::Request> request);

    std::string parserstopRequest2String(const std::shared_ptr<anyplug_interfaces::srv::Stop::Request> request);

    std::string parserpauseRequest2String(const std::shared_ptr<anyplug_interfaces::srv::Pause::Request> request);

    std::string parserContinueRequest2String(const std::shared_ptr<anyplug_interfaces::srv::Continue::Request> request);

    std::string parserEnableSafeSkinRequest2String(const std::shared_ptr<anyplug_interfaces::srv::EnableSafeSkin::Request> request);

    std::string parserSetSafeSkinRequest2String(const std::shared_ptr<anyplug_interfaces::srv::SetSafeSkin::Request> request);

    std::string parserGetStartPoseRequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetStartPose::Request> request);

    std::string parserStartPathRequest2String(const std::shared_ptr<anyplug_interfaces::srv::StartPath::Request> request);

    std::string parserPositiveKinRequest2String(const std::shared_ptr<anyplug_interfaces::srv::PositiveKin::Request> request);

    std::string parserInverseKinRequest2String(const std::shared_ptr<anyplug_interfaces::srv::InverseKin::Request> request);

    std::string parserGetAngleRequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetAngle::Request> request);

    std::string parserGetPoseRequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetPose::Request> request);

    std::string parserEmergencyStopRequest2String(const std::shared_ptr<anyplug_interfaces::srv::EmergencyStop::Request> request);

    std::string parsersetCollisionLevelRequest2String(const std::shared_ptr<anyplug_interfaces::srv::SetCollisionLevel::Request> request);

    std::string parserModbusRTUCreateRequest2String(const std::shared_ptr<anyplug_interfaces::srv::ModbusRTUCreate::Request> request);

    std::string parserModbusCreateRequest2String(const std::shared_ptr<anyplug_interfaces::srv::ModbusCreate::Request> request);

    std::string parserModbusCloseRequest2String(const std::shared_ptr<anyplug_interfaces::srv::ModbusClose::Request> request);

    std::string parserGetInBitsRequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetInBits::Request> request);

    std::string parserGetInRegsRequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetInRegs::Request> request);

    std::string parserGetCoilsRequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetCoils::Request> request);

    std::string parserSetCoilsRequest2String(const std::shared_ptr<anyplug_interfaces::srv::SetCoils::Request> request);

    std::string parserGetHoldRegsRequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetHoldRegs::Request> request);

    std::string parserSetHoldRegsRequest2String(const std::shared_ptr<anyplug_interfaces::srv::SetHoldRegs::Request> request);

    std::string parserGetErrorIDRequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetErrorID::Request> request);

    std::string parserDIRequest2String(const std::shared_ptr<anyplug_interfaces::srv::DI::Request> request);

    std::string parserAIRequest2String(const std::shared_ptr<anyplug_interfaces::srv::AI::Request> request);

    std::string parserDIGroupRequest2String(const std::shared_ptr<anyplug_interfaces::srv::DIGroup::Request> request);

    std::string parserdoGroupRequest2String(const std::shared_ptr<anyplug_interfaces::srv::DOGroup::Request> request);

    std::string parserbrakeControlRequest2String(const std::shared_ptr<anyplug_interfaces::srv::BrakeControl::Request> request);

    std::string parserstartDragRequest2String(const std::shared_ptr<anyplug_interfaces::srv::StartDrag::Request> request);

    std::string parserStopDragRequest2String(const std::shared_ptr<anyplug_interfaces::srv::StopDrag::Request> request);

    std::string parserDragSensivityRequest2String(const std::shared_ptr<anyplug_interfaces::srv::DragSensivity::Request> request);

    std::string parserGetDORequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetDO::Request> request);

    std::string parserGetAORequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetAO::Request> request);

    std::string parserGetDOGroupRequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetDOGroup::Request> request);

    std::string parserSetTool485Request2String(const std::shared_ptr<anyplug_interfaces::srv::SetTool485::Request> request);

    std::string parserSetSafeWallEnableRequest2String(const std::shared_ptr<anyplug_interfaces::srv::SetSafeWallEnable::Request> request);

    std::string parserSetToolPowerRequest2String(const std::shared_ptr<anyplug_interfaces::srv::SetToolPower::Request> request);

    std::string parserSetToolModeRequest2String(const std::shared_ptr<anyplug_interfaces::srv::SetToolMode::Request> request);

    std::string parserSetBackDistanceRequest2String(const std::shared_ptr<anyplug_interfaces::srv::SetBackDistance::Request> request);

    std::string parserSetPostCollisionModeRequest2String(const std::shared_ptr<anyplug_interfaces::srv::SetPostCollisionMode::Request> request);

    std::string parserSetUserRequest2String(const std::shared_ptr<anyplug_interfaces::srv::SetUser::Request> request);

    std::string parserSetToolRequest2String(const std::shared_ptr<anyplug_interfaces::srv::SetTool::Request> request);

    std::string parserCalcUserRequest2String(const std::shared_ptr<anyplug_interfaces::srv::CalcUser::Request> request);

    std::string parserCalcToolRequest2String(const std::shared_ptr<anyplug_interfaces::srv::CalcTool::Request> request);

    std::string parserGetInputboolRequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetInputBool::Request> request);

    std::string parserGetInputIntRequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetInputInt::Request> request);

    std::string parserGetInputFloatRequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetInputFloat::Request> request);

    std::string parserGetOutputboolRequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetOutputBool::Request> request);

    std::string parserGetOutputIntRequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetOutputInt::Request> request);

    std::string parserGetOutputFloatRequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetOutputFloat::Request> request);

    std::string parserSetOutputboolRequest2String(const std::shared_ptr<anyplug_interfaces::srv::SetOutputBool::Request> request);

    std::string parserSetOutputIntRequest2String(const std::shared_ptr<anyplug_interfaces::srv::SetOutputInt::Request> request);

    std::string parserSetOutputFloatRequest2String(const std::shared_ptr<anyplug_interfaces::srv::SetOutputFloat::Request> request);

    std::string parsermovJRequest2String(const std::shared_ptr<anyplug_interfaces::srv::MovJ::Request> request);

    std::string parsermovLRequest2String(const std::shared_ptr<anyplug_interfaces::srv::MovL::Request> request);

    std::string parserMovLIORequest2String(const std::shared_ptr<anyplug_interfaces::srv::MovLIO::Request> request);

    std::string parserMovJIORequest2String(const std::shared_ptr<anyplug_interfaces::srv::MovJIO::Request> request);

    std::string parserArcRequest2String(const std::shared_ptr<anyplug_interfaces::srv::Arc::Request> request);

    std::string parsermoveJogRequest2String(const std::shared_ptr<anyplug_interfaces::srv::MoveJog::Request> request);

    std::string parserStopMoveJogRequest2String(const std::shared_ptr<anyplug_interfaces::srv::StopMoveJog::Request> request);

    std::string parserRelMovJToolRequest2String(const std::shared_ptr<anyplug_interfaces::srv::RelMovJTool::Request> request);

    std::string parserRelMovLToolRequest2String(const std::shared_ptr<anyplug_interfaces::srv::RelMovLTool::Request> request);

    std::string parserRelMovJUserRequest2String(const std::shared_ptr<anyplug_interfaces::srv::RelMovJUser::Request> request);

    std::string parserRelMovLUserRequest2String(const std::shared_ptr<anyplug_interfaces::srv::RelMovLUser::Request> request);

    std::string parserrelJointMovJRequest2String(const std::shared_ptr<anyplug_interfaces::srv::RelJointMovJ::Request> request);

    std::string parserGetCurrentCommandIdRequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetCurrentCommandId::Request> request);

    std::string parserServoJRequest2String(const std::shared_ptr<anyplug_interfaces::srv::ServoJ::Request> request);

    std::string parserServoPRequest2String(const std::shared_ptr<anyplug_interfaces::srv::ServoP::Request> request);

    std::string parserCircleRequest2String(const std::shared_ptr<anyplug_interfaces::srv::Circle::Request> request);

    std::string parserToolAIRequest2String(const std::shared_ptr<anyplug_interfaces::srv::ToolAI::Request> request);

    std::string parserToolDIRequest2String(const std::shared_ptr<anyplug_interfaces::srv::ToolDI::Request> request);

    std::string parserEnableFTSensorRequest2String(const std::shared_ptr<anyplug_interfaces::srv::EnableFTSensor::Request> request);
    std::string parserSixForceHomeRequest2String(const std::shared_ptr<anyplug_interfaces::srv::SixForceHome::Request> request);
    std::string parserGetForceRequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetForce::Request> request);
    std::string parserForceDriveModeRequest2String(const std::shared_ptr<anyplug_interfaces::srv::ForceDriveMode::Request> request);
    std::string parserForceDriveSpeedRequest2String(const std::shared_ptr<anyplug_interfaces::srv::ForceDriveSpeed::Request> request);
    std::string parserFCForceModeRequest2String(const std::shared_ptr<anyplug_interfaces::srv::FCForceMode::Request> request);
    std::string parserFCSetDeviationRequest2String(const std::shared_ptr<anyplug_interfaces::srv::FCSetDeviation::Request> request);
    std::string parserFCSetForceLimitRequest2String(const std::shared_ptr<anyplug_interfaces::srv::FCSetForceLimit::Request> request);
    std::string parserFCSetMassRequest2String(const std::shared_ptr<anyplug_interfaces::srv::FCSetMass::Request> request);
    std::string parserFCSetStiffnessRequest2String(const std::shared_ptr<anyplug_interfaces::srv::FCSetStiffness::Request> request);
    std::string parserFCSetDampingRequest2String(const std::shared_ptr<anyplug_interfaces::srv::FCSetDamping::Request> request);
    std::string parserFCOffRequest2String(const std::shared_ptr<anyplug_interfaces::srv::FCOff::Request> request);
    std::string parserFCSetForceSpeedLimitRequest2String(const std::shared_ptr<anyplug_interfaces::srv::FCSetForceSpeedLimit::Request> request);
    std::string parserFCSetForceRequest2String(const std::shared_ptr<anyplug_interfaces::srv::FCSetForce::Request> request);
    std::string parserSetFCCollisionRequest2String(const std::shared_ptr<anyplug_interfaces::srv::SetFCCollision::Request> request);
    std::string parserFCCollisionSwitchRequest2String(const std::shared_ptr<anyplug_interfaces::srv::FCCollisionSwitch::Request> request);
    std::string parserSetWorkZoneEnableRequest2String(const std::shared_ptr<anyplug_interfaces::srv::SetWorkZoneEnable::Request> request);
    std::string parserGetToolDORequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetToolDO::Request> request);
    std::string parserResetRobotRequest2String(const std::shared_ptr<anyplug_interfaces::srv::ResetRobot::Request> request);
    std::string parserRunToRequest2String(const std::shared_ptr<anyplug_interfaces::srv::RunTo::Request> request);
    std::string parserStartRTOffsetRequest2String(const std::shared_ptr<anyplug_interfaces::srv::StartRTOffset::Request> request);
    std::string parserEndRTOffsetRequest2String(const std::shared_ptr<anyplug_interfaces::srv::EndRTOffset::Request> request);
    std::string parserGetErrorRequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetError::Request> request);
    std::string parserDOGroupDECRequest2String(const std::shared_ptr<anyplug_interfaces::srv::DOGroupDEC::Request> request);
    std::string parserGetDOGroupDECRequest2String(const std::shared_ptr<anyplug_interfaces::srv::GetDOGroupDEC::Request> request);
    std::string parserDIGroupDECRequest2String(const std::shared_ptr<anyplug_interfaces::srv::DIGroupDEC::Request> request);
    std::string parserRequestControlRequest2String(const std::shared_ptr<anyplug_interfaces::srv::RequestControl::Request> request);

    std::string parserCheckOddMovLRequest2String(const std::shared_ptr<anyplug_interfaces::srv::CheckOddMovL::Request> request);
    std::string parserCheckOddMovJRequest2String(const std::shared_ptr<anyplug_interfaces::srv::CheckOddMovJ::Request> request);
    std::string parserCheckOddMovCRequest2String(const std::shared_ptr<anyplug_interfaces::srv::CheckOddMovC::Request> request);

}

#endif // PARSETOOL_HPP