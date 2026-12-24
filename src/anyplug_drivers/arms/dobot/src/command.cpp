#include <dobot_bringup/command.h>
#include <iostream>
#include <chrono>
#include <cstdlib>
#include <limits>
#include <cmath>
#include <array>
#include <thread>
#include <rclcpp/rclcpp.hpp>
CRCommanderRos2::CRCommanderRos2(const std::string &ip)
    : current_joint_{}, tool_vector_{}, is_running_(false)
{
    is_running_ = false;
    real_time_tcp_ = std::make_shared<TcpClient>(ip, 30004);
    dash_board_tcp_ = std::make_shared<TcpClient>(ip, 29999);
}

CRCommanderRos2::~CRCommanderRos2()
{
    is_running_ = false;
    if (thread_ && thread_->joinable())
        thread_->join();
}

void CRCommanderRos2::getCurrentJointStatus(double *joint)
{
    mutex_.lock();
    memcpy(joint, current_joint_, sizeof(current_joint_));
    mutex_.unlock();
}

void CRCommanderRos2::getToolVectorActual(double *val)
{
    mutex_.lock();
    memcpy(val, tool_vector_, sizeof(tool_vector_));
    mutex_.unlock();
}

void CRCommanderRos2::recvTask()
{
    static_assert(sizeof(RealTimeData) == 1440, "Unexpected DOBOT V4 feedback layout");
    constexpr uint16_t extended_size = 1680;
    constexpr uint64_t marker = 0x0123456789ABCDEFULL;
    std::array<uint8_t, extended_size> wire{};
    while (is_running_)
    {
        if (real_time_tcp_->isConnect())
        {
            try
            {
                RealTimeData frame{};
                uint32_t header_received = 0, body_received = 0;
                constexpr uint32_t header_size = 2;
                const bool header_ok = real_time_tcp_->tcpRecvExact(wire.data(), header_size, header_received, 1000);
                const uint16_t length = header_ok
                    ? static_cast<uint16_t>(wire[0] | (static_cast<uint16_t>(wire[1]) << 8)) : 0;
                const bool supported = length == sizeof(frame) || length == extended_size;
                const bool complete = supported && real_time_tcp_->tcpRecvExact(
                    wire.data() + header_size, length - header_size, body_received, 1000);
                const uint32_t received = header_received + body_received;
                if (complete)
                {
                    // The PULSA 7 capture matches the V4 offsets for mode, joints and TCP.
                    // Consume the whole extended frame so the next header stays aligned.
                    memcpy(&frame, wire.data(), sizeof(frame));
                }
                bool valid = complete && received == length && frame.test_value == marker;
                for (std::size_t i = 0; valid && i < 6; ++i)
                {
                    valid = std::isfinite(frame.q_actual[i]) && std::isfinite(frame.tool_vector_actual[i]);
                }
                if (!valid)
                {
                    {
                        std::lock_guard<std::mutex> lock(mutex_);
                        real_time_data_.reset();
                    }
                    if (header_ok && !supported)
                    {
                        RCLCPP_WARN(rclcpp::get_logger("CRCommanderRos2"),
                            "Unsupported DOBOT feedback length: %u bytes", static_cast<unsigned>(length));
                    }
                    else if (complete)
                    {
                        RCLCPP_WARN(rclcpp::get_logger("CRCommanderRos2"),
                            "Invalid DOBOT feedback: length=%u, marker=0x%016llx",
                            static_cast<unsigned>(length), static_cast<unsigned long long>(frame.test_value));
                    }
                    else
                    {
                        RCLCPP_WARN(rclcpp::get_logger("CRCommanderRos2"),
                            "DOBOT feedback timeout: received %u of %u bytes",
                            static_cast<unsigned>(received),
                            static_cast<unsigned>(header_ok ? length : header_size));
                    }
                    // Drop the stream rather than treating the remainder of an invalid frame as a header.
                    real_time_tcp_->disConnect();
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                }
                else
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    for (std::size_t i = 0; i < 6; ++i)
                        current_joint_[i] = deg2Rad(frame.q_actual[i]);
                    memcpy(tool_vector_, frame.tool_vector_actual, sizeof(tool_vector_));
                    real_time_data_ = std::make_shared<RealTimeData>(frame);
                    last_feedback_ = std::chrono::steady_clock::now();
                }
            }
            catch (const TcpClientException &err)
            {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    real_time_data_.reset();
                }
                real_time_tcp_->disConnect();
                RCLCPP_ERROR(rclcpp::get_logger("CRCommanderRos2"), "tcp recv error: %s", err.what());
            }
        }
        else
        {
            try
            {
                real_time_tcp_->connect();
            }
            catch (const TcpClientException &err)
            {
                RCLCPP_ERROR(rclcpp::get_logger("CRCommanderRos2"), "tcp recv Error: %s", err.what());
                sleep(3);
            }
        }

    }
}

void CRCommanderRos2::init()
{
    try
    {
        is_running_ = true;
        thread_ = std::unique_ptr<std::thread>(new std::thread(&CRCommanderRos2::recvTask, this));
    }
    catch (const TcpClientException &err)
    {
        RCLCPP_ERROR(rclcpp::get_logger("CRCommanderRos2"), "Commander: %s", err.what());
    }
}
namespace
{
constexpr int32_t dashboard_unavailable = -32002;
constexpr int32_t command_outcome_unknown = -32001;
constexpr uint32_t reply_timeout_ms = 1000;
}

void CRCommanderRos2::exchangeDashboard(const std::string &cmd, int32_t &err_id, std::string &result)
{
    const auto logger = rclcpp::get_logger("CRCommanderRos2");
    RCLCPP_INFO(logger, "tcp send cmd : %s", cmd.c_str());
    dash_board_tcp_->tcpSend(cmd.data(), cmd.size());

    std::array<char, 4096> buffer{};
    uint32_t received = 0;
    const bool complete = dash_board_tcp_->tcpRecv(buffer.data(), buffer.size(), received, reply_timeout_ms);
    const std::string reply(buffer.data(), received);
    const auto end = reply.find(';');
    if (!complete || end == std::string::npos)
    {
        throw TcpClientException("No complete reply on port 29999 (" +
            std::to_string(received) + " bytes): " + reply);
    }

    // V4 returns ErrorID,{result},Command(...);
    RCLCPP_INFO(logger, "tcp recv feedback : %s", reply.c_str());
    char *code_end = nullptr;
    errno = 0;
    const long code = std::strtol(reply.c_str(), &code_end, 10);
    const auto result_start = reply.find('{');
    const auto result_end = reply.rfind('}', end);
    const auto separator = reply.find(',');
    if (reply.c_str() == code_end || errno == ERANGE ||
        code < std::numeric_limits<int32_t>::min() || code > std::numeric_limits<int32_t>::max() ||
        separator != static_cast<std::size_t>(code_end - reply.c_str()) ||
        result_start == std::string::npos || result_end == std::string::npos ||
        result_start >= result_end || result_end >= end)
    {
        throw TcpClientException("Malformed controller reply: " + reply);
    }
    err_id = static_cast<int32_t>(code);
    result = reply.substr(result_start, result_end - result_start + 1);
}

void CRCommanderRos2::disconnectDashboard()
{
    dashboard_ready_ = false;
    dash_board_tcp_->disConnect();
}

void CRCommanderRos2::checkDashboard()
{
    if (dashboard_ready_ || !getRealData())
        return;

    try
    {
        dash_board_tcp_->connect();
        int32_t error = dashboard_unavailable;
        std::string mode;
        exchangeDashboard("RobotMode()", error, mode);
        if (error != 0)
            throw TcpClientException("RobotMode() returned " + std::to_string(error));
        dashboard_ready_ = true;
    }
    catch (const TcpClientException &err)
    {
        disconnectDashboard();
        RCLCPP_WARN(rclcpp::get_logger("CRCommanderRos2"),
            "Command channel unavailable. Check TCP/IP remote control and other clients: %s", err.what());
    }
}

bool CRCommanderRos2::callRosService(const std::string cmd, int32_t &err_id)
{
    std::string result;
    return callRosService_f(cmd, err_id, result);
}

bool CRCommanderRos2::callRosService_f(const std::string cmd, int32_t &err_id, std::string &result)
{
    result.clear();
    if (!dash_board_tcp_->isConnect())
    {
        err_id = dashboard_unavailable;
        return false;
    }

    try
    {
        exchangeDashboard(cmd, err_id, result);
        return true;
    }
    catch (const TcpClientException &err)
    {
        // A late reply on this stream belongs to the previous request. Never resend it.
        disconnectDashboard();
        RCLCPP_ERROR(rclcpp::get_logger("CRCommanderRos2"),
            "Command outcome unknown for %s: %s", cmd.c_str(), err.what());
        err_id = command_outcome_unknown;
        return false;
    }
}

bool CRCommanderRos2::isEnable() const
{
    const auto feedback = getRealData();
    return feedback && feedback->robot_mode == 5;
}

bool CRCommanderRos2::isConnected() const
{
    return dashboard_ready_ && real_time_tcp_->isConnect();
}

uint16_t CRCommanderRos2::getRobotMode() const
{
    const auto feedback = getRealData();
    return feedback ? feedback->robot_mode : 0;
}

std::shared_ptr<const RealTimeData> CRCommanderRos2::getRealData() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!real_time_data_ || std::chrono::steady_clock::now() - last_feedback_ >= std::chrono::seconds(1))
        return nullptr;
    return real_time_data_;
}
