#include <dobot_bringup/tcp_socket.h>

TcpClient::TcpClient(std::string ip, uint16_t port) : fd_(-1), port_(port), ip_(std::move(ip)), is_connected_(false)
{
}

TcpClient::~TcpClient()
{
    close();
}

void TcpClient::close()
{
    if (fd_ >= 0)
    {
        ::close(fd_);
        is_connected_ = false;
        fd_ = -1;
    }
}

void TcpClient::connect()
{
    if (fd_ < 0)
    {
        fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        if (fd_ < 0)
            throw TcpClientException(toString() + std::string(" socket : ") + strerror(errno));
    }

    sockaddr_in addr = {};

    memset(&addr, 0, sizeof(addr));
    inet_pton(AF_INET, ip_.c_str(), &addr.sin_addr);
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port_);

    // Linux applies SO_SNDTIMEO to both connect() and send().
    const timeval send_timeout{1, 0};
    if (::setsockopt(fd_, SOL_SOCKET, SO_SNDTIMEO, &send_timeout, sizeof(send_timeout)) < 0 ||
        ::connect(fd_, (sockaddr *)&addr, sizeof(addr)) < 0)
    {
        const std::string reason = strerror(errno);
        close();
        throw TcpClientException(toString() + " connect: " + reason);
    }
    is_connected_ = true;

    RCLCPP_INFO(rclcpp::get_logger("TcpClient"), "connect successfully: %s", toString().c_str());
}

void TcpClient::disConnect()
{
    close();
}

bool TcpClient::isConnect() const
{
    return is_connected_;
}

void TcpClient::tcpSend(const void *buf, uint32_t len)
{
    if (!is_connected_)
        throw TcpClientException("tcp is disconnected");

    const auto *tmp = (const uint8_t *)buf;
    while (len)
    {
        int err = (int)::send(fd_, tmp, len, MSG_NOSIGNAL);
        if (err <= 0)
        {
            const std::string reason = err == 0 ? "no bytes sent" : strerror(errno);
            disConnect();
            throw TcpClientException(toString() + " send: " + reason);
        }
        len -= err;
        tmp += err;
    }
}

bool TcpClient::tcpRecv(void *buf, uint32_t len, uint32_t &has_read, uint32_t timeout)
{
    return receive(buf, len, has_read, timeout, true);
}

bool TcpClient::tcpRecvExact(void *buf, uint32_t len, uint32_t &has_read, uint32_t timeout)
{
    return receive(buf, len, has_read, timeout, false);
}

bool TcpClient::receive(void *buf, uint32_t len, uint32_t &has_read, uint32_t timeout, bool text_reply)
{
    uint8_t *tmp = (uint8_t *)buf;
    fd_set read_fds;
    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout);

    has_read = 0;
    while (len > 0)
    {
        FD_ZERO(&read_fds);
        FD_SET(fd_, &read_fds);

        const auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(deadline - Clock::now()).count();
        if (remaining <= 0)
            return false;
        timeval tv{remaining / 1000000, remaining % 1000000};
        int err = ::select(fd_ + 1, &read_fds, nullptr, nullptr, &tv);
        if (err < 0 && errno == EINTR)
            continue;
        if (err < 0)
        {
            disConnect();
            throw TcpClientException(toString() + std::string(" select() : ") + strerror(errno));
        }
        else if (err == 0)
        {
            return false;
        }

        err = (int)::read(fd_, tmp, len);
        if (err < 0)
        {
            disConnect();
            throw TcpClientException(toString() + std::string(" ::read() ") + strerror(errno));
        }
        else if (err == 0)
        {
            disConnect();
            throw TcpClientException(toString() + std::string(" tcp server has disconnected"));
        }

        has_read += err;
        
        if (text_reply && std::memchr(tmp, ';', err) != nullptr)
        {
            return true;
        }

        len -= err;
        tmp += err;
    }
    return true;
}

std::string TcpClient::toString()
{
    return ip_ + ":" + std::to_string(port_);
}
