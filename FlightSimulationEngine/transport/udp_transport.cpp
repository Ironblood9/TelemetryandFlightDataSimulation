#include "transport/udp_transport.hpp"

#include <cstring>

namespace fse
{
namespace transport
{

// ---------------------------------------------------------------------------
// SocketSystem
// ---------------------------------------------------------------------------

SocketSystem::SocketSystem()
{
#ifdef _WIN32
    WSADATA wsa_data;
    ok_ = (WSAStartup(MAKEWORD(2, 2), &wsa_data) == 0);
#else
    ok_ = true;
#endif
}

SocketSystem::~SocketSystem()
{
#ifdef _WIN32
    if (ok_)
    {
        WSACleanup();
    }
#endif
}

// ---------------------------------------------------------------------------
// UdpSocket
// ---------------------------------------------------------------------------

UdpSocket::UdpSocket(UdpSocket&& other) noexcept
    : handle_(other.handle_), non_blocking_(other.non_blocking_)
{
    other.handle_       = kInvalidSocket;
    other.non_blocking_ = false;
}

UdpSocket& UdpSocket::operator=(UdpSocket&& other) noexcept
{
    if (this != &other)
    {
        close();
        handle_             = other.handle_;
        non_blocking_       = other.non_blocking_;
        other.handle_       = kInvalidSocket;
        other.non_blocking_ = false;
    }
    return *this;
}

UdpSocket::~UdpSocket()
{
    close();
}

bool UdpSocket::open(std::uint16_t port)
{
    close();

    handle_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (handle_ == kInvalidSocket)
    {
        return false;
    }

    // Allow address reuse for rapid restart.
    int reuse = 1;
    setsockopt(handle_, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse),
               sizeof(reuse));

    sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port        = htons(port);

    if (bind(handle_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0)
    {
        close();
        return false;
    }

    return true;
}

void UdpSocket::close()
{
    if (handle_ != kInvalidSocket)
    {
#ifdef _WIN32
        closesocket(handle_);
#else
        ::close(handle_);
#endif
        handle_ = kInvalidSocket;
    }
}

bool UdpSocket::send_to(const std::uint8_t* data, std::size_t length, const char* host,
                        std::uint16_t port) noexcept
{
    if (handle_ == kInvalidSocket)
    {
        return false;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port   = htons(port);

#ifdef _WIN32
    if (inet_pton(AF_INET, host, &addr.sin_addr) != 1)
    {
        return false;
    }
#else
    if (inet_pton(AF_INET, host, &addr.sin_addr) != 1)
    {
        return false;
    }
#endif

    const int sent = sendto(handle_, reinterpret_cast<const char*>(data), static_cast<int>(length),
                            0, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr));

    return sent == static_cast<int>(length);
}

std::size_t UdpSocket::receive_from(std::uint8_t* buffer, std::size_t max_length) noexcept
{
    if (handle_ == kInvalidSocket)
    {
        return 0;
    }

    sockaddr_in from{};
    socklen_t   from_len = sizeof(from);

    const int received =
        recvfrom(handle_, reinterpret_cast<char*>(buffer), static_cast<int>(max_length), 0,
                 reinterpret_cast<sockaddr*>(&from), &from_len);

    if (received <= 0)
    {
        return 0;
    }

    return static_cast<std::size_t>(received);
}

void UdpSocket::set_send_buffer_size(std::size_t size) noexcept
{
    if (handle_ == kInvalidSocket)
    {
        return;
    }

    const int buf_size = static_cast<int>(size);
    setsockopt(handle_, SOL_SOCKET, SO_SNDBUF, reinterpret_cast<const char*>(&buf_size),
               sizeof(buf_size));
}

void UdpSocket::set_dont_fragment(bool enable) noexcept
{
    if (handle_ == kInvalidSocket)
    {
        return;
    }

#ifdef _WIN32
    const DWORD val = enable ? 1 : 0;
    setsockopt(handle_, IPPROTO_IP, IP_DONTFRAGMENT, reinterpret_cast<const char*>(&val),
               sizeof(val));
#else
    int val = enable ? IP_PMTUDISC_DO : IP_PMTUDISC_DONT;
    setsockopt(handle_, IPPROTO_IP, IP_MTU_DISCOVER, &val, sizeof(val));
#endif
}

void UdpSocket::set_non_blocking(bool enable) noexcept
{
    if (handle_ == kInvalidSocket)
    {
        return;
    }

    non_blocking_ = enable;

#ifdef _WIN32
    u_long mode = enable ? 1 : 0;
    ioctlsocket(handle_, FIONBIO, &mode);
#else
    int flags = fcntl(handle_, F_GETFL, 0);
    if (flags >= 0)
    {
        if (enable)
        {
            flags |= O_NONBLOCK;
        }
        else
        {
            flags &= ~O_NONBLOCK;
        }
        fcntl(handle_, F_SETFL, flags);
    }
#endif
}

std::uint16_t UdpSocket::bound_port() const noexcept
{
    if (handle_ == kInvalidSocket)
    {
        return 0;
    }

    sockaddr_in addr{};
    socklen_t   len = sizeof(addr);
    if (getsockname(handle_, reinterpret_cast<sockaddr*>(&addr), &len) == 0)
    {
        return ntohs(addr.sin_port);
    }
    return 0;
}

} // namespace transport
} // namespace fse