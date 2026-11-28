// ---------------------------------------------------------------------------
// UDP transport.
//
// Non-blocking datagram socket with a configurable send buffer and an optional
// don't-fragment flag. The socket is RAII: it closes on destruction and is
// non-copyable, because a socket handle is an owned resource and sharing it
// between two objects would make the lifetime ambiguous.
//
// Platform abstraction: Winsock on Windows, POSIX sockets elsewhere. The two
// APIs are close enough that a single class with #ifdef blocks is clearer than
// two separate implementations behind an interface.
// ---------------------------------------------------------------------------

#pragma once

#include <cstddef>
#include <cstdint>

#ifdef _WIN32
#    include <winsock2.h>
#    include <ws2tcpip.h>
#else
#    include <arpa/inet.h>
#    include <fcntl.h>
#    include <netinet/in.h>
#    include <sys/socket.h>
#    include <unistd.h>
#endif

namespace fse
{
namespace transport
{

#ifdef _WIN32
using SocketHandle                    = SOCKET;
constexpr SocketHandle kInvalidSocket = INVALID_SOCKET;
#else
using SocketHandle                    = int;
constexpr SocketHandle kInvalidSocket = -1;
#endif

class UdpSocket
{
public:
    UdpSocket() = default;
    ~UdpSocket();

    UdpSocket(const UdpSocket&)            = delete;
    UdpSocket& operator=(const UdpSocket&) = delete;
    UdpSocket(UdpSocket&& other) noexcept;
    UdpSocket& operator=(UdpSocket&& other) noexcept;

    /// Open a socket and optionally bind to a port. Port 0 means "any port".
    bool open(std::uint16_t port = 0);

    /// Close the socket. Safe to call multiple times.
    void close();

    [[nodiscard]] bool is_open() const noexcept
    {
        return handle_ != kInvalidSocket;
    }

    /// Send data to a destination. Returns true on success.
    bool send_to(const std::uint8_t* data, std::size_t length, const char* host,
                 std::uint16_t port) noexcept;

    /// Receive data into a buffer. Returns the number of bytes received, or 0
    /// if no data is available (non-blocking) or an error occurred.
    std::size_t receive_from(std::uint8_t* buffer, std::size_t max_length) noexcept;

    /// Set the send buffer size (SO_SNDBUF).
    void set_send_buffer_size(std::size_t size) noexcept;

    /// Enable or disable the don't-fragment flag.
    void set_dont_fragment(bool enable) noexcept;

    /// Set non-blocking mode.
    void set_non_blocking(bool enable) noexcept;

    /// Get the bound port (useful when binding to port 0).
    [[nodiscard]] std::uint16_t bound_port() const noexcept;

private:
    SocketHandle handle_       = kInvalidSocket;
    bool         non_blocking_ = false;
};

/// Platform initialisation. On Windows, WSAStartup must be called before any
/// socket operation. This class handles it via RAII.
class SocketSystem
{
public:
    SocketSystem();
    ~SocketSystem();

    SocketSystem(const SocketSystem&)            = delete;
    SocketSystem& operator=(const SocketSystem&) = delete;

    [[nodiscard]] bool ok() const noexcept
    {
        return ok_;
    }

private:
    bool ok_ = false;
};

} // namespace transport
} // namespace fse