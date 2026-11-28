// ---------------------------------------------------------------------------
// UDP transport tests.
//
// The transport is the boundary between the simulation and the network, and
// the only thing that matters here is that bytes go in on one side and come
// out the other, unchanged, on the loopback interface. Anything more than that
// is the protocol layer's job.
// ---------------------------------------------------------------------------

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <cstring>
#include <string>

#include "transport/udp_transport.hpp"

namespace fse
{
namespace transport
{
namespace
{

TEST(UdpTransport, SocketSystemInitialises)
{
    SocketSystem system;
    EXPECT_TRUE(system.ok());
}

TEST(UdpTransport, OpenAndClose)
{
    SocketSystem system;
    ASSERT_TRUE(system.ok());

    UdpSocket socket;
    EXPECT_FALSE(socket.is_open());

    EXPECT_TRUE(socket.open(0)); // bind to any port
    EXPECT_TRUE(socket.is_open());
    EXPECT_GT(socket.bound_port(), 0U);

    socket.close();
    EXPECT_FALSE(socket.is_open());

    // Double close is safe.
    socket.close();
    EXPECT_FALSE(socket.is_open());
}

TEST(UdpTransport, MoveSemantics)
{
    SocketSystem system;
    ASSERT_TRUE(system.ok());

    UdpSocket a;
    ASSERT_TRUE(a.open(0));
    const std::uint16_t port = a.bound_port();

    UdpSocket b = std::move(a);
    EXPECT_FALSE(a.is_open());
    EXPECT_TRUE(b.is_open());
    EXPECT_EQ(b.bound_port(), port);
}

TEST(UdpTransport, LoopbackSendAndReceive)
{
    SocketSystem system;
    ASSERT_TRUE(system.ok());

    // Receiver binds to a port.
    UdpSocket receiver;
    ASSERT_TRUE(receiver.open(0));
    const std::uint16_t recv_port = receiver.bound_port();
    receiver.set_non_blocking(true);

    // Sender binds to any port.
    UdpSocket sender;
    ASSERT_TRUE(sender.open(0));

    // Send a known payload.
    const char*       payload     = "hello, udp";
    const std::size_t payload_len = std::strlen(payload) + 1;

    EXPECT_TRUE(sender.send_to(reinterpret_cast<const std::uint8_t*>(payload), payload_len,
                               "127.0.0.1", recv_port));

    // Receive it (with a short spin to allow delivery).
    std::array<std::uint8_t, 256> buffer{};
    std::size_t                   received = 0;
    for (int i = 0; i < 1000 && received == 0; ++i)
    {
        received = receiver.receive_from(buffer.data(), buffer.size());
    }

    ASSERT_GT(received, 0U) << "no data received on loopback";
    EXPECT_EQ(received, payload_len);
    EXPECT_STREQ(reinterpret_cast<const char*>(buffer.data()), payload);
}

TEST(UdpTransport, SendBufferCanBeSet)
{
    SocketSystem system;
    ASSERT_TRUE(system.ok());

    UdpSocket socket;
    ASSERT_TRUE(socket.open(0));

    // Setting the buffer size must not fail. The OS may clamp it, but the call
    // must succeed.
    socket.set_send_buffer_size(65536);
    EXPECT_TRUE(socket.is_open());
}

TEST(UdpTransport, DontFragmentCanBeSet)
{
    SocketSystem system;
    ASSERT_TRUE(system.ok());

    UdpSocket socket;
    ASSERT_TRUE(socket.open(0));

    // Enabling and disabling the DF bit must not close the socket or fail.
    socket.set_dont_fragment(true);
    EXPECT_TRUE(socket.is_open());
    socket.set_dont_fragment(false);
    EXPECT_TRUE(socket.is_open());
}

TEST(UdpTransport, ReceiveOnEmptySocketReturnsZero)
{
    SocketSystem system;
    ASSERT_TRUE(system.ok());

    UdpSocket socket;
    ASSERT_TRUE(socket.open(0));
    socket.set_non_blocking(true);

    std::array<std::uint8_t, 256> buffer{};
    const std::size_t             received = socket.receive_from(buffer.data(), buffer.size());
    EXPECT_EQ(received, 0U) << "non-blocking receive on empty socket should return 0";
}

TEST(UdpTransport, SendToInvalidHostFails)
{
    SocketSystem system;
    ASSERT_TRUE(system.ok());

    UdpSocket socket;
    ASSERT_TRUE(socket.open(0));

    const char* payload = "test";
    const bool  result =
        socket.send_to(reinterpret_cast<const std::uint8_t*>(payload), 4, "999.999.999.999", 12345);
    EXPECT_FALSE(result) << "send to an invalid host should fail";
}

} // namespace
} // namespace transport
} // namespace fse