#include "fer_tcp_bridge/udp_reference_session.hpp"
#include <gtest/gtest.h>
#include <cstring>
#include <limits>
#include <vector>

namespace {

using namespace fer::UdpReferenceProtocol;
using fer::UdpReferenceSession;
using namespace std::chrono_literals;

std::vector<uint8_t> Packet(Type type, uint64_t session = 42, uint64_t sequence = 0)
{
    Header header { MAGIC, VERSION, type, session, sequence };
    std::vector<double> values(type == CARTESIAN_POSE ? 6 : 7, 0.1);
    std::vector<uint8_t> bytes(sizeof(header) + values.size() * sizeof(double));
    std::memcpy(bytes.data(), &header, sizeof(header));
    std::memcpy(bytes.data() + sizeof(header), values.data(), values.size() * sizeof(double));
    return bytes;
}

TEST(UdpReferenceSessionTest, MapsPositionsVelocitiesAndAbsoluteBasePose)
{
    UdpReferenceSession session;
    const auto now = UdpReferenceSession::Clock::now();
    session.Enable(42, now);
    uint64_t sequence = 0;
    for (auto type : { JOINT_POSITION, JOINT_VELOCITY, CARTESIAN_POSE }) {
        auto bytes = Packet(type, 42, sequence++);
        auto request = session.Accept(bytes.data(), bytes.size(), now);
        ASSERT_TRUE(request);
        EXPECT_EQ(request->move_type, request->ABSMOVE);
        EXPECT_EQ(request->frame_type, request->BASE);
        if (type == CARTESIAN_POSE) {
            EXPECT_EQ(request->command_type, "move_cartesian");
            EXPECT_EQ(request->target_position, (std::array<double, 3> { 0.1, 0.1, 0.1 }));
            EXPECT_EQ(request->target_orientation, (std::array<double, 3> { 0.1, 0.1, 0.1 }));
        } else {
            EXPECT_EQ(request->command_type, type == JOINT_POSITION ? "move_joints_pos" : "move_joints_vel");
            EXPECT_EQ(request->joint_setpoint, std::vector<double>(7, 0.1));
        }
    }
    EXPECT_EQ(session.State(), ArmProtocol::UDP_STREAMING);
}

TEST(UdpReferenceSessionTest, RequiresEnabledMatchingSessionAndStrictlyIncreasingSequences)
{
    UdpReferenceSession session;
    const auto now = UdpReferenceSession::Clock::now();
    auto bytes = Packet(JOINT_VELOCITY);
    EXPECT_FALSE(session.Accept(bytes.data(), bytes.size(), now));
    EXPECT_THROW(session.Enable(0, now), std::invalid_argument);
    session.Enable(42, now);
    EXPECT_EQ(session.State(), ArmProtocol::UDP_ARMED);
    EXPECT_TRUE(session.Accept(bytes.data(), bytes.size(), now));
    EXPECT_FALSE(session.Accept(bytes.data(), bytes.size(), now));
    bytes = Packet(JOINT_VELOCITY, 43, 100);
    EXPECT_FALSE(session.Accept(bytes.data(), bytes.size(), now));
    bytes = Packet(JOINT_VELOCITY, 42, 100);
    EXPECT_TRUE(session.Accept(bytes.data(), bytes.size(), now));
    bytes = Packet(JOINT_VELOCITY, 42, 99);
    EXPECT_FALSE(session.Accept(bytes.data(), bytes.size(), now));
    session.Disable();
    bytes = Packet(JOINT_VELOCITY, 42, 101);
    EXPECT_FALSE(session.Accept(bytes.data(), bytes.size(), now));
    session.Enable(43, now);
    EXPECT_FALSE(session.Accept(bytes.data(), bytes.size(), now));
    bytes = Packet(JOINT_VELOCITY, 43, 0);
    EXPECT_TRUE(session.Accept(bytes.data(), bytes.size(), now));
}

TEST(UdpReferenceSessionTest, InvalidDatagramsDoNotRefreshWatchdogOrConsumeSequence)
{
    const auto now = UdpReferenceSession::Clock::now();
    for (int mutation = 0; mutation < 8; ++mutation) {
        UdpReferenceSession session;
        session.Enable(42, now);
        auto bytes = Packet(JOINT_POSITION, 42, 1);
        switch (mutation) {
        case 0: bytes[0] ^= 1; break; // Magic.
        case 1: bytes[4] = 2; break; // Version.
        case 2: bytes[6] = 99; break; // Type.
        case 3: bytes.resize(sizeof(Header) - 1); break;
        case 4: bytes.pop_back(); break;
        case 5: bytes.push_back(0); break;
        case 6:
        case 7: {
            double value = mutation == 6 ? std::numeric_limits<double>::quiet_NaN()
                                        : std::numeric_limits<double>::infinity();
            std::memcpy(bytes.data() + sizeof(Header), &value, sizeof(value));
            break;
        }
        }
        EXPECT_FALSE(session.Accept(bytes.data(), bytes.size(), now + 90ms));
        EXPECT_TRUE(session.Expired(now + 100ms, 100ms));
        // Expiry is enforced by the bridge before receiving, not by Accept's decoder.
        bytes = Packet(JOINT_POSITION, 42, 1);
        EXPECT_TRUE(session.Accept(bytes.data(), bytes.size(), now + 90ms));
        EXPECT_FALSE(session.Expired(now + 100ms, 100ms));
        EXPECT_TRUE(session.Expired(now + 190ms, 100ms));
    }
}

TEST(UdpReferenceSessionTest, ArmedSessionExpiresBeforeItsFirstPacket)
{
    UdpReferenceSession session;
    const auto now = UdpReferenceSession::Clock::now();
    session.Enable(42, now);
    EXPECT_FALSE(session.Expired(now + 99ms, 100ms));
    EXPECT_TRUE(session.Expired(now + 100ms, 100ms));
    session.Disable();
    EXPECT_FALSE(session.Expired(now + 10s, 100ms));
}

}
