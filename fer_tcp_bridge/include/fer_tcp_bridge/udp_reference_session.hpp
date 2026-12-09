/** @file udp_reference_session.hpp */

#ifndef FER_TCP_BRIDGE_UDP_REFERENCE_SESSION_HPP
#define FER_TCP_BRIDGE_UDP_REFERENCE_SESSION_HPP

#include "fer_tcp_bridge/armprotocol.h"
#include "fer_msgs/srv/control_command.hpp"
#include <chrono>
#include <optional>

namespace fer {

/** @brief Little-endian UDP reference wire ABI. One datagram contains one header and its values. */
namespace UdpReferenceProtocol {
inline constexpr uint32_t MAGIC = 0x55524546; // The four bytes "FERU".
inline constexpr uint16_t VERSION = 1;
enum Type : uint16_t { JOINT_POSITION = 1, JOINT_VELOCITY = 2, CARTESIAN_POSE = 3 };
#pragma pack(push, 1)
/** @brief Fresh TCP-issued session and strictly increasing sequence; sequence zero is allowed first. */
struct Header {
    uint32_t magic;
    uint16_t version;
    Type type;
    uint64_t session;
    uint64_t sequence;
};
#pragma pack(pop)
inline constexpr std::size_t MAX_DATAGRAM_SIZE = sizeof(Header) + 7 * sizeof(double);
static_assert(sizeof(Header) == 24 && MAX_DATAGRAM_SIZE == 80);
}

/**
 * @brief Validate a TCP-owned UDP reference session without socket or ROS executor dependencies.
 * @details The bridge pins the sender endpoint separately. Only valid, newer packets refresh the
 * steady-clock watchdog. Joint references have seven doubles; absolute BASE xyz/rpy has six.
 */
class UdpReferenceSession {
public:
    using Clock = std::chrono::steady_clock;
    /** @brief Arm a nonzero session, with the watchdog starting immediately, before the first packet. */
    void Enable(uint64_t session, Clock::time_point now);
    /** @brief Revoke the session so queued or delayed datagrams cannot resume motion. */
    void Disable();
    /** @brief Decode exact-size, finite references; reject wrong sessions, versions and old sequences. */
    std::optional<fer_msgs::srv::ControlCommand::Request> Accept(
        const uint8_t* bytes, std::size_t size, Clock::time_point now);
    /** @brief True if an armed or streaming session has received no valid packet within timeout. */
    bool Expired(Clock::time_point now, std::chrono::duration<double> timeout) const;
    /** @brief Current session token, or zero when off. */
    uint64_t Session() const
    {
        return session_;
    }
    /** @brief Current protocol ownership state. */
    ArmProtocol::UdpReferenceState State() const
    {
        return state_;
    }

private:
    uint64_t session_ = 0;
    uint64_t sequence_ = 0;
    ArmProtocol::UdpReferenceState state_ = ArmProtocol::UDP_OFF;
    Clock::time_point lastPacket_ {};
};

}

#endif
