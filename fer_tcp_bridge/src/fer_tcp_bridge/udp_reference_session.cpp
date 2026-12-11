#include "fer_tcp_bridge/udp_reference_session.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace fer {

void UdpReferenceSession::Enable(uint64_t session, Clock::time_point now)
{
    if (session == 0) {
        throw std::invalid_argument("UDP session must be nonzero");
    }
    session_ = session;
    sequence_ = 0;
    state_ = ArmProtocol::UDP_ARMED;
    lastPacket_ = now;
}

void UdpReferenceSession::Disable()
{
    session_ = 0;
    state_ = ArmProtocol::UDP_OFF;
}

std::optional<fer_msgs::srv::ControlCommand::Request> UdpReferenceSession::Accept(
    const uint8_t* bytes, std::size_t size, Clock::time_point now)
{
    using namespace UdpReferenceProtocol;
    if (state_ == ArmProtocol::UDP_OFF || size < sizeof(Header)) {
        return std::nullopt;
    }
    Header header;
    std::memcpy(&header, bytes, sizeof(header));
    if (header.magic != MAGIC || header.version != VERSION || header.session != session_
        || (state_ == ArmProtocol::UDP_STREAMING && header.sequence <= sequence_)) {
        return std::nullopt;
    }
    std::size_t valueCount = 7;
    fer_msgs::srv::ControlCommand::Request request;
    request.frame_type = request.BASE;
    switch (header.type) {
    case JOINT_POSITION:
        request.command_type = "move_joints_pos";
        break;
    case JOINT_VELOCITY:
        request.command_type = "move_joints_vel";
        break;
    case CARTESIAN_POSE:
        request.command_type = "move_cartesian";
        valueCount = 6;
        break;
    default:
        return std::nullopt;
    }
    if (size != sizeof(Header) + valueCount * sizeof(double)) {
        return std::nullopt;
    }
    std::array<double, 7> values {};
    std::memcpy(values.data(), bytes + sizeof(Header), valueCount * sizeof(double));
    if (!std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); })) {
        return std::nullopt;
    }
    if (header.type == CARTESIAN_POSE) {
        std::copy_n(values.begin(), 3, request.target_position.begin());
        std::copy_n(values.begin() + 3, 3, request.target_orientation.begin());
    } else {
        request.joint_setpoint.assign(values.begin(), values.end());
    }
    // Only accepted references advance the sequence and refresh the watchdog.
    sequence_ = header.sequence;
    lastPacket_ = now;
    state_ = ArmProtocol::UDP_STREAMING;
    return request;
}

bool UdpReferenceSession::Expired(Clock::time_point now, std::chrono::duration<double> timeout) const
{
    return state_ != ArmProtocol::UDP_OFF && now - lastPacket_ >= timeout;
}

}
