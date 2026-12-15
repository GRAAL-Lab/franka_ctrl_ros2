/** @file arm_command_parser.hpp */

#ifndef FER_TCP_BRIDGE_ARM_COMMAND_PARSER_HPP
#define FER_TCP_BRIDGE_ARM_COMMAND_PARSER_HPP

#include "fer_tcp_bridge/armprotocol.h"
#include "fer_msgs/srv/control_command.hpp"
#include "fer_msgs/service_client.hpp"
#include <rclcpp/rclcpp.hpp>

namespace fer {

/** @brief Validate binary ArmProtocol commands and forward them asynchronously to the ROS controller. */
class ArmCommandParser {
public:
    /**
     * @brief Bind a command parser and client to a node.
     * @param node Owning node, which must outlive this parser; its clock times service requests.
     */
    explicit ArmCommandParser(rclcpp::Node* node);

    /**
     * @brief Translate a binary command to a validated ROS request.
     * @param message Complete ArmProtocol command, including its payload length.
     * @param[out] request Reset and populated during parsing; use only when true is returned.
     * @return False for unsupported identifiers, lengths, frames, indices or nonfinite values.
     */
    static bool ParseCommand(
        const ArmProtocol::ArmCommandMessage& message, fer_msgs::srv::ControlCommand::Request& request);
    /**
     * @brief Parse a command and queue its ROS service request without blocking.
     * @param message Complete binary command to forward.
     * @return True when queued; false on invalid input, unavailable service or a full queue.
     */
    bool ParseAndSendCommand(const ArmProtocol::ArmCommandMessage& message);
    /** @brief Queue at most one streaming request in flight; successful references are not logged. */
    bool SendReference(const fer_msgs::srv::ControlCommand::Request& request);
    /** @brief True while a reference awaits its controller service response. */
    bool HasPendingReference() const;
    /** @brief True while any service requests await replies, used to fence mode handoffs. */
    bool HasPendingCommands() const
    {
        return !pendingCommands_.empty();
    }
    /** @brief Consume a reference rejection/timeout, which requires revoking UDP ownership. */
    bool TakeReferenceFailure();
    /** @brief Collect completed service replies and discard requests older than five node-clock seconds. */
    void CheckResponses();

private:
    using CommandClient = ServiceClient<fer_msgs::srv::ControlCommand>;
    /** @brief Outstanding service future with its send time in node-clock seconds. */
    struct PendingCommand {
        CommandClient::FutureAndRequestId future;
        double sendTime;
        bool reference;
    };

    /** @brief Send on the same ROS client so stop requests follow previously issued references. */
    bool SendCommand(CommandClient::Request::SharedPtr request, bool reference);

    rclcpp::Node* node_;
    CommandClient::SharedPtr controlCommandClient_;
    std::vector<PendingCommand> pendingCommands_;
    bool referenceFailed_ = false;
};

}

#endif
