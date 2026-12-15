#include "fer_tcp_bridge/franka_tcp_bridge.hpp"
#include "fer_msgs/conversions.hpp"
#include "fer_msgs/fer_defines.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <random>
#include <rclcpp/create_timer.hpp>

using boost::asio::ip::tcp;
using boost::asio::ip::udp;
namespace fer {
namespace {

// Bound work and memory per client so socket polling cannot monopolize the ROS executor.
constexpr int MAX_COMMANDS_PER_CYCLE = 8;
constexpr std::size_t RECEIVE_CHUNK_SIZE = 512;
constexpr std::size_t MAX_RECEIVE_BUFFER_SIZE = 4096;
constexpr std::size_t MAX_SEND_BUFFER_SIZE = 65536;
constexpr int MAX_DATAGRAMS_PER_CYCLE = 64;
constexpr auto FEEDBACK_TIMEOUT = std::chrono::milliseconds(500);

}

FrankaTCPBridge::FrankaTCPBridge()
    : Node("tcp_bridge_node")
    , acceptor_(ioContext_)
    , socket_(ioContext_)
    , udpSocket_(ioContext_)
    , armCommandParser_(this)
{
    InitializeROSInterfaces();
}

void FrankaTCPBridge::InitializeROSInterfaces()
{
    const bool isSim = declare_parameter("isSim", false);
    set_parameter(rclcpp::Parameter("use_sim_time", isSim));
    std::string host = declare_parameter("host", "127.0.0.1");
    int port = declare_parameter("port", 9999);
    if (port < 1 || port > 65535) {
        throw std::invalid_argument("TCP port must be in 1..65535");
    }
    tcp::endpoint endpoint(boost::asio::ip::make_address(host), static_cast<uint16_t>(port));
    acceptor_.open(endpoint.protocol());
    acceptor_.set_option(tcp::acceptor::reuse_address(true));
    acceptor_.bind(endpoint);
    acceptor_.listen();
    acceptor_.non_blocking(true);

    std::string udpHost = declare_parameter("udp_host", host);
    int udpPort = declare_parameter("udp_port", 10000);
    double udpRate = declare_parameter("udp_reference_rate", 250.0);
    double udpTimeout = declare_parameter("udp_timeout", 0.3);
    if (udpPort < 1 || udpPort > 65535 || !std::isfinite(udpRate) || udpRate < 1.0 || udpRate > 1000.0
        || !std::isfinite(udpTimeout) || udpTimeout < 2.0 / udpRate) {
        throw std::invalid_argument(
            "Use UDP port 1..65535, udp_reference_rate 1..1000 Hz, and udp_timeout >= 2/rate seconds");
    }
    udpTimeout_ = std::chrono::duration<double>(udpTimeout);
    udp::endpoint udpEndpoint(boost::asio::ip::make_address(udpHost), static_cast<uint16_t>(udpPort));
    udpSocket_.open(udpEndpoint.protocol());
    udpSocket_.bind(udpEndpoint);
    udpSocket_.non_blocking(true);

    stateDataSub_ = create_subscription<fer_msgs::msg::StateData>(topicnames::state_data,
        rclcpp::SensorDataQoS().keep_last(1),
        [this](fer_msgs::msg::StateData::ConstSharedPtr message) { HandleStateData(*message); });
    controlDataSub_ = create_subscription<fer_msgs::msg::ControlData>(topicnames::ctrl_data,
        rclcpp::QoS(1).reliable(),
        [this](fer_msgs::msg::ControlData::ConstSharedPtr message) { HandleControlData(*message); });
    gripperStateSub_ = create_subscription<fer_msgs::msg::GripperState>(topicnames::gripper_state,
        rclcpp::QoS(1).reliable(),
        [this](fer_msgs::msg::GripperState::ConstSharedPtr message) { HandleGripperState(*message); });
    commandsTimer_ = create_wall_timer(std::chrono::milliseconds(10),
        std::bind(&FrankaTCPBridge::CommandLoop, this));
    udpTimer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                     std::chrono::duration<double>(1.0 / udpRate)),
        std::bind(&FrankaTCPBridge::UdpLoop, this));
    feedbackTimer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(0.01),
        std::bind(&FrankaTCPBridge::FeedbackLoop, this));
    RCLCPP_INFO(get_logger(), "[TCP Bridge] Binary ArmProtocol listening on %s:%d", host.c_str(), port);
    RCLCPP_INFO(get_logger(), "[TCP Bridge] UDP references bound to %s:%d (off until TCP enables)",
        udpHost.c_str(), udpPort);
}

void FrankaTCPBridge::CommandLoop()
{
    armCommandParser_.CheckResponses();
    if (!connected_) {
        boost::system::error_code error;
        acceptor_.accept(socket_, error);
        if (error == boost::asio::error::would_block || error == boost::asio::error::try_again) {
            return;
        }
        if (error) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000, "[TCP Bridge] Accept: %s", error.message().c_str());
            return;
        }
        socket_.non_blocking(true);
        connected_ = true;
        newFeedback_ = newControl_ = newGripper_ = true;
        QueueUdpStatus();
        RCLCPP_INFO(get_logger(), "[TCP Bridge] Client connected");
    }
    for (int count = 0; count < MAX_COMMANDS_PER_CYCLE && connected_ && ReadCommandFrame(); ++count) {
        HandleCommand();
    }
    SendQueuedReports();
}

void FrankaTCPBridge::HandleCommand()
{
    using namespace ArmProtocol;
    if (commandMessage_.header.msgId == UDP_REFERENCE_ENABLE
        || commandMessage_.header.msgId == UDP_REFERENCE_DISABLE) {
        if (commandMessage_.header.length != 0) {
            RCLCPP_WARN(get_logger(), "[TCP Bridge] UDP mode commands require an empty payload");
            return;
        }
        if (commandMessage_.header.msgId == UDP_REFERENCE_DISABLE) {
            DisableUdp("TCP disabled streaming");
            QueueUdpStatus();
            return;
        }
        // Repeated enable is a status query; it must not rotate an active session or its watchdog.
        if (udpSession_.State() != UDP_OFF) {
            QueueUdpStatus();
            return;
        }
        const auto now = UdpReferenceSession::Clock::now();
        if (stopBarrier_ || armCommandParser_.HasPendingCommands() || controlData_.ctrl_state != "idle"
            || !stateData_.connected || !stateData_.control_active || stateData_.has_error
            || now - lastControl_ > FEEDBACK_TIMEOUT || now - lastState_ > FEEDBACK_TIMEOUT) {
            RCLCPP_WARN(get_logger(),
                "[TCP Bridge] UDP enable requires fresh, enabled idle control and no pending commands");
            QueueUdpStatus();
            return;
        }
        std::random_device random;
        uint64_t session = 0;
        while (session == 0) {
            session = (static_cast<uint64_t>(random()) << 32) | random();
        }
        udpSession_.Enable(session, now);
        udpSenderPinned_ = false;
        latestReference_.reset();
        QueueUdpStatus();
        return;
    }

    fer_msgs::srv::ControlCommand::Request request;
    if (!ArmCommandParser::ParseCommand(commandMessage_, request)) {
        RCLCPP_WARN(get_logger(), "[TCP Bridge] Unsupported command or invalid payload: %u",
            commandMessage_.header.msgId);
        return;
    }
    const bool isMotionCommand = request.command_type.compare(0, 5, "move_") == 0;
    const bool isInterruptCommand = request.command_type == "stop" || request.command_type == "disable"
        || request.command_type == "recover";
    const bool isLifecycleCommand = isInterruptCommand || request.command_type == "park"
        || request.command_type == "unpark" || request.command_type == "enable";
    const bool motionBlockedByUdp = isMotionCommand && udpSession_.State() != UDP_OFF;
    const bool commandWaitsForUdpStop
        = stopBarrier_ && (isMotionCommand || (isLifecycleCommand && !isInterruptCommand));
    if (motionBlockedByUdp || commandWaitsForUdpStop) {
        RCLCPP_WARN(get_logger(), "[TCP Bridge] Disable UDP and wait for its stop before sending TCP arm motion");
        QueueUdpStatus();
        return;
    }
    if (isLifecycleCommand) {
        DisableUdp("TCP arm command took control");
        SendPendingStop();
    }
    armCommandParser_.ParseAndSendCommand(commandMessage_);
}

void FrankaTCPBridge::UdpLoop()
{
    armCommandParser_.CheckResponses();
    if (armCommandParser_.TakeReferenceFailure()) {
        DisableUdp("Controller rejected or timed out a UDP reference");
    }
    auto now = UdpReferenceSession::Clock::now();
    if (udpSession_.Expired(now, udpTimeout_)) {
        DisableUdp("UDP reference watchdog expired");
    }
    if (udpSession_.State() != ArmProtocol::UDP_OFF
        && (now - lastControl_ > FEEDBACK_TIMEOUT || now - lastState_ > FEEDBACK_TIMEOUT)) {
        DisableUdp("Robot/controller feedback expired");
    }
    SendPendingStop();

    // One extra byte detects oversized datagrams even on systems that silently truncate receives.
    std::array<uint8_t, UdpReferenceProtocol::MAX_DATAGRAM_SIZE + 1> bytes;
    bool statusChanged = false;
    for (int count = 0; count < MAX_DATAGRAMS_PER_CYCLE; ++count) {
        udp::endpoint sender;
        boost::system::error_code error;
        auto size = udpSocket_.receive_from(boost::asio::buffer(bytes), sender, 0, error);
        if (error == boost::asio::error::would_block || error == boost::asio::error::try_again) {
            break;
        }
        if (error && error != boost::asio::error::message_size) {
            DisableUdp("UDP socket receive failed");
            break;
        }
        if (error || size > UdpReferenceProtocol::MAX_DATAGRAM_SIZE
            || (udpSenderPinned_ && sender != udpSender_)) {
            continue;
        }
        auto previous = udpSession_.State();
        auto reference = udpSession_.Accept(bytes.data(), size, now);
        if (reference) {
            udpSender_ = sender;
            udpSenderPinned_ = true;
            // Replace unsent references so a busy ROS service cannot build up a backlog.
            latestReference_ = std::move(reference);
            statusChanged |= previous != udpSession_.State();
        }
    }
    if (statusChanged) {
        QueueUdpStatus();
    }
    if (latestReference_ && !armCommandParser_.HasPendingReference() && !stopBarrier_) {
        if (!armCommandParser_.SendReference(*latestReference_)) {
            DisableUdp("Controller service unavailable or command queue full");
        }
        latestReference_.reset();
    }
}

void FrankaTCPBridge::DisableUdp(const char* reason)
{
    if (udpSession_.State() == ArmProtocol::UDP_OFF) {
        return;
    }
    udpSession_.Disable();
    latestReference_.reset();
    udpSenderPinned_ = false;
    stopRequested_ = stopBarrier_ = true;
    RCLCPP_INFO(get_logger(), "[TCP Bridge] %s; UDP revoked, stopping controller", reason);
    QueueUdpStatus();
}

void FrankaTCPBridge::SendPendingStop()
{
    if (stopRequested_) {
        ArmProtocol::ArmCommandMessage stop {};
        stop.header = { 0, ArmProtocol::EMERGENCY_STOP, 0 };
        if (armCommandParser_.ParseAndSendCommand(stop)) {
            stopRequested_ = false;
        }
    }
    // Keep motion gated until the stop and any earlier service requests leave the pending queue.
    if (stopBarrier_ && !stopRequested_ && !armCommandParser_.HasPendingCommands()) {
        stopBarrier_ = false;
        QueueUdpStatus();
    }
}

void FrankaTCPBridge::QueueUdpStatus()
{
    ArmProtocol::ArmReportMessage report {};
    report.header = { 0, ArmProtocol::UDP_REFERENCE_STATUS,
        sizeof(ArmProtocol::UdpReferenceStatus) - ArmProtocol::HEADER_SIZE };
    report.udpReferenceStatus.session = udpSession_.Session();
    report.udpReferenceStatus.state = stopBarrier_ ? ArmProtocol::UDP_STOPPING : udpSession_.State();
    report.udpReferenceStatus.port = udpSocket_.local_endpoint().port();
    QueueReport(report);
}

bool FrankaTCPBridge::ReadCommandFrame()
{
    std::array<uint8_t, RECEIVE_CHUNK_SIZE> input;
    boost::system::error_code error;
    const std::size_t bytesRead = socket_.read_some(boost::asio::buffer(input), error);
    receiveBuffer_.insert(receiveBuffer_.end(), input.begin(), input.begin() + bytesRead);
    if (error && error != boost::asio::error::would_block && error != boost::asio::error::try_again) {
        Disconnect();
        return false;
    }
    if (receiveBuffer_.size() > MAX_RECEIVE_BUFFER_SIZE) {
        Disconnect();
        return false;
    }
    if (receiveBuffer_.size() < ArmProtocol::HEADER_SIZE) {
        return false;
    }
    ArmProtocol::ArmProtocolHeader header;
    std::memcpy(&header, receiveBuffer_.data(), sizeof(header));
    if (header.length > ArmProtocol::MAX_COMMAND_PAYLOAD) {
        RCLCPP_WARN(get_logger(), "[TCP Bridge] Invalid payload length: %u", header.length);
        Disconnect();
        return false;
    }
    // TCP reads can split a frame or contain more than one. Keep the remaining bytes for the next call.
    const std::size_t frameSize = ArmProtocol::HEADER_SIZE + header.length;
    if (receiveBuffer_.size() < frameSize) {
        return false;
    }
    commandMessage_ = {};
    std::memcpy(&commandMessage_, receiveBuffer_.data(), frameSize);
    receiveBuffer_.erase(receiveBuffer_.begin(), receiveBuffer_.begin() + frameSize);
    return true;
}

void FrankaTCPBridge::FeedbackLoop()
{
    if (!connected_) {
        return;
    }
    if (newControl_) {
        QueueControlStatusReport();
        newControl_ = false;
    }
    if (newFeedback_ && stateData_.joint_state.position.size() == ARM_JOINTS
        && stateData_.joint_state.effort.size() == ARM_JOINTS) {
        QueueRobotReports();
        newFeedback_ = false;
    }
    if (newGripper_) {
        QueueGripperReport();
        newGripper_ = false;
    }
    SendQueuedReports();
}

void FrankaTCPBridge::QueueControlStatusReport()
{
    using namespace ArmProtocol;
    ArmReportMessage report {};
    report.header = { 0, ARM_STATUS, sizeof(ArmStatus) - HEADER_SIZE };
    static const std::map<std::string, ArmStatusEnum> states = { { "disabled", DISABLED },
        { "disabling", DISABLING }, { "enabling", ENABLING }, { "idle", IDLE },
        { "unparking", UNPARKING }, { "parking", PARKING },
        { "parked", PARKED }, { "move_joints_pos", MOVING_JOINTS }, { "move_joints_vel", MOVING_JOINTS },
        { "move_cartesian", MOVING_EE }, { "fault", FAULT } };
    auto state = states.find(controlData_.ctrl_state);
    report.armStatus.status.code = state == states.end() ? DISABLED : state->second;
    QueueReport(report);
}

void FrankaTCPBridge::QueueRobotReports()
{
    using namespace ArmProtocol;
    ArmReportMessage report {};
    report.header = { 0, JOINTS_POSITION, sizeof(JointsPosition) - HEADER_SIZE };
    // The legacy protocol puts a gripper-opening percentage after the seven joint angles.
    std::array<double, ARM_JOINTS + 1> position;
    std::copy_n(stateData_.joint_state.position.begin(), ARM_JOINTS, position.begin());
    position[ARM_JOINTS] = gripperState_.max_width > 0.0
        ? 100.0 * gripperState_.width / gripperState_.max_width
        : 0.0;
    std::memcpy(reinterpret_cast<char*>(&report) + HEADER_SIZE, position.data(), report.header.length);
    QueueReport(report);

    report = {};
    report.header = { 0, MOTORS_CURRENT, sizeof(MotorsCurrent) - HEADER_SIZE };
    std::memcpy(reinterpret_cast<char*>(&report) + HEADER_SIZE, stateData_.joint_state.effort.data(),
        ARM_JOINTS * sizeof(double));
    QueueReport(report);

    report = {};
    report.header = { 0, EFFECTOR_POSITION, sizeof(EffectorPosition) - HEADER_SIZE };
    try {
        Eigen::TransformationMatrix pose = MessageToPose(stateData_.tool_pose);
        rml::EulerRPY rpy = pose.RotationMatrix().ToEulerRPY();
        report.effectorPosition.x = pose.TranslationVector().x();
        report.effectorPosition.y = pose.TranslationVector().y();
        report.effectorPosition.z = pose.TranslationVector().z();
        report.effectorPosition.roll = rpy.Roll();
        report.effectorPosition.pitch = rpy.Pitch();
        report.effectorPosition.yaw = rpy.Yaw();
        QueueReport(report);
    } catch (const std::exception& exception) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "[TCP Bridge] %s", exception.what());
    }
}

void FrankaTCPBridge::QueueGripperReport()
{
    using namespace ArmProtocol;
    ArmReportMessage report {};
    report.header = { 0, GRIPPER_LOCKED, sizeof(GripperLocked) - HEADER_SIZE };
    report.gripperLocked.isLocked = gripperState_.is_grasped;
    QueueReport(report);
}

void FrankaTCPBridge::QueueReport(const ArmProtocol::ArmReportMessage& report)
{
    if (!connected_) {
        return;
    }
    std::size_t size = ArmProtocol::HEADER_SIZE + report.header.length;
    if (size > sizeof(report) || sendBuffer_.size() + size > MAX_SEND_BUFFER_SIZE) {
        RCLCPP_WARN(get_logger(), "[TCP Bridge] Slow client or invalid report");
        Disconnect();
        return;
    }
    const auto* bytes = reinterpret_cast<const uint8_t*>(&report);
    sendBuffer_.insert(sendBuffer_.end(), bytes, bytes + size);
}

void FrankaTCPBridge::SendQueuedReports()
{
    if (!connected_ || sendBuffer_.empty()) {
        return;
    }
    boost::system::error_code error;
    sendOffset_ += socket_.write_some(
        boost::asio::buffer(sendBuffer_.data() + sendOffset_, sendBuffer_.size() - sendOffset_), error);
    if (error && error != boost::asio::error::would_block && error != boost::asio::error::try_again) {
        Disconnect();
    } else if (sendOffset_ == sendBuffer_.size()) {
        sendBuffer_.clear();
        sendOffset_ = 0;
    }
}

void FrankaTCPBridge::Disconnect()
{
    // Mark disconnected before revoking, so a full report buffer cannot recurse through QueueReport.
    connected_ = false;
    DisableUdp("TCP owner disconnected");
    boost::system::error_code ignored;
    socket_.close(ignored);
    receiveBuffer_.clear();
    sendBuffer_.clear();
    sendOffset_ = 0;
    RCLCPP_INFO(get_logger(), "[TCP Bridge] Client disconnected");
}

void FrankaTCPBridge::HandleStateData(const fer_msgs::msg::StateData& message)
{
    stateData_ = message;
    lastState_ = UdpReferenceSession::Clock::now();
    if (!message.connected || !message.control_active || message.has_error) {
        DisableUdp("Robot control became inactive or faulted");
    }
    newFeedback_ = true;
}

void FrankaTCPBridge::HandleControlData(const fer_msgs::msg::ControlData& message)
{
    controlData_ = message;
    lastControl_ = UdpReferenceSession::Clock::now();
    if (message.ctrl_state != "idle" && message.ctrl_state != "move_joints_pos"
        && message.ctrl_state != "move_joints_vel" && message.ctrl_state != "move_cartesian") {
        DisableUdp("Controller left a streaming-compatible state");
    }
    newControl_ = true;
}

void FrankaTCPBridge::HandleGripperState(const fer_msgs::msg::GripperState& message)
{
    gripperState_ = message;
    newGripper_ = true;
}

}
