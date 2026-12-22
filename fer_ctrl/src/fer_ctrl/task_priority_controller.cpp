#include "fer_ctrl/task_priority_controller.hpp"
#include "fer_ctrl/configuration.hpp"
#include "fer_ctrl/tasks/joints_limit.hpp"
#include "fer_ctrl/tasks/obstacle_avoidance.hpp"

#include "fer_ctrl/commands/command_disable.hpp"
#include "fer_ctrl/commands/command_enable.hpp"
#include "fer_ctrl/commands/command_stop.hpp"
#include "fer_ctrl/commands/command_park.hpp"
#include "fer_ctrl/commands/command_unpark.hpp"
#include "fer_ctrl/commands/command_move_joints_pos.hpp"
#include "fer_ctrl/commands/command_move_joints_vel.hpp"
#include "fer_ctrl/commands/command_move_cartesian.hpp"
#include "fer_ctrl/states/state_disabled.hpp"
#include "fer_ctrl/states/state_disabling.hpp"
#include "fer_ctrl/states/state_enabling.hpp"
#include "fer_ctrl/states/state_idle.hpp"
#include "fer_ctrl/states/state_parked.hpp"
#include "fer_ctrl/states/state_parking.hpp"
#include "fer_ctrl/states/state_unparking.hpp"
#include "fer_ctrl/states/state_move_joints_pos.hpp"
#include "fer_ctrl/states/state_move_joints_vel.hpp"
#include "fer_ctrl/states/state_move_cartesian.hpp"
#include "fer_ctrl/states/state_fault.hpp"

#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace fer {

namespace {

// Panda F_T_EE can contain rounded entries such as 0.7071. Project only small
// rounding errors onto a proper rotation, leaving the measured translation intact.
bool NormalizeFlangeRotation(Eigen::TransformationMatrix& frame)
{
    const Eigen::Matrix3d rotation = frame.RotationMatrix();
    const Eigen::JacobiSVD<Eigen::Matrix3d> svd(rotation, Eigen::ComputeFullU | Eigen::ComputeFullV);
    const Eigen::Matrix3d normalized = svd.matrixU() * svd.matrixV().transpose();
    if (normalized.determinant() < 0.0 || (normalized - rotation).cwiseAbs().maxCoeff() > 1e-5) {
        return false;
    }
    frame.RotationMatrix(normalized);
    return true;
}

}

TaskPriorityController::TaskPriorityController(const std::string& configurationFile, bool isSim)
{
    libconfig::Config configuration;
    configuration.readFile(configurationFile.c_str());
    configuration_ = std::make_shared<KCLConfiguration>();
    configuration_->ConfigureFromFile(configuration);
    InitializeModelAndCommands();
    CreateTasks();
    ConfigureTasksFromFile(tasksMap_, configuration);
    ConfigurePriorityLevelsFromFile(actionManager_, tasksMap_, configuration);
    ConfigureActionsFromFile(actionManager_, configuration);

    actionManager_->IsSimulation(isSim);
    actionManager_->Time(0);
    actionManager_->SetTransitionDuration(configuration_->actionTransitionDuration * 1000.0);
    iCat_ = std::make_shared<tpik::iCAT>(ARM_JOINTS);
    iCat_->SetSaturation(configuration_->saturationMin, configuration_->saturationMax);
    solver_ = std::make_shared<tpik::Solver>(actionManager_, iCat_);
    ConfigureStateMachine(configuration, isSim);
}

void TaskPriorityController::InitializeModelAndCommands()
{
    robotInfo_ = std::make_shared<RobotInfo>();
    armModel_ = std::make_shared<FrankaArmModel>();
    Eigen::TransformationMatrix identity;
    robotModel_ = std::make_shared<rml::RobotModel>(identity, "PandaBase");
    robotModel_->LoadArm(armModel_, identity);
    actionManager_ = std::make_shared<tpik::ActionManager>();

    statesMap_ = { { ID::states::disabled, std::make_shared<states::Disabled>() },
        { ID::states::disabling, std::make_shared<states::Disabling>() },
        { ID::states::enabling, std::make_shared<states::Enabling>() },
        { ID::states::idle, std::make_shared<states::Idle>() },
        { ID::states::parked, std::make_shared<states::Parked>() },
        { ID::states::parking, std::make_shared<states::Parking>() },
        { ID::states::unparking, std::make_shared<states::Unparking>() },
        { ID::states::move_joints_pos, std::make_shared<states::MoveJointsPos>() },
        { ID::states::move_joints_vel, std::make_shared<states::MoveJointsVel>() },
        { ID::states::move_cartesian, std::make_shared<states::MoveCartesian>() },
        { ID::states::fault, std::make_shared<states::Fault>() } };
    commandsMap_ = { { "enable", std::make_shared<commands::Enable>() },
        { "disable", std::make_shared<commands::Disable>() },
        { "recover", std::make_shared<commands::Disable>() }, { "stop", std::make_shared<commands::Stop>() },
        { "park", std::make_shared<commands::Park>() }, { "unpark", std::make_shared<commands::Unpark>() },
        { "move_joints_pos", std::make_shared<commands::MoveJointsPos>() },
        { "move_joints_vel", std::make_shared<commands::MoveJointsVel>() },
        { "move_cartesian", std::make_shared<commands::MoveCartesian>() } };
}

void TaskPriorityController::CreateTasks()
{
    const std::string armID = armModel_->ID();
    tasksMap_[ID::tasks::jointsLimit].task = std::make_shared<tasks::JointsLimit>(robotModel_, armID);
    tasksMap_[ID::tasks::jointsPosition].task
        = std::make_shared<ikcl::JointsPosition>(ID::tasks::jointsPosition, robotModel_, armID);
    tasksMap_[ID::tasks::jointsVelocity].task
        = std::make_shared<ikcl::JointsVelocity>(ID::tasks::jointsVelocity, robotModel_, armID);
    tasksMap_[ID::tasks::jointsPosture].task
        = std::make_shared<ikcl::JointsPosition>(ID::tasks::jointsPosture, robotModel_, armID);
    tasksMap_[ID::tasks::toolDistance].task
        = std::make_shared<ikcl::CartesianDistance>(ID::tasks::toolDistance, robotModel_, robotInfo_->toolID);
    tasksMap_[ID::tasks::toolOrientation].task = std::make_shared<ikcl::CartesianOrientation>(
        ID::tasks::toolOrientation, robotModel_, robotInfo_->toolID);

    tasksMap_[ID::tasks::obstacleAvoidance].task = std::make_shared<tasks::ObstacleAvoidance>(
        robotModel_, robotInfo_->toolID, configuration_->obstacles);

    auto position
        = std::dynamic_pointer_cast<ikcl::JointsPosition>(tasksMap_.at(ID::tasks::jointsPosition).task);
    auto posture
        = std::dynamic_pointer_cast<ikcl::JointsPosition>(tasksMap_.at(ID::tasks::jointsPosture).task);
    auto velocity
        = std::dynamic_pointer_cast<ikcl::JointsVelocity>(tasksMap_.at(ID::tasks::jointsVelocity).task);
    position->Reference() = HomeJointPosition();
    posture->Reference() = configuration_->unparkedJointsPos;
    velocity->SetReferenceRate(JointVector::Zero());
}

void TaskPriorityController::ConfigureStateMachine(libconfig::Config& configuration, bool isSim)
{
    for (auto& [stateName, state] : statesMap_) {
        state->robotInfo = robotInfo_;
        state->configuration = configuration_;
        state->armModel = armModel_;
        state->robotModel = robotModel_;
        state->actionManager = actionManager_;
        state->tasksMap = tasksMap_;
        state->SetFSM(&controllerFsm_);
        state->ConfigureStateFromFile(configuration);
        controllerFsm_.AddState(stateName, state.get());
    }
    for (auto& [commandName, command] : commandsMap_) {
        command->robotInfo = robotInfo_;
        command->SetFSM(&controllerFsm_);
        controllerFsm_.AddCommand(commandName, command.get());
    }
    commandsMap_.at("move_joints_pos")->SetState(statesMap_.at(ID::states::move_joints_pos));
    commandsMap_.at("move_joints_vel")->SetState(statesMap_.at(ID::states::move_joints_vel));
    commandsMap_.at("move_cartesian")->SetState(statesMap_.at(ID::states::move_cartesian));

    ConfigureStatePermissions(isSim);
    controllerFsm_.SetInitState(ID::states::disabled);
}

void TaskPriorityController::ConfigureStatePermissions(bool isSim)
{
    for (const auto& currentState : statesMap_) {
        for (const auto& nextState : statesMap_) {
            if (nextState.first != currentState.first) {
                controllerFsm_.EnableTransition(currentState.first, nextState.first, true);
            }
        }
        for (const auto& command : { "disable", "stop", "recover" }) {
            controllerFsm_.EnableCommandInState(currentState.first, command, true);
        }
    }
    controllerFsm_.EnableCommandInState(ID::states::disabled, "enable", true);
    controllerFsm_.EnableCommandInState(ID::states::disabling, "recover", false);
    for (const auto& command : commandsMap_) {
        controllerFsm_.EnableCommandInState(ID::states::idle, command.first, true);
    }
    controllerFsm_.EnableCommandInState(ID::states::parked, "unpark", true);
    const std::vector<std::string> motionStates
        = { ID::states::move_joints_pos, ID::states::move_joints_vel, ID::states::move_cartesian };
    for (const auto& state : motionStates) {
        for (const auto& command : { "park", "move_joints_pos", "move_joints_vel", "move_cartesian" }) {
            controllerFsm_.EnableCommandInState(state, command, true);
        }
    }
    if (isSim) {
        controllerFsm_.EnableCommandInState(ID::states::parked, "move_joints_pos", true);
    }
}

bool TaskPriorityController::SetFeedback(const RobotFeedback& feedback, double receiveTime)
{
    const Eigen::RotationMatrix rotation = feedback.toolFrame.RotationMatrix();
    if (!std::isfinite(receiveTime) || !feedback.jointPosition.allFinite()
        || !feedback.jointVelocity.allFinite() || !feedback.toolFrame.allFinite()
        || !feedback.flangeToTool.allFinite() || !feedback.toolJacobian.allFinite()) {
        robotInfo_->receivingFeedback = false;
        SetFault("Nonfinite robot feedback or receive time");
        return false;
    }
    if ((rotation.transpose() * rotation - Eigen::RotationMatrix::Identity()).norm() > 1e-5
        || std::abs(rotation.determinant() - 1.0) > 1e-5) {
        robotInfo_->receivingFeedback = false;
        SetFault("Invalid tool pose rotation");
        return false;
    }
    auto flangeToTool = feedback.flangeToTool;
    if (feedback.connected && !NormalizeFlangeRotation(flangeToTool)) {
        robotInfo_->receivingFeedback = false;
        SetFault("Invalid flange-to-tool rotation");
        return false;
    }
    HandleMotionPermission(feedback, receiveTime);
    robotInfo_->feedback = feedback;
    robotInfo_->feedback.flangeToTool = flangeToTool;
    robotInfo_->lastFeedbackTime = receiveTime;
    robotInfo_->receivingFeedback = true;
    armModel_->JointsPosition(feedback.jointPosition);
    armModel_->JointsVelocity(feedback.jointVelocity);
    armModel_->SetToolFrame(flangeToTool);
    return true;
}

void TaskPriorityController::HandleMotionPermission(const RobotFeedback& feedback, double receiveTime)
{
    // libfranka can block waiting for the Move response before readOnce resumes.
    // A watchdog stop is attributable to the switch only on the first new sample,
    // with an explicit abort tied to our last active sample and no intervening command.
    const auto next = controllerFsm_.GetNextStateName();
    const bool awaitingCause = std::exchange(awaitingStopCause_, false);
    const auto& previous = robotInfo_->feedback;
    const double gap = receiveTime - robotInfo_->lastFeedbackTime;
    const bool confirmedRelease = feedback.UserStopped() && feedback.userStopAbort
        && previous.connected && previous.ready && previous.controlActive && !previous.hasError
        && gap >= 0.0 && gap <= configuration_->feedbackTimeout + configuration_->disableTimeout;
    if (next == ID::states::disabled || next == ID::states::fault
        || (next == ID::states::disabling && !(awaitingCause && confirmedRelease))) {
        return;
    }
    const bool wasStopped = previous.UserStopped();
    if (!wasStopped && feedback.robotMode != RobotMode::userStopped) {
        return;
    }
    if (feedback.hasError) {
        SetFault(feedback.error.empty() ? "Driver reported an error during user stop" : feedback.error);
    } else if (!feedback.connected || (!HasFreshFeedback(receiveTime) && !confirmedRelease)) {
        ChangeState(ID::states::disabling, "Feedback interrupted during user stop (gap "
            + std::to_string(gap) + " s, limit " + std::to_string(configuration_->feedbackTimeout) + " s)");
    } else if (feedback.UserStopped()) {
        // Discard both active and queued goals. Re-pressing the switch starts a measured hold.
        const bool parked = GetState() == ID::states::parked || next == ID::states::parked
            || ((GetState() == ID::states::enabling || awaitingCause)
                && controllerFsm_.GetPreviousStateName() == ID::states::parked);
        const auto& stoppedState = parked ? ID::states::parked : ID::states::idle;
        if (!wasStopped || next != stoppedState) {
            robotInfo_->jointsGoal = feedback.jointPosition;
            robotInfo_->cartesianGoalFrame = feedback.toolFrame;
            ChangeState(stoppedState, "Motion stopped. Controller enabled. Safety switch released.");
        }
    } else if (wasStopped && feedback.robotMode == RobotMode::idle && feedback.ready
        && !feedback.controlActive) {
        robotInfo_->status = "Starting torque control at the measured position";
        controllerFsm_.SetNextState(ID::states::enabling);
    } else {
        ChangeState(ID::states::disabling, "Unexpected robot mode during user stop (mode "
            + std::to_string(static_cast<int>(feedback.robotMode)) + ", ready "
            + std::to_string(feedback.ready) + ", active " + std::to_string(feedback.controlActive) + ")");
    }
}

bool TaskPriorityController::HasFreshFeedback(double currentTime) const
{
    const double feedbackAge = currentTime - robotInfo_->lastFeedbackTime;
    return robotInfo_->receivingFeedback && robotInfo_->feedback.connected && feedbackAge >= 0.0
        && feedbackAge <= configuration_->feedbackTimeout;
}

CommandResult TaskPriorityController::ExecuteCommand(const CommandRequest& request, double currentTime)
{
    robotInfo_->currentTime = currentTime;
    actionManager_->Time(static_cast<long>(currentTime * 1000.0));
    std::string commandName = request.commandType;
    if (commandName == "move_joint_i_pos") {
        commandName = "move_joints_pos";
    } else if (commandName == "move_joint_i_vel") {
        commandName = "move_joints_vel";
    }
    if (commandsMap_.count(commandName) == 0) {
        return { false, "Unsupported command: " + request.commandType };
    }
    // Stop, disable and recovery bypass the feedback freshness check.
    const bool isInterruptCommand
        = commandName == "disable" || commandName == "stop" || commandName == "recover";
    if (!isInterruptCommand && !HasFreshFeedback(currentTime)) {
        return { false, "No fresh robot feedback" };
    }
    if (!controllerFsm_.CommandAllowed(commandName)) {
        return { false, "Command " + request.commandType + " is not allowed in state " + GetState() };
    }
    if (commandName == "recover" && robotInfo_->feedback.controlActive) {
        return { false, "Disable and wait for control to stop before recovery" };
    }
    if (!isInterruptCommand && commandName != "enable" && robotInfo_->feedback.UserStopped()) {
        return { false, "Safety switch released. Send a new command once torque control is active." };
    }
    if (!isInterruptCommand && commandName != "enable"
        && (!robotInfo_->feedback.controlActive || robotInfo_->feedback.hasError)) {
        return { false, "Enable the controller before moving" };
    }

    if (isInterruptCommand && controllerFsm_.GetNextStateName() != GetState()) {
        // SetNextState(current) is a no-op in FSM. Reset its pending target so
        // stop/disable/recover can cancel a transition before the timer applies it.
        if (commandName == "stop" && GetState() == ID::states::disabled) {
            robotInfo_->status = "Enable cancelled";
        }
        controllerFsm_.SetInitState(GetState());
    }
    if (isInterruptCommand) {
        awaitingStopCause_ = false;
    }
    auto command = commandsMap_.at(commandName);
    command->SetRequest(request);
    fsm::retval result = controllerFsm_.ExecuteCommand(commandName);
    if (result == fsm::ok && commandName == "disable") {
        // Inhibit control and reject new motion as soon as disable is accepted.
        controllerFsm_.SwitchState();
    }
    return { result == fsm::ok, robotInfo_->status };
}

void TaskPriorityController::UpdateTasks()
{
    for (const auto& [taskName, taskInfo] : tasksMap_) {
        if (taskInfo.task->Enabled()) {
            taskInfo.task->Update();
        }
    }
}

void TaskPriorityController::ApplyJointLimits(ControlOutput& output)
{
    for (std::size_t joint = 0; joint < ARM_JOINTS; ++joint) {
        const double position = robotInfo_->feedback.jointPosition[joint];
        const double margin = configuration_->jointLimitMargin;
        // Reduce outward velocity near a limit while always allowing a joint to retreat.
        const double lowerBound = std::min(0.0, -(position - JointLimitsMin()[joint] - margin));
        const double upperBound = std::max(0.0, JointLimitsMax()[joint] - margin - position);
        const double minVelocity = std::max(lowerBound, configuration_->saturationMin[joint]);
        const double maxVelocity = std::min(upperBound, configuration_->saturationMax[joint]);
        const double solvedVelocity = output.jointVelocity[joint];
        const double limitedVelocity = std::clamp(solvedVelocity, minVelocity, maxVelocity);
        output.jointLimitActive |= limitedVelocity != solvedVelocity;
        output.jointVelocity[joint] = limitedVelocity;
    }
}

ControlOutput TaskPriorityController::Run(double currentTime)
{
    ControlOutput output;
    robotInfo_->goalResult = GoalResult::none;
    robotInfo_->currentTime = currentTime;
    // TPIK uses milliseconds for action transitions. The FSM uses seconds.
    actionManager_->Time(static_cast<long>(currentTime * 1000.0));
    // Apply pending transitions before the state runs. State execution can queue
    // another transition for the next cycle.
    const auto previousState = GetState();
    controllerFsm_.SwitchState();
    controllerFsm_.ProcessEventQueue();
    if (GetState() == ID::states::disabling) {
        // Keep checking the stop deadline even when driver feedback is missing.
        controllerFsm_.ExecuteState();
        return output;
    }
    if (!HasFreshFeedback(currentTime)) {
        if (IsEnabled()) {
            const double age = currentTime - robotInfo_->lastFeedbackTime;
            awaitingStopCause_ = robotInfo_->receivingFeedback && robotInfo_->feedback.controlActive
                && age > configuration_->feedbackTimeout;
            ChangeState(ID::states::disabling, "Feedback timeout (age " + std::to_string(age)
                + " s, limit " + std::to_string(configuration_->feedbackTimeout) + " s). Waiting for driver stop.");
        }
        return output;
    }
    if (robotInfo_->feedback.hasError && IsEnabled()) {
        const auto& error = robotInfo_->feedback.error;
        SetFault(error.empty() ? "Driver reported an error; recover explicitly" : error);
        return output;
    }
    if (robotInfo_->feedback.UserStopped()) {
        // Software enable stays set. The driver cannot start or move in this mode.
        return output;
    }
    if (GetState() == ID::states::enabling && previousState != ID::states::enabling) {
        // Recheck the latest sample before dispatching the one-shot driver request.
        const auto& feedback = robotInfo_->feedback;
        if (!feedback.ready || feedback.controlActive || feedback.robotMode == RobotMode::userStopped
            || (previousState != ID::states::disabled && feedback.robotMode != RobotMode::idle)) {
            ChangeState(ID::states::disabled, "Enable cancelled. Robot is no longer ready.");
            return output;
        }
        output.requestDriverEnable = true;
    }
    if (IsEnabled() && GetState() != ID::states::enabling && !robotInfo_->feedback.controlActive) {
        ChangeState(ID::states::disabled, "Driver stopped; enable again to resume");
        return output;
    }

    robotInfo_->jointError = 0.0;
    robotInfo_->linearError = 0.0;
    robotInfo_->angularError = 0.0;
    // Let the active state set references before refreshing task values and Jacobians.
    controllerFsm_.ExecuteState();
    UpdateTasks();
    const std::string state = GetState();
    if (robotInfo_->goalResult == GoalResult::none && IsEnabled()
        && state != ID::states::idle && state != ID::states::parked
        && state != ID::states::enabling) {
        output.jointVelocity = solver_->ComputeVelocities();
        if (!output.jointVelocity.allFinite()) {
            SetFault("Task-priority solver returned nonfinite velocities");
            output.jointVelocity.setZero();
        }
        ApplyJointLimits(output);
    } else {
        // Advance action blending even while the solver is idle.
        actionManager_->ComputeActionTransitionActivation();
    }
    output.jointError = robotInfo_->jointError;
    output.linearError = robotInfo_->linearError;
    output.angularError = robotInfo_->angularError;
    return output;
}

void TaskPriorityController::ChangeState(const std::string& stateName, const std::string& message)
{
    robotInfo_->status = message;
    robotInfo_->velocityGoal.setZero();
    if (stateName == GetState() && controllerFsm_.GetNextStateName() != stateName) {
        controllerFsm_.SetInitState(stateName);
    }
    controllerFsm_.SetNextState(stateName);
    controllerFsm_.SwitchState();
}

void TaskPriorityController::SetFault(const std::string& message)
{
    awaitingStopCause_ = false;
    ChangeState(ID::states::fault, message);
}

std::string TaskPriorityController::GetState() const
{
    return controllerFsm_.GetCurrentStateName();
}

bool TaskPriorityController::IsEnabled() const
{
    const std::string state = GetState();
    return state != ID::states::disabled && state != ID::states::disabling && state != ID::states::fault;
}

const RobotInfo& TaskPriorityController::GetRobotInfo() const
{
    return *robotInfo_;
}

const KCLConfiguration& TaskPriorityController::GetConfiguration() const
{
    return *configuration_;
}

const TasksMap& TaskPriorityController::GetTasksMap() const
{
    return tasksMap_;
}

std::shared_ptr<tpik::ActionManager> TaskPriorityController::GetActionManager() const
{
    return actionManager_;
}

}
