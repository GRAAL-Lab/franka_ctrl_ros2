#include "fer_ctrl/states/state_move_cartesian.hpp"

#include <sstream>

namespace fer {
namespace states {

MoveCartesian::MoveCartesian()
    : GenericState(ID::states::move_cartesian, "MoveTool")
{
}

bool MoveCartesian::SetCartesianGoal(const CommandRequest& request)
{
    bool relative = request.moveType == "relative";
    if ((!relative && request.moveType != "absolute") || !request.targetPosition.allFinite()
        || !request.targetOrientation.ToVector().allFinite()
        || (request.frameType != 0 && request.frameType != 1)
        || (!relative && request.frameType != 1)) {
        robotInfo->status = "Use finite xyz/rpy, absolute BASE, or relative BASE/EE";
        return false;
    }

    Eigen::TransformationMatrix requestedFrame
        = MakeTransformation(request.targetPosition, request.targetOrientation);
    Eigen::TransformationMatrix goalFrame = requestedFrame;
    if (relative && request.frameType == 0) {
        // A tool-frame increment composes on the right of the measured tool pose.
        goalFrame = robotInfo->feedback.toolFrame * requestedFrame;
    } else if (relative) {
        // A base-frame increment adds base translation and rotates about base axes.
        goalFrame = robotInfo->feedback.toolFrame;
        goalFrame.TranslationVector(goalFrame.TranslationVector() + requestedFrame.TranslationVector());
        goalFrame.RotationMatrix(requestedFrame.RotationMatrix() * goalFrame.RotationMatrix());
    }
    robotInfo->cartesianGoalFrame = goalFrame;
    robotInfo->stateEntryTime = robotInfo->currentTime;
    return true;
}

fsm::retval MoveCartesian::Execute()
{
    Eigen::Vector6d error = rml::CartesianError(robotInfo->feedback.toolFrame, robotInfo->cartesianGoalFrame);
    robotInfo->linearError = error.LinearVector().norm();
    robotInfo->angularError = error.AngularVector().norm();
    auto distanceTask
        = std::dynamic_pointer_cast<ikcl::CartesianDistance>(tasksMap.at(ID::tasks::toolDistance).task);
    auto orientationTask
        = std::dynamic_pointer_cast<ikcl::CartesianOrientation>(tasksMap.at(ID::tasks::toolOrientation).task);
    distanceTask->SetTargetDistance(error.LinearVector(), rml::FrameID::WorldFrame);
    orientationTask->SetTargetFrame(robotInfo->cartesianGoalFrame, rml::FrameID::WorldFrame);

    const bool reached = robotInfo->linearError < configuration->linearErrorThreshold
        && robotInfo->angularError < configuration->angularErrorThreshold;
    if (!reached && robotInfo->currentTime - robotInfo->stateEntryTime <= configuration->moveTimeout) {
        return fsm::ok;
    }

    robotInfo->goalResult = reached ? GoalResult::reached : GoalResult::timedOut;
    std::ostringstream result;
    result << (reached ? "Cartesian goal reached" : "Cartesian move timed out")
           << ". Position error " << robotInfo->linearError << " m (limit "
           << configuration->linearErrorThreshold << " m), rotation error " << robotInfo->angularError
           << " rad (limit " << configuration->angularErrorThreshold << " rad).";
    return ChangeState(ID::states::idle, result.str());
}

}
}
