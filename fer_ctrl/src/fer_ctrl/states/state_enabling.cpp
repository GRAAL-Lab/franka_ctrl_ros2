#include "fer_ctrl/states/state_enabling.hpp"

namespace fer {
namespace states {

Enabling::Enabling()
    : GenericState(ID::states::enabling)
{
}

fsm::retval Enabling::Execute()
{
    if (robotInfo->feedback.controlActive) {
        return ChangeState(ID::states::idle, "Enabled");
    }
    if (!robotInfo->feedback.ready) {
        // Not ready means the enabling device is released; wait without timing out.
        robotInfo->stateEntryTime = robotInfo->currentTime;
        robotInfo->status = "Waiting for the robot to become ready (enabling device)";
        return fsm::ok;
    }
    if (robotInfo->currentTime - robotInfo->stateEntryTime > configuration->enableTimeout) {
        return ChangeState(ID::states::fault, "Driver enable timed out");
    }
    return fsm::ok;
}

}
}
