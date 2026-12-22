#pragma once

#include <string>
#include <string_view>

namespace fer {

/** @brief libfranka 0.9.2 reports a user stop as a ControlException without a separate status code. */
inline bool IsUserStopAbort(std::string_view message)
{
    return message == "libfranka: Move command aborted: User Stop pressed!";
}

/** @brief Explain an FCI refusal without misdiagnosing other libfranka errors. */
inline std::string ConnectionErrorMessage(const std::string& message)
{
    // libfranka 0.9.2 has no distinct exception type for this refusal.
    if (message.find("Connection to FCI refused") != std::string::npos) {
        return "FCI connection refused. In Franka Desk, select 'Activate FCI', then relaunch.";
    }
    return message;
}

}
