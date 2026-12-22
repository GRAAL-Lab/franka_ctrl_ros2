#include "fer_driver/driver_errors.hpp"
#include <gtest/gtest.h>

TEST(DriverErrors, OnlyRecognizesTheLibfrankaUserStopAbort)
{
    EXPECT_TRUE(fer::IsUserStopAbort("libfranka: Move command aborted: User Stop pressed!"));
    EXPECT_FALSE(fer::IsUserStopAbort("libfranka: Move command aborted: motion aborted by reflex!"));
    EXPECT_FALSE(fer::IsUserStopAbort("libfranka: Move command aborted: invalid input provided!"));
    EXPECT_FALSE(fer::IsUserStopAbort("libfranka: unable to set realtime scheduling: Operation not permitted"));
    EXPECT_FALSE(fer::IsUserStopAbort("libfranka: Move command aborted: User Stop pressed! Additional error"));
}
