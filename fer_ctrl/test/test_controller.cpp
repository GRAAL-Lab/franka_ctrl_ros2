#include "fer_ctrl/task_priority_controller.hpp"
#include "fer_msgs/conversions.hpp"
#include <gtest/gtest.h>
#include <chrono>
#include <filesystem>
#include <limits>
#include <unistd.h>

namespace {

class ControllerTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        configuration_.readFile(FER_KCL_CONFIG);
        configuration_.lookup("actionTransitionDuration") = 0.0;
        controller_ = MakeController();
        UpdateKinematics();
        feedback_.connected = true;
        feedback_.ready = true;
        ASSERT_TRUE(controller_->SetFeedback(feedback_, currentTime_));
    }

    void TearDown() override
    {
        for (const auto& file : configurationFiles_) {
            std::filesystem::remove(file);
        }
    }

    std::unique_ptr<fer::TaskPriorityController> MakeController(bool isSim = false)
    {
        std::string file = "/tmp/fer_kcl_test_" + std::to_string(getpid()) + "_"
            + std::to_string(configurationFiles_.size()) + ".conf";
        configuration_.writeFile(file.c_str());
        configurationFiles_.push_back(file);
        return std::make_unique<fer::TaskPriorityController>(file, isSim);
    }

    fer::CommandResult SendCommand(const std::string& command)
    {
        fer::CommandRequest request;
        request.commandType = command;
        return controller_->ExecuteCommand(request, currentTime_);
    }

    void UpdateKinematics()
    {
        model_.JointsPosition(feedback_.jointPosition);
        feedback_.toolFrame = model_.TransformationMatrix(model_.ToolFrameID());
        feedback_.toolJacobian = model_.Jacobian(model_.ToolFrameID());
        feedback_.flangeToTool = model_.FlangeToTool();
    }

    void Enable()
    {
        ASSERT_TRUE(SendCommand("enable").success);
        EXPECT_EQ(controller_->GetState(), "disabled");
        ASSERT_TRUE(controller_->Run(currentTime_).requestDriverEnable);
        EXPECT_EQ(controller_->GetState(), "enabling");
        feedback_.controlActive = true;
        controller_->SetFeedback(feedback_, currentTime_);
        EXPECT_FALSE(controller_->Run(currentTime_).requestDriverEnable);
        EXPECT_EQ(controller_->GetState(), "enabling");
        controller_->Run(currentTime_);
        ASSERT_EQ(controller_->GetState(), "idle");
    }

    std::unique_ptr<fer::TaskPriorityController> controller_;
    libconfig::Config configuration_;
    std::vector<std::string> configurationFiles_;
    fer::RobotFeedback feedback_;
    fer::FrankaArmModel model_;
    double currentTime_ = 1.0;
};

TEST_F(ControllerTest, LoadsRealTaskPriorityArchitecture)
{
    EXPECT_EQ(controller_->GetTasksMap().size(), 7u);
    auto manager = controller_->GetActionManager();
    EXPECT_EQ(manager->GetHierarchy().size(), 5u);
    EXPECT_EQ(manager->CurrentActionID(), "Idle");
    EXPECT_EQ(manager->GetAction("MoveTool")->PriorityLevels().front()->ID(), "PL_Safety");
    EXPECT_EQ(controller_->GetConfiguration().saturationMax.size(), 7);
}

TEST_F(ControllerTest, SimulatedDriverUpdatesActionTimeOnCommandsAndControlCycles)
{
    auto controller = MakeController(true);
    auto manager = controller->GetActionManager();
    controller->Run(1.0);
    const auto initialTime = manager->Time();

    fer::CommandRequest request;
    request.commandType = "disable";
    ASSERT_TRUE(controller->ExecuteCommand(request, 1.125).success);
    const auto commandElapsed
        = std::chrono::duration_cast<std::chrono::milliseconds>(manager->Time() - initialTime);
    EXPECT_EQ(commandElapsed.count(), 125);

    controller->Run(1.25);
    const auto runElapsed
        = std::chrono::duration_cast<std::chrono::milliseconds>(manager->Time() - initialTime);
    EXPECT_EQ(runElapsed.count(), 250);
}

TEST_F(ControllerTest, PhysicalDriverUsesSystemActionTime)
{
    auto controller = MakeController();
    auto manager = controller->GetActionManager();
    const auto before = std::chrono::time_point_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now());
    controller->Run(1.0);
    fer::CommandRequest request;
    request.commandType = "disable";
    ASSERT_TRUE(controller->ExecuteCommand(request, 500.0).success);
    controller->Run(1000.0);
    const auto actionTime = manager->Time();
    const auto after = std::chrono::system_clock::now();
    EXPECT_GE(actionTime, before);
    EXPECT_LE(actionTime, after);
}

TEST_F(ControllerTest, RejectsUnknownTaskAndPriorityLevel)
{
    configuration_.lookup("priorityLevels")[0]["tasks"][0] = "UnknownTask";
    EXPECT_THROW(MakeController(), std::invalid_argument);
    configuration_.lookup("priorityLevels")[0]["tasks"][0] = "JointsLimit";
    configuration_.lookup("actions")[0]["levels"][0] = "UnknownLevel";
    EXPECT_THROW(MakeController(), std::invalid_argument);
}

TEST_F(ControllerTest, RejectsDuplicatePrioritiesAndInvalidJointDimensions)
{
    configuration_.lookup("priorityLevels")[1]["name"] = "PL_Safety";
    EXPECT_THROW(MakeController(), std::invalid_argument);
    configuration_.lookup("priorityLevels")[1]["name"] = "PL_MoveJointsPosition";
    configuration_.lookup("tasks.JointsLimit.activationStartDistanceGreaterThanParams").remove(6);
    EXPECT_THROW(MakeController(), std::invalid_argument);
}

TEST_F(ControllerTest, RequiresExplicitEnableAndDriverAcknowledgement)
{
    EXPECT_FALSE(SendCommand("park").success);
    Enable();
    EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
    EXPECT_TRUE(SendCommand("disable").success);
    EXPECT_EQ(controller_->GetState(), "disabling");
    EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
    EXPECT_FALSE(controller_->IsEnabled());
}

TEST_F(ControllerTest, DisableWaitsForDriverStopAndRejectsNewMotion)
{
    Enable();
    ASSERT_TRUE(SendCommand("disable").success);
    EXPECT_EQ(controller_->GetState(), "disabling");
    EXPECT_FALSE(controller_->IsEnabled());
    EXPECT_FALSE(SendCommand("enable").success);
    EXPECT_FALSE(SendCommand("park").success);
    EXPECT_FALSE(SendCommand("recover").success);
    ASSERT_TRUE(SendCommand("stop").success);
    EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
    EXPECT_EQ(controller_->GetState(), "disabling");

    currentTime_ += 0.01;
    controller_->SetFeedback(feedback_, currentTime_);
    EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
    EXPECT_EQ(controller_->GetState(), "disabling");

    feedback_.connected = false;
    feedback_.controlActive = false;
    controller_->SetFeedback(feedback_, currentTime_);
    controller_->Run(currentTime_);
    controller_->Run(currentTime_);
    EXPECT_EQ(controller_->GetState(), "disabling");

    feedback_.connected = true;
    controller_->SetFeedback(feedback_, currentTime_);
    controller_->Run(currentTime_);
    EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
    EXPECT_EQ(controller_->GetState(), "disabled");
    EXPECT_EQ(controller_->GetRobotInfo().status, "Disabled");
    EXPECT_FALSE(controller_->IsEnabled());
}

TEST_F(ControllerTest, DisableRequiresFeedbackReceivedSinceTheRequest)
{
    // The last inactive feedback predates the disable request, even though it is recent.
    currentTime_ += 0.01;
    ASSERT_TRUE(SendCommand("disable").success);
    controller_->Run(currentTime_);
    controller_->Run(currentTime_);
    EXPECT_EQ(controller_->GetState(), "disabling");

    controller_->SetFeedback(feedback_, currentTime_);
    controller_->Run(currentTime_);
    controller_->Run(currentTime_);
    EXPECT_EQ(controller_->GetState(), "disabled");
}

TEST_F(ControllerTest, DisableTimesOutWithoutFreshStopConfirmation)
{
    configuration_.lookup("disableTimeout") = 0.05;
    controller_ = MakeController();
    controller_->SetFeedback(feedback_, currentTime_);
    currentTime_ += 0.3;
    ASSERT_TRUE(SendCommand("disable").success);
    controller_->Run(currentTime_);
    EXPECT_EQ(controller_->GetState(), "disabling");

    currentTime_ += 0.06;
    EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
    controller_->Run(currentTime_);
    EXPECT_EQ(controller_->GetState(), "fault");
    EXPECT_EQ(controller_->GetRobotInfo().status, "Driver disable timed out");
    EXPECT_FALSE(controller_->IsEnabled());
}

TEST_F(ControllerTest, RepeatedDisableDoesNotRestartTheDeadline)
{
    Enable();
    ASSERT_TRUE(SendCommand("disable").success);
    const double entryTime = controller_->GetRobotInfo().stateEntryTime;
    const double timeout = controller_->GetConfiguration().disableTimeout;

    currentTime_ += timeout * 0.75;
    controller_->SetFeedback(feedback_, currentTime_);
    ASSERT_TRUE(SendCommand("disable").success);
    EXPECT_EQ(controller_->GetRobotInfo().stateEntryTime, entryTime);
    controller_->Run(currentTime_);
    EXPECT_EQ(controller_->GetState(), "disabling");

    currentTime_ += timeout * 0.5;
    controller_->SetFeedback(feedback_, currentTime_);
    ASSERT_TRUE(SendCommand("disable").success);
    EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
    controller_->Run(currentTime_);
    EXPECT_EQ(controller_->GetState(), "fault");
}

TEST_F(ControllerTest, RejectsMalformedGoalsWithoutChangingState)
{
    Enable();
    fer::CommandRequest request;
    request.commandType = "move_joint_i_pos";
    request.jointSetpoint = { 0.1 };
    request.jointIndex = -1;
    EXPECT_FALSE(controller_->ExecuteCommand(request, currentTime_).success);
    request.jointIndex = 7;
    EXPECT_FALSE(controller_->ExecuteCommand(request, currentTime_).success);
    request.jointIndex = 0;
    request.jointSetpoint = { std::numeric_limits<double>::quiet_NaN() };
    EXPECT_FALSE(controller_->ExecuteCommand(request, currentTime_).success);
    request.jointSetpoint = { 100.0 };
    EXPECT_FALSE(controller_->ExecuteCommand(request, currentTime_).success);
    request.jointSetpoint = { 0.1 };
    request.moveType = "invalid";
    EXPECT_FALSE(controller_->ExecuteCommand(request, currentTime_).success);
    EXPECT_EQ(controller_->GetState(), "idle");
}

TEST_F(ControllerTest, ConfiguredTaskGainChangesSolverOutput)
{
    Enable();
    fer::CommandRequest request;
    request.commandType = "move_joint_i_pos";
    request.jointSetpoint = { 0.1 };
    ASSERT_TRUE(controller_->ExecuteCommand(request, currentTime_).success);
    double originalVelocity = controller_->Run(currentTime_).jointVelocity[0];
    EXPECT_GT(originalVelocity, 0.05);

    configuration_.lookup("tasks.JointsPosition.gain") = 0.1;
    controller_ = MakeController();
    feedback_.controlActive = false;
    controller_->SetFeedback(feedback_, currentTime_);
    Enable();
    ASSERT_TRUE(controller_->ExecuteCommand(request, currentTime_).success);
    double reducedVelocity = controller_->Run(currentTime_).jointVelocity[0];
    EXPECT_GT(reducedVelocity, 0.0);
    EXPECT_LT(reducedVelocity, originalVelocity * 0.2);
}

TEST_F(ControllerTest, ConfiguredTaskEnableChangesSolverOutput)
{
    configuration_.lookup("tasks.JointsPosition.enable") = false;
    controller_ = MakeController();
    controller_->SetFeedback(feedback_, currentTime_);
    Enable();
    fer::CommandRequest request;
    request.commandType = "move_joint_i_pos";
    request.jointSetpoint = { 0.1 };
    ASSERT_TRUE(controller_->ExecuteCommand(request, currentTime_).success);
    EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero(1e-8));
}

TEST_F(ControllerTest, JointLimitTaskHonorsItsEnableFlag)
{
    configuration_.lookup("tasks.JointsLimit.enable") = false;
    controller_ = MakeController();
    EXPECT_FALSE(controller_->GetTasksMap().at("JointsLimit").task->Enabled());
}

TEST_F(ControllerTest, SafetyPlanePushesTowardConfiguredSafeSide)
{
    for (double signedDistance : { 0.03, 0.0, -0.02 }) {
        double toolHeight = feedback_.toolFrame.TranslationVector().z();
        configuration_.lookup("obstacles")[0]["offset"] = signedDistance - toolHeight;
        controller_ = MakeController();
        feedback_.controlActive = false;
        controller_->SetFeedback(feedback_, currentTime_);
        Enable();
        fer::CommandRequest request;
        request.commandType = "move_joint_i_vel";
        request.jointSetpoint = { 0.0 };
        ASSERT_TRUE(controller_->ExecuteCommand(request, currentTime_).success);
        fer::ControlOutput output = controller_->Run(currentTime_);
        ASSERT_TRUE(output.jointVelocity.allFinite());
        auto obstacle = std::dynamic_pointer_cast<tpik::ReactiveTask>(
            controller_->GetTasksMap().at(fer::ID::tasks::obstacleAvoidance).task);
        EXPECT_NEAR(obstacle->ControlVariable()[0], signedDistance, 1e-10);
        ASSERT_EQ(obstacle->Jacobian().cols(), static_cast<int>(fer::ARM_JOINTS));
        EXPECT_LT((obstacle->Jacobian().row(0) - feedback_.toolJacobian.row(2)).norm(), 1e-10);
        EXPECT_GT((feedback_.toolJacobian * output.jointVelocity)[2], 0.0);
    }
}

TEST_F(ControllerTest, ConfiguredPriorityOrderResolvesConflictingTasks)
{
    // Activate posture and position together, with posture at the higher priority.
    configuration_.lookup("priorityLevels")[1]["tasks"][0] = "JointsPosture";
    configuration_.lookup("priorityLevels")[4]["tasks"][0] = "JointsPosition";
    configuration_.lookup("actions")[2]["levels"].add(libconfig::Setting::TypeString) = "PL_Posture";
    controller_ = MakeController();
    controller_->SetFeedback(feedback_, currentTime_);
    Enable();
    fer::CommandRequest request;
    request.commandType = "move_joint_i_pos";
    request.jointSetpoint = { 0.1 };
    ASSERT_TRUE(controller_->ExecuteCommand(request, currentTime_).success);
    EXPECT_LT(controller_->Run(currentTime_).jointVelocity.norm(), 1e-5);
}

TEST_F(ControllerTest, StaleFeedbackStopsAndDoesNotRestart)
{
    Enable();
    ASSERT_TRUE(SendCommand("park").success);
    EXPECT_GT(controller_->Run(currentTime_).jointVelocity.norm(), 0.0);
    currentTime_ += 0.3;
    EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
    EXPECT_EQ(controller_->GetState(), "disabling");
    controller_->SetFeedback(feedback_, currentTime_);
    EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
    EXPECT_TRUE(SendCommand("stop").success);
    EXPECT_EQ(controller_->GetState(), "disabling");
    feedback_.controlActive = false;
    controller_->SetFeedback(feedback_, currentTime_);
    controller_->Run(currentTime_);
    controller_->Run(currentTime_);
    EXPECT_EQ(controller_->GetState(), "disabled");
    EXPECT_FALSE(controller_->IsEnabled());
}

TEST_F(ControllerTest, VelocityCommandsExpire)
{
    Enable();
    fer::CommandRequest request;
    request.commandType = "move_joint_i_vel";
    request.jointSetpoint = { 0.1 };
    ASSERT_TRUE(controller_->ExecuteCommand(request, currentTime_).success);
    EXPECT_NEAR(controller_->Run(currentTime_).jointVelocity[0], 0.1, 1e-4);
    currentTime_ += 0.31;
    controller_->SetFeedback(feedback_, currentTime_);
    EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
    EXPECT_EQ(controller_->GetState(), "move_joints_vel");
    controller_->Run(currentTime_);
    EXPECT_EQ(controller_->GetState(), "idle");
}

TEST_F(ControllerTest, FaultNeedsRecoveryAndExplicitEnable)
{
    Enable();
    feedback_.hasError = true;
    feedback_.error = "Real-time scheduling denied";
    controller_->SetFeedback(feedback_, currentTime_);
    EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
    EXPECT_EQ(controller_->GetState(), "fault");
    EXPECT_EQ(controller_->GetRobotInfo().status, feedback_.error);
    EXPECT_FALSE(SendCommand("enable").success);
    feedback_.controlActive = false;
    controller_->SetFeedback(feedback_, currentTime_);
    ASSERT_TRUE(SendCommand("recover").success);
    controller_->Run(currentTime_);
    EXPECT_FALSE(SendCommand("enable").success);
    feedback_.hasError = false;
    controller_->SetFeedback(feedback_, currentTime_);
    EXPECT_EQ(controller_->GetState(), "disabled");
    EXPECT_TRUE(SendCommand("enable").success);
}

TEST_F(ControllerTest, EnableTimesOutAndStopCancelsPendingEnable)
{
    ASSERT_TRUE(SendCommand("enable").success);
    ASSERT_TRUE(SendCommand("stop").success);
    controller_->Run(currentTime_);
    EXPECT_FALSE(controller_->IsEnabled());
    ASSERT_TRUE(SendCommand("enable").success);
    controller_->Run(currentTime_);
    currentTime_ += 5.1;
    controller_->SetFeedback(feedback_, currentTime_);
    EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
    EXPECT_EQ(controller_->GetState(), "enabling");
    controller_->Run(currentTime_);
    EXPECT_EQ(controller_->GetState(), "fault");
}

TEST_F(ControllerTest, ParksAndRequiresUnpark)
{
    Enable();
    ASSERT_TRUE(SendCommand("park").success);
    feedback_.jointPosition = controller_->GetConfiguration().parkedJointsPos;
    controller_->SetFeedback(feedback_, currentTime_);
    EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
    EXPECT_EQ(controller_->GetState(), "parking");
    controller_->Run(currentTime_);
    EXPECT_EQ(controller_->GetState(), "parked");
    EXPECT_TRUE(SendCommand("stop").success);
    EXPECT_EQ(controller_->GetState(), "parked");
    EXPECT_FALSE(SendCommand("move_joints_pos").success);
    EXPECT_TRUE(SendCommand("unpark").success);
}

TEST_F(ControllerTest, RelativeCartesianFramesHaveDefinedSemantics)
{
    Enable();
    fer::CommandRequest request;
    request.commandType = "move_cartesian";
    request.moveType = "relative";
    request.frameType = 0;
    request.targetPosition = { 0.0, 0.0, 0.01 };
    ASSERT_TRUE(controller_->ExecuteCommand(request, currentTime_).success);
    Eigen::TransformationMatrix expected
        = feedback_.toolFrame * fer::MakeTransformation(request.targetPosition, {});
    EXPECT_LT((controller_->GetRobotInfo().cartesianGoalFrame - expected).norm(), 1e-12);
    request.frameType = 1;
    ASSERT_TRUE(controller_->ExecuteCommand(request, currentTime_).success);
    EXPECT_LT((controller_->GetRobotInfo().cartesianGoalFrame.TranslationVector()
                  - feedback_.toolFrame.TranslationVector() - request.targetPosition)
                  .norm(),
        1e-12);
}

TEST_F(ControllerTest, RelativeRPYRotationsUseRequestedFrame)
{
    Enable();
    fer::CommandRequest request;
    request.commandType = "move_cartesian";
    request.moveType = "relative";
    request.targetOrientation = rml::EulerRPY(0.1, -0.2, 0.3);
    const auto initialRotation = feedback_.toolFrame.RotationMatrix();
    const auto requestedRotation = request.targetOrientation.ToRotationMatrix();

    request.frameType = 0;
    ASSERT_TRUE(controller_->ExecuteCommand(request, currentTime_).success);
    EXPECT_LT((controller_->GetRobotInfo().cartesianGoalFrame.RotationMatrix()
                  - initialRotation * requestedRotation)
                  .norm(),
        1e-12);

    request.frameType = 1;
    ASSERT_TRUE(controller_->ExecuteCommand(request, currentTime_).success);
    EXPECT_LT((controller_->GetRobotInfo().cartesianGoalFrame.RotationMatrix()
                  - requestedRotation * initialRotation)
                  .norm(),
        1e-12);
}

TEST_F(ControllerTest, RejectsNonfiniteRPY)
{
    Enable();
    fer::CommandRequest request;
    request.commandType = "move_cartesian";
    request.targetOrientation.Roll(std::numeric_limits<double>::quiet_NaN());
    EXPECT_FALSE(controller_->ExecuteCommand(request, currentTime_).success);
}

TEST(MessageConversions, RMLTransformRoundTripsThroughPoseMessage)
{
    const rml::EulerRPY orientation(0.2, -0.3, 0.4);
    const auto frame = fer::MakeTransformation({ 0.1, -0.2, 0.3 }, orientation);
    const auto restored = fer::MessageToPose(fer::PoseToMessage(frame));
    EXPECT_LT((restored - frame).norm(), 1e-12);
    EXPECT_LT((restored.RotationMatrix().ToEulerRPY().ToVector() - orientation.ToVector()).norm(), 1e-12);
}

TEST_F(ControllerTest, AcceptsRoundedPandaToolOrientationWhileDisabled)
{
    // Measured Panda pose. The quaternion's norm differs from one by 2.6e-6.
    geometry_msgs::msg::Pose pose;
    pose.orientation.x = 0.10027373755057223;
    pose.orientation.y = 0.6227376038219474;
    pose.orientation.z = -0.1998504081305049;
    pose.orientation.w = 0.7497984485602028;
    feedback_.toolFrame = fer::MessageToPose(pose);
    feedback_.ready = false;
    ASSERT_TRUE(controller_->SetFeedback(feedback_, currentTime_));
    EXPECT_EQ(controller_->GetState(), "disabled");
    const auto result = SendCommand("enable");
    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.message.find("recover"), std::string::npos);
    const auto rotation = feedback_.toolFrame.RotationMatrix();
    EXPECT_TRUE((rotation.transpose() * rotation).isIdentity(1e-12));
}

TEST_F(ControllerTest, RestoringPermissionWithoutEnableDoesNotStartControl)
{
    feedback_.ready = false;
    feedback_.robotMode = fer::RobotMode::userStopped;
    ASSERT_TRUE(controller_->SetFeedback(feedback_, currentTime_));
    EXPECT_FALSE(SendCommand("park").success);
    for (bool ready : { false, true }) {
        currentTime_ += 0.01;
        feedback_.ready = ready;
        feedback_.robotMode = ready ? fer::RobotMode::idle : fer::RobotMode::userStopped;
        ASSERT_TRUE(controller_->SetFeedback(feedback_, currentTime_));
        EXPECT_TRUE(controller_->HasFreshFeedback(currentTime_));
        EXPECT_FALSE(controller_->Run(currentTime_).requestDriverEnable);
        EXPECT_EQ(controller_->GetState(), "disabled");
    }
    EXPECT_TRUE(SendCommand("enable").success);
}

TEST_F(ControllerTest, EnableWhileStoppedIsIdleWithoutTorqueOrTimeout)
{
    feedback_.ready = false;
    feedback_.robotMode = fer::RobotMode::userStopped;
    ASSERT_TRUE(controller_->SetFeedback(feedback_, currentTime_));
    ASSERT_TRUE(SendCommand("enable").success);
    for (int tick = 0; tick < 60; ++tick) {
        currentTime_ += 0.1;
        ASSERT_TRUE(controller_->SetFeedback(feedback_, currentTime_));
        const auto output = controller_->Run(currentTime_);
        EXPECT_FALSE(output.requestDriverEnable);
        EXPECT_TRUE(output.jointVelocity.isZero());
        EXPECT_TRUE(controller_->IsEnabled());
        ASSERT_EQ(controller_->GetState(), "idle");
    }
    EXPECT_TRUE(SendCommand("enable").success);
    EXPECT_FALSE(SendCommand("park").success);
    ASSERT_TRUE(SendCommand("stop").success);
    EXPECT_FALSE(controller_->Run(currentTime_).requestDriverEnable);
    EXPECT_TRUE(controller_->IsEnabled());
    feedback_.ready = true;
    feedback_.robotMode = fer::RobotMode::idle;
    ASSERT_TRUE(controller_->SetFeedback(feedback_, currentTime_));
    ASSERT_TRUE(controller_->Run(currentTime_).requestDriverEnable);
    EXPECT_EQ(controller_->GetState(), "enabling");
    EXPECT_FALSE(controller_->Run(currentTime_).requestDriverEnable);
    EXPECT_FALSE(SendCommand("park").success);
    feedback_.controlActive = true;
    ASSERT_TRUE(controller_->SetFeedback(feedback_, currentTime_));
    EXPECT_FALSE(controller_->Run(currentTime_).requestDriverEnable);
    EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
    EXPECT_EQ(controller_->GetState(), "idle");
}

TEST_F(ControllerTest, UserStopCancelsActiveAndQueuedMotionWithoutDisabling)
{
    Enable();
    for (bool queued : { false, true }) {
        fer::CommandRequest move;
        move.commandType = "move_joint_i_vel";
        move.jointSetpoint = { 0.1 };
        ASSERT_TRUE(controller_->ExecuteCommand(move, currentTime_).success);
        if (!queued) {
            ASSERT_GT(controller_->Run(currentTime_).jointVelocity.norm(), 0.0);
        }
        feedback_.ready = false;
        feedback_.controlActive = false;
        feedback_.robotMode = fer::RobotMode::userStopped;
        ASSERT_TRUE(controller_->SetFeedback(feedback_, currentTime_));
        EXPECT_EQ(controller_->GetState(), "idle");
        EXPECT_TRUE(controller_->IsEnabled());
        EXPECT_TRUE(controller_->GetRobotInfo().velocityGoal.isZero());
        EXPECT_FALSE(controller_->ExecuteCommand(move, currentTime_).success);
        EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());

        feedback_.ready = true;
        feedback_.robotMode = fer::RobotMode::idle;
        controller_->SetFeedback(feedback_, currentTime_);
        const auto hold = controller_->Run(currentTime_);
        EXPECT_TRUE(hold.requestDriverEnable);
        EXPECT_TRUE(hold.jointVelocity.isZero());
        feedback_.controlActive = true;
        controller_->SetFeedback(feedback_, currentTime_);
        controller_->Run(currentTime_);
        EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
        EXPECT_EQ(controller_->GetState(), "idle");
    }
}

TEST_F(ControllerTest, UserStopDuringDriverStartupReturnsToEnabledIdle)
{
    ASSERT_TRUE(SendCommand("enable").success);
    ASSERT_TRUE(controller_->Run(currentTime_).requestDriverEnable);
    feedback_.ready = false;
    feedback_.robotMode = fer::RobotMode::userStopped;
    controller_->SetFeedback(feedback_, currentTime_);
    EXPECT_FALSE(controller_->Run(currentTime_).requestDriverEnable);
    EXPECT_EQ(controller_->GetState(), "idle");
    EXPECT_TRUE(controller_->IsEnabled());
}

TEST_F(ControllerTest, DelayedUserStopCancelsCartesianGoalOnEitherSideOfWatchdogTick)
{
    for (bool timerFirst : { false, true }) {
        SCOPED_TRACE(timerFirst);
        controller_ = MakeController();
        feedback_.ready = true;
        feedback_.controlActive = false;
        feedback_.robotMode = fer::RobotMode::idle;
        feedback_.userStopAbort = false;
        ASSERT_TRUE(controller_->SetFeedback(feedback_, currentTime_));
        Enable();
        fer::CommandRequest move;
        move.commandType = "move_cartesian";
        move.moveType = "relative";
        move.targetPosition.z() = 0.02;
        ASSERT_TRUE(controller_->ExecuteCommand(move, currentTime_).success);
        ASSERT_GT(controller_->Run(currentTime_).jointVelocity.norm(), 0.0);
        currentTime_ += controller_->GetConfiguration().feedbackTimeout + 0.05;
        if (timerFirst) {
            EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
            EXPECT_FALSE(controller_->IsEnabled());
        }

        feedback_.ready = false;
        feedback_.controlActive = false;
        feedback_.robotMode = fer::RobotMode::userStopped;
        feedback_.userStopAbort = true;
        ASSERT_TRUE(controller_->SetFeedback(feedback_, currentTime_));
        const auto stopped = controller_->Run(currentTime_);
        ASSERT_EQ(controller_->GetState(), "idle");
        EXPECT_TRUE(controller_->IsEnabled());
        EXPECT_FALSE(stopped.requestDriverEnable);
        EXPECT_TRUE(stopped.jointVelocity.isZero());
        EXPECT_EQ(controller_->GetRobotInfo().goalResult, fer::GoalResult::none);
        EXPECT_NE(controller_->GetRobotInfo().status.find("Safety switch released"), std::string::npos);
        EXPECT_TRUE(controller_->GetRobotInfo().cartesianGoalFrame.isApprox(feedback_.toolFrame));
        EXPECT_FALSE(controller_->ExecuteCommand(move, currentTime_).success);

        feedback_.userStopAbort = false;
        feedback_.robotMode = fer::RobotMode::idle;
        feedback_.ready = true;
        ASSERT_TRUE(controller_->SetFeedback(feedback_, currentTime_ + 0.01));
        currentTime_ += 0.01;
        const auto hold = controller_->Run(currentTime_);
        EXPECT_TRUE(hold.requestDriverEnable);
        EXPECT_TRUE(hold.jointVelocity.isZero());
    }
}

TEST_F(ControllerTest, DelayedUserStopRequiresUninterruptedConfirmation)
{
    for (const std::string reason : { "unconfirmed", "disable", "stop", "intervening", "late", "error" }) {
        SCOPED_TRACE(reason);
        controller_ = MakeController();
        feedback_.ready = true;
        feedback_.controlActive = false;
        feedback_.hasError = false;
        feedback_.userStopAbort = false;
        feedback_.robotMode = fer::RobotMode::idle;
        ASSERT_TRUE(controller_->SetFeedback(feedback_, currentTime_));
        Enable();
        currentTime_ += controller_->GetConfiguration().feedbackTimeout + 0.01;
        EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
        if (reason == "disable" || reason == "stop") {
            ASSERT_TRUE(SendCommand(reason).success);
        } else if (reason == "intervening") {
            controller_->SetFeedback(feedback_, currentTime_);
        } else if (reason == "late") {
            currentTime_ += controller_->GetConfiguration().disableTimeout;
        }
        feedback_.ready = false;
        feedback_.controlActive = false;
        feedback_.robotMode = fer::RobotMode::userStopped;
        feedback_.hasError = reason == "error";
        feedback_.userStopAbort = reason != "unconfirmed";
        ASSERT_TRUE(controller_->SetFeedback(feedback_, currentTime_));
        EXPECT_FALSE(controller_->Run(currentTime_).requestDriverEnable);
        EXPECT_FALSE(controller_->IsEnabled());
        feedback_.robotMode = fer::RobotMode::idle;
        feedback_.ready = true;
        feedback_.hasError = false;
        feedback_.userStopAbort = false;
        ASSERT_TRUE(controller_->SetFeedback(feedback_, currentTime_));
        EXPECT_FALSE(controller_->Run(currentTime_).requestDriverEnable);
        EXPECT_FALSE(controller_->IsEnabled());
    }
}

TEST_F(ControllerTest, SwitchCyclePreservesParkedRestrictions)
{
    Enable();
    ASSERT_TRUE(SendCommand("park").success);
    controller_->Run(currentTime_);
    feedback_.jointPosition = controller_->GetConfiguration().parkedJointsPos;
    controller_->SetFeedback(feedback_, currentTime_);
    controller_->Run(currentTime_);
    controller_->Run(currentTime_);
    ASSERT_EQ(controller_->GetState(), "parked");

    feedback_.controlActive = false;
    feedback_.ready = false;
    feedback_.robotMode = fer::RobotMode::userStopped;
    controller_->SetFeedback(feedback_, currentTime_);
    EXPECT_EQ(controller_->GetState(), "parked");
    EXPECT_TRUE(controller_->IsEnabled());
    EXPECT_FALSE(SendCommand("unpark").success);
    feedback_.ready = true;
    feedback_.robotMode = fer::RobotMode::idle;
    controller_->SetFeedback(feedback_, currentTime_);
    ASSERT_TRUE(controller_->Run(currentTime_).requestDriverEnable);
    feedback_.controlActive = true;
    controller_->SetFeedback(feedback_, currentTime_);
    controller_->Run(currentTime_);
    controller_->Run(currentTime_);
    EXPECT_EQ(controller_->GetState(), "parked");
    EXPECT_TRUE(SendCommand("unpark").success);
}

TEST_F(ControllerTest, UserStopCannotOverrideShutdownFaultOrFeedbackLoss)
{
    for (const std::string reason : { "disable", "recover", "timeout", "gap", "error", "mode" }) {
        SCOPED_TRACE(reason);
        controller_ = MakeController();
        feedback_.robotMode = fer::RobotMode::userStopped;
        feedback_.ready = false;
        ASSERT_TRUE(controller_->SetFeedback(feedback_, currentTime_));
        ASSERT_TRUE(SendCommand("enable").success);
        ASSERT_FALSE(controller_->Run(currentTime_).requestDriverEnable);
        if (reason == "timeout" || reason == "gap") {
            currentTime_ += controller_->GetConfiguration().feedbackTimeout + 0.1;
            if (reason == "timeout") {
                EXPECT_FALSE(controller_->Run(currentTime_).requestDriverEnable);
            }
        } else if (reason == "error" || reason == "mode") {
            feedback_.hasError = reason == "error";
            if (reason == "mode") {
                feedback_.robotMode = fer::RobotMode::other;
            }
            ASSERT_TRUE(controller_->SetFeedback(feedback_, currentTime_));
            feedback_.hasError = false;
        } else {
            ASSERT_TRUE(SendCommand(reason).success);
        }
        feedback_.ready = true;
        feedback_.robotMode = fer::RobotMode::idle;
        ASSERT_TRUE(controller_->SetFeedback(feedback_, currentTime_));
        for (int i = 0; i < 3; ++i) {
            EXPECT_FALSE(controller_->Run(currentTime_).requestDriverEnable);
            EXPECT_FALSE(controller_->IsEnabled());
        }
        EXPECT_EQ(controller_->GetState(), reason == "error" ? "fault" : "disabled");
    }
}

TEST(MessageConversions, RejectsInvalidQuaternionsBeforeNormalization)
{
    geometry_msgs::msg::Pose pose;
    for (double w : { 0.0, 1.00002, std::numeric_limits<double>::quiet_NaN() }) {
        pose.orientation.w = w;
        EXPECT_THROW(fer::MessageToPose(pose), std::invalid_argument);
    }
}

TEST_F(ControllerTest, NormalizesRoundedFlangeRotationAndPreservesToolOffset)
{
    const double c = 0.707099974155426;
    feedback_.flangeToTool << c, c, 0, 0, -c, c, 0, 0, 0, 0, 1, 0.10339999943971634, 0, 0, 0, 1;
    const auto q = fer::PoseToMessage(feedback_.flangeToTool).orientation;
    EXPECT_NEAR(Eigen::Quaterniond(q.w, q.x, q.y, q.z).norm(), 1.0, 1e-12);
    ASSERT_TRUE(controller_->SetFeedback(feedback_, currentTime_));
    const auto& frame = controller_->GetRobotInfo().feedback.flangeToTool;
    EXPECT_TRUE(frame.RotationMatrix().isApprox(model_.FlangeToTool().RotationMatrix(), 1e-12));
    EXPECT_EQ(frame.TranslationVector(), feedback_.flangeToTool.TranslationVector());
}

TEST_F(ControllerTest, RejectsDistortedOrReflectedFlangeRotation)
{
    for (double z : { 1.00002, -1.0 }) {
        feedback_.flangeToTool(2, 2) = z;
        EXPECT_FALSE(controller_->SetFeedback(feedback_, currentTime_));
        EXPECT_EQ(controller_->GetState(), "fault");
        EXPECT_EQ(controller_->GetRobotInfo().status, "Invalid flange-to-tool rotation");
    }
}

TEST_F(ControllerTest, CartesianGoalReportsBothErrorsOnlyWhenBothAreWithinTolerance)
{
    Enable();
    fer::CommandRequest move;
    move.commandType = "move_cartesian";
    move.moveType = "relative";
    for (const auto& target : { Eigen::Vector2d(0.003, 0.005), Eigen::Vector2d(0.001, 0.02),
             Eigen::Vector2d(0.001, 0.005) }) {
        move.targetPosition.z() = target.x();
        move.targetOrientation = rml::EulerRPY(0.0, 0.0, target.y());
        ASSERT_TRUE(controller_->ExecuteCommand(move, currentTime_).success);
        const auto output = controller_->Run(currentTime_);
        const bool reached = target.x() < 0.002 && target.y() < 0.01;
        EXPECT_EQ(controller_->GetRobotInfo().goalResult,
            reached ? fer::GoalResult::reached : fer::GoalResult::none);
        if (reached) {
            EXPECT_TRUE(output.jointVelocity.isZero());
        }
    }
    controller_->Run(currentTime_);
    EXPECT_EQ(controller_->GetState(), "idle");
    const auto& info = controller_->GetRobotInfo();
    EXPECT_EQ(info.goalResult, fer::GoalResult::none);
    EXPECT_NE(info.status.find("Cartesian goal reached"), std::string::npos);
    EXPECT_NE(info.status.find("0.001 m (limit 0.002 m)"), std::string::npos);
    EXPECT_NE(info.status.find("limit 0.01 rad"), std::string::npos);
}

TEST_F(ControllerTest, JointGoalRequiresPositionAndConfiguredSettlingSpeed)
{
    configuration_.lookup("jointVelocityThreshold") = 0.015;
    controller_ = MakeController();
    controller_->SetFeedback(feedback_, currentTime_);
    Enable();
    fer::CommandRequest move;
    move.commandType = "move_joint_i_pos";
    move.jointSetpoint = { 0.01 };
    ASSERT_TRUE(controller_->ExecuteCommand(move, currentTime_).success);
    controller_->Run(currentTime_);
    EXPECT_EQ(controller_->GetRobotInfo().goalResult, fer::GoalResult::none);
    feedback_.jointPosition[0] = 0.008;
    feedback_.jointVelocity[6] = -0.015;
    controller_->SetFeedback(feedback_, currentTime_);
    controller_->Run(currentTime_);
    EXPECT_EQ(controller_->GetRobotInfo().goalResult, fer::GoalResult::none);
    feedback_.jointVelocity[6] = -0.012;
    controller_->SetFeedback(feedback_, currentTime_);
    EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
    EXPECT_EQ(controller_->GetRobotInfo().goalResult, fer::GoalResult::reached);
    controller_->Run(currentTime_);
    EXPECT_EQ(controller_->GetState(), "idle");
    const auto& info = controller_->GetRobotInfo();
    EXPECT_EQ(info.goalResult, fer::GoalResult::none);
    EXPECT_NE(info.status.find("Joint goal reached"), std::string::npos);
    EXPECT_NE(info.status.find("0.002 rad (limit 0.01 rad)"), std::string::npos);
    EXPECT_NE(info.status.find("0.012 rad/s (limit 0.015 rad/s)"), std::string::npos);
}

TEST_F(ControllerTest, JointSettlingSpeedIsPositiveAndOptionalForExistingConfigs)
{
    configuration_.lookup("jointVelocityThreshold") = 0.0;
    EXPECT_THROW(MakeController(), std::invalid_argument);
    configuration_.getRoot().remove("jointVelocityThreshold");
    EXPECT_DOUBLE_EQ(MakeController()->GetConfiguration().jointVelocityThreshold, 0.03);
}

TEST_F(ControllerTest, MoveTimeoutReportsResidualErrorsAndStopsImmediately)
{
    Enable();
    for (const std::string type : { "move_cartesian", "move_joint_i_pos" }) {
        fer::CommandRequest move;
        move.commandType = type;
        move.moveType = "relative";
        move.targetPosition.z() = 0.02;
        move.jointSetpoint = { 0.1 };
        ASSERT_TRUE(controller_->ExecuteCommand(move, currentTime_).success);
        controller_->Run(currentTime_);
        currentTime_ += controller_->GetConfiguration().moveTimeout + 0.01;
        controller_->SetFeedback(feedback_, currentTime_);
        EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
        const auto& info = controller_->GetRobotInfo();
        EXPECT_EQ(info.goalResult, fer::GoalResult::timedOut);
        EXPECT_NE(info.status.find("move timed out"), std::string::npos);
        EXPECT_NE(info.status.find("limit"), std::string::npos);
        controller_->Run(currentTime_);
        EXPECT_EQ(info.goalResult, fer::GoalResult::none);
        EXPECT_EQ(controller_->GetState(), "idle");
    }
}

TEST_F(ControllerTest, CartesianLoopConvergesThroughRealTPIKSolver)
{
    Enable();
    fer::CommandRequest request;
    request.commandType = "move_cartesian";
    request.moveType = "relative";
    request.targetPosition = { 0.02, 0.01, 0.01 };
    ASSERT_TRUE(controller_->ExecuteCommand(request, currentTime_).success);
    controller_->Run(currentTime_);
    for (int step = 0; step < 2000 && controller_->GetState() != "idle"; ++step) {
        fer::ControlOutput output = controller_->Run(currentTime_);
        ASSERT_TRUE(output.jointVelocity.allFinite());
        EXPECT_LE(output.jointVelocity.cwiseAbs().maxCoeff(), 0.350001);
        feedback_.jointVelocity = output.jointVelocity;
        feedback_.jointPosition += output.jointVelocity * 0.01;
        UpdateKinematics();
        currentTime_ += 0.01;
        controller_->SetFeedback(feedback_, currentTime_);
    }
    EXPECT_EQ(controller_->GetState(), "idle");
    EXPECT_LT(rml::CartesianError(feedback_.toolFrame, controller_->GetRobotInfo().cartesianGoalFrame)
                  .LinearVector()
                  .norm(),
        0.0021);
}

TEST_F(ControllerTest, InvalidFeedbackFaultsImmediately)
{
    Enable();
    feedback_.jointPosition[0] = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(controller_->SetFeedback(feedback_, currentTime_));
    EXPECT_EQ(controller_->GetState(), "fault");
    EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
}

TEST_F(ControllerTest, CommandsWaitForTheControlTimer)
{
    Enable();
    fer::CommandRequest request;
    request.commandType = "move_joint_i_pos";
    request.jointSetpoint = { 0.1 };
    ASSERT_TRUE(controller_->ExecuteCommand(request, currentTime_).success);
    EXPECT_EQ(controller_->GetState(), "idle");
    EXPECT_EQ(controller_->GetActionManager()->CurrentActionID(), "Idle");

    EXPECT_GT(controller_->Run(currentTime_).jointVelocity[0], 0.0);
    EXPECT_EQ(controller_->GetState(), "move_joints_pos");
    EXPECT_EQ(controller_->GetActionManager()->CurrentActionID(), "MoveJointsPosition");

    ASSERT_TRUE(SendCommand("stop").success);
    EXPECT_EQ(controller_->GetState(), "move_joints_pos");
    EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
    EXPECT_EQ(controller_->GetState(), "idle");
}

TEST_F(ControllerTest, StateCompletionWaitsForTheNextControlCycle)
{
    Enable();
    fer::CommandRequest request;
    request.commandType = "move_joint_i_pos";
    request.jointSetpoint = { 0.1 };
    ASSERT_TRUE(controller_->ExecuteCommand(request, currentTime_).success);
    controller_->Run(currentTime_);

    feedback_.jointPosition[0] = 0.1;
    controller_->SetFeedback(feedback_, currentTime_);
    controller_->Run(currentTime_);
    EXPECT_EQ(controller_->GetState(), "move_joints_pos");
    EXPECT_EQ(controller_->GetActionManager()->CurrentActionID(), "MoveJointsPosition");

    EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
    EXPECT_EQ(controller_->GetState(), "idle");
    EXPECT_EQ(controller_->GetActionManager()->CurrentActionID(), "Idle");
}

TEST_F(ControllerTest, RejectsMotionCommandsWhileParkingAndUnparking)
{
    Enable();
    ASSERT_TRUE(SendCommand("park").success);
    controller_->Run(currentTime_);
    ASSERT_EQ(controller_->GetState(), "parking");

    for (const std::string state : { "parking", "unparking" }) {
        SCOPED_TRACE(state);
        ASSERT_EQ(controller_->GetState(), state);
        for (const std::string command : { "enable", "park", "unpark", "move_joints_pos", "move_joint_i_pos",
                 "move_joints_vel", "move_joint_i_vel", "move_cartesian" }) {
            SCOPED_TRACE(command);
            fer::CommandRequest request;
            request.commandType = command;
            request.jointSetpoint.assign(
                feedback_.jointPosition.data(), feedback_.jointPosition.data() + fer::ARM_JOINTS);
            if (command == "move_joints_vel") {
                request.jointSetpoint.assign(fer::ARM_JOINTS, 0.1);
            } else if (command == "move_joint_i_pos" || command == "move_joint_i_vel") {
                request.jointSetpoint = { 0.1 };
            }
            auto result = controller_->ExecuteCommand(request, currentTime_);
            EXPECT_FALSE(result.success);
            EXPECT_EQ(result.message, "Command " + command + " is not allowed in state " + state);
            EXPECT_EQ(controller_->GetState(), state);
        }

        if (state == "parking") {
            feedback_.jointPosition = controller_->GetConfiguration().parkedJointsPos;
            controller_->SetFeedback(feedback_, currentTime_);
            controller_->Run(currentTime_);
            controller_->Run(currentTime_);
            ASSERT_EQ(controller_->GetState(), "parked");
            ASSERT_TRUE(SendCommand("unpark").success);
            controller_->Run(currentTime_);
        }
    }
}

TEST_F(ControllerTest, IdleAllowsUnpark)
{
    Enable();
    ASSERT_TRUE(SendCommand("unpark").success);
    EXPECT_EQ(controller_->GetState(), "idle");
    controller_->Run(currentTime_);
    EXPECT_EQ(controller_->GetState(), "unparking");
}

TEST_F(ControllerTest, EnableInIdleKeepsTheControllerEnabled)
{
    Enable();
    ASSERT_TRUE(SendCommand("enable").success);
    EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
    EXPECT_EQ(controller_->GetState(), "idle");
    EXPECT_TRUE(controller_->IsEnabled());
}

TEST_F(ControllerTest, SimulationAllowsJointPositionMovesFromParked)
{
    controller_ = MakeController(true);
    controller_->SetFeedback(feedback_, currentTime_);
    Enable();
    ASSERT_TRUE(SendCommand("park").success);
    controller_->Run(currentTime_);
    feedback_.jointPosition = controller_->GetConfiguration().parkedJointsPos;
    controller_->SetFeedback(feedback_, currentTime_);
    controller_->Run(currentTime_);
    controller_->Run(currentTime_);
    ASSERT_EQ(controller_->GetState(), "parked");

    fer::CommandRequest request;
    request.commandType = "move_joints_pos";
    request.jointSetpoint.assign(
        fer::HomeJointPosition().data(), fer::HomeJointPosition().data() + fer::ARM_JOINTS);
    ASSERT_TRUE(controller_->ExecuteCommand(request, currentTime_).success);
    EXPECT_EQ(controller_->GetState(), "parked");
    EXPECT_GT(controller_->Run(currentTime_).jointVelocity.norm(), 0.0);
    EXPECT_EQ(controller_->GetState(), "move_joints_pos");
}

TEST_F(ControllerTest, StopAndDisableCancelCommandsBeforeTheTimerAppliesThem)
{
    for (const std::string command : { "stop", "disable" }) {
        SCOPED_TRACE(command);
        controller_ = MakeController();
        feedback_.controlActive = false;
        controller_->SetFeedback(feedback_, currentTime_);
        ASSERT_TRUE(SendCommand("enable").success);
        ASSERT_TRUE(SendCommand(command).success);
        EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
        controller_->Run(currentTime_);
        EXPECT_EQ(controller_->GetState(), "disabled");

        Enable();
        ASSERT_TRUE(SendCommand("park").success);
        ASSERT_TRUE(SendCommand(command).success);
        EXPECT_TRUE(controller_->Run(currentTime_).jointVelocity.isZero());
        EXPECT_EQ(controller_->GetState(), command == "stop" ? "idle" : "disabling");
    }
}

TEST_F(ControllerTest, RepeatedVelocityCommandsDoNotReenterTheState)
{
    Enable();
    fer::CommandRequest request;
    request.commandType = "move_joint_i_vel";
    request.jointSetpoint = { 0.1 };
    ASSERT_TRUE(controller_->ExecuteCommand(request, currentTime_).success);
    controller_->Run(currentTime_);
    double stateEntryTime = controller_->GetRobotInfo().stateEntryTime;

    currentTime_ += 0.01;
    controller_->SetFeedback(feedback_, currentTime_);
    request.jointSetpoint = { 0.2 };
    ASSERT_TRUE(controller_->ExecuteCommand(request, currentTime_).success);
    EXPECT_NEAR(controller_->Run(currentTime_).jointVelocity[0], 0.2, 1e-4);
    EXPECT_EQ(controller_->GetState(), "move_joints_vel");
    EXPECT_EQ(controller_->GetRobotInfo().stateEntryTime, stateEntryTime);
}

}
