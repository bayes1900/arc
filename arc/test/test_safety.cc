#include <gtest/gtest.h>

#include <grasp/core/graspgeometry.h>
#include <grasp/mission/safety.h>

namespace {

arc::SafetyInput makeInput(double now) {
    arc::SafetyInput input;
    input.now = now;
    input.odomStamp = now;
    input.jointStamp = now;
    input.targetStamp = now;
    input.hasState = true;
    input.battery = 1.0;
    input.communicationOk = true;
    input.state.orientation = Eigen::Quaterniond::Identity();
    input.state.jointPosition = arc::Vec4d::Zero();
    return input;
}

TEST(SafetyMonitorTest, NominalIsOk) {
    arc::SafetyMonitor monitor;
    EXPECT_EQ(monitor.tick(makeInput(1.0)).action, arc::SafetyAction::OK);
}

TEST(SafetyMonitorTest, TimeoutsHold) {
    arc::SafetyMonitor monitor;
    arc::SafetyInput input = makeInput(1.0);
    input.odomStamp = 0.9;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::HOLD);

    input = makeInput(1.0);
    input.jointStamp = 0.9;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::HOLD);

    input = makeInput(1.0);
    input.targetValid = true;
    input.targetStamp = 0.5;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::HOLD);
}

TEST(SafetyMonitorTest, TiltAborts) {
    arc::SafetyMonitor monitor;
    arc::SafetyInput input = makeInput(1.0);
    input.state.orientation = arc::quaternionFromRpy(0.0, 0.8, 0.0);
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::ABORT);
}

TEST(SafetyMonitorTest, JointLimitAborts) {
    arc::SafetyMonitor monitor;
    arc::SafetyInput input = makeInput(1.0);
    input.state.jointPosition[0] = arc::GRASP_PI - 0.01;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::ABORT);
}

TEST(SafetyMonitorTest, ClearanceAborts) {
    arc::SafetyMonitor monitor;
    arc::SafetyInput input = makeInput(1.0);
    input.clearance = 0.05;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::ABORT);
}

TEST(SafetyMonitorTest, BatteryAndEstopLand) {
    arc::SafetyMonitor monitor;
    arc::SafetyInput input = makeInput(1.0);
    input.battery = 0.1;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::LAND);

    input = makeInput(1.0);
    input.emergencyStop = true;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::LAND);
}

TEST(SafetyMonitorTest, SolverFailuresEscalate) {
    arc::SafetyConfig config;
    config.solverHoldFailures = 2;
    config.maxSolverFailures = 5;
    arc::SafetyMonitor monitor(config);
    arc::SafetyInput input = makeInput(1.0);
    input.solverStatus = 1;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::OK);
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::RECOVER);
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::RECOVER);
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::RECOVER);
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::ABORT);

    monitor.reset();
    input.solverStatus = 0;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::OK);
}

TEST(SafetyMonitorTest, SolverRecoveryClearsFailures) {
    arc::SafetyConfig config;
    config.solverHoldFailures = 2;
    config.maxSolverFailures = 5;
    arc::SafetyMonitor monitor(config);
    arc::SafetyInput input = makeInput(1.0);
    input.solverStatus = 1;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::OK);
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::RECOVER);
    input.solverStatus = 0;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::OK);
    input.solverStatus = 1;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::OK);
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::RECOVER);
}

TEST(SafetyMonitorTest, SolverRecoveryLimit) {
    arc::SafetyConfig config;
    config.solverHoldFailures = 1;
    config.maxSolverFailures = 10;
    config.maxRecoveryEpisodes = 1;
    arc::SafetyMonitor monitor(config);
    arc::SafetyInput input = makeInput(1.0);
    input.solverStatus = 1;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::RECOVER);
    input.solverStatus = 0;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::OK);
    input.solverStatus = 1;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::ABORT);
}

TEST(SafetyMonitorTest, SolverRecoversFromSingleFailure) {
    arc::SafetyConfig config;
    config.solverHoldFailures = 2;
    config.maxSolverFailures = 5;
    arc::SafetyMonitor monitor(config);
    arc::SafetyInput input = makeInput(1.0);
    input.solverStatus = 1;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::OK);
    input.solverStatus = 0;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::OK);
    input.solverStatus = 1;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::OK);
}

} // namespace
