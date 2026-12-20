#include <base/iarc.h>
#include <gtest/gtest.h>

#include <manipulation/control/safety.h>

#include "test_urdf.h"

namespace {

arc::SafetyMonitor makeMonitor(const arc::SafetyConfig& config) {
    return arc::SafetyMonitor(config, arc::RobotModel(arc_test::urdfPath()), arc::GoalConfig());
}

arc::SafetyMonitor makeMonitor() {
    return makeMonitor(arc::SafetyConfig());
}

arc::SafetyInput makeInput(double now) {
    arc::SafetyInput input;
    input.now = now;
    input.odomStamp = now;
    input.jointStamp = now;
    input.hasState = true;
    input.state.orientation = Eigen::Quaterniond::Identity();
    input.state.jointPosition = arc::Vec4d::Zero();
    return input;
}

TEST(SafetyMonitorTest, NominalIsOk) {
    arc::SafetyMonitor monitor = makeMonitor();
    EXPECT_EQ(monitor.tick(makeInput(1.0)).action, arc::SafetyAction::OK);
}

TEST(SafetyMonitorTest, TimeoutsHold) {
    arc::SafetyMonitor monitor = makeMonitor();
    arc::SafetyInput input = makeInput(1.0);
    input.odomStamp = 0.85;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::HOLD);

    input = makeInput(1.0);
    input.jointStamp = 0.85;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::HOLD);
}

TEST(SafetyMonitorTest, NegativeTimestampsHold) {
    arc::SafetyMonitor monitor = makeMonitor();
    arc::SafetyInput input = makeInput(1.0);
    input.odomStamp = 1.1;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::HOLD);
    input = makeInput(1.0);
    input.jointStamp = 1.1;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::HOLD);
    input = makeInput(1.0);
    input.lioDegraded = true;
    input.lioDegradedFor = -0.1;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::HOLD);
}

TEST(SafetyMonitorTest, TiltAborts) {
    arc::SafetyMonitor monitor = makeMonitor();
    arc::SafetyInput input = makeInput(1.0);
    input.state.orientation = arc::misc::quaternionFromRpy(0.0, 0.8, 0.0);
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::ABORT);
}

TEST(SafetyMonitorTest, JointLimitAborts) {
    arc::SafetyMonitor monitor = makeMonitor();
    arc::SafetyInput input = makeInput(1.0);
    input.state.jointPosition[0] = arc::__pi__ - 0.01;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::ABORT);
}

TEST(SafetyMonitorTest, EstopLands) {
    arc::SafetyMonitor monitor = makeMonitor();
    arc::SafetyInput input = makeInput(1.0);
    input.emergencyStop = true;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::LAND);
}

TEST(SafetyMonitorTest, SolverFailuresEscalate) {
    arc::SafetyConfig config;
    config.solverHoldFailures = 2;
    config.maxSolverFailures = 5;
    arc::SafetyMonitor monitor = makeMonitor(config);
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
    arc::SafetyMonitor monitor = makeMonitor(config);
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
    arc::SafetyMonitor monitor = makeMonitor(config);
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
    arc::SafetyMonitor monitor = makeMonitor(config);
    arc::SafetyInput input = makeInput(1.0);
    input.solverStatus = 1;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::OK);
    input.solverStatus = 0;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::OK);
    input.solverStatus = 1;
    EXPECT_EQ(monitor.tick(input).action, arc::SafetyAction::OK);
}

} // namespace
