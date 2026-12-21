#include <base/iarc.h>
#include <gtest/gtest.h>

#include <manipulation/core/robotmodel.h>
#include <manipulation/mpc/underact.h>

#include "test_urdf.h"

namespace {

double hoverThrust() {
    return 4.4069 * 9.81;
}

arc::ManipulationConfig makeConfig() {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    return config;
}

arc::MpcReference hoverReference(const arc::UamState& state, const arc::Pose& ee) {
    arc::MpcReference reference;
    reference.eePose = ee;
    reference.joint = state.jointPosition;
    reference.basePosition = state.position;
    reference.baseVelocity = state.velocity;
    return reference;
}

TEST(UnderactTest, HoverCommandIsFinite) {
    arc::UnderAct mpc(makeConfig());
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.3, 0.5, 0.0);

    const arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::Pose ee = kinematics.forwardKinematics(state, false);
    const arc::MpcReference reference = hoverReference(state, ee);

    arc::WrenchCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, command));
    EXPECT_EQ(mpc.lastStatus(), 0);
    EXPECT_TRUE(command.force.allFinite());
    EXPECT_TRUE(command.torque.allFinite());
    EXPECT_TRUE(command.joint.allFinite());
    EXPECT_NEAR(command.force.z(), hoverThrust(), 2.0);
    EXPECT_LT(command.force.head<2>().norm(), 2.0);
    EXPECT_GT(mpc.solveTimeMs(), 0.0);
}

TEST(UnderactTest, ExternalForceChangesThrust) {
    arc::UnderAct mpc(makeConfig());
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.3, 0.5, 0.0);

    const arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::Pose ee = kinematics.forwardKinematics(state, false);
    const arc::MpcReference reference = hoverReference(state, ee);

    arc::WrenchCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, command));
    const double nominalThrust = command.force.z();

    arc::WrenchEstimate estimate;
    estimate.valid = true;
    estimate.forceWorld = arc::Vec3d(0.0, 0.0, 8.0);
    mpc.setDisturbanceEstimate(estimate);
    ASSERT_TRUE(mpc.solve(state, reference, command));
    EXPECT_LT(command.force.z(), nominalThrust - 2.0);

    estimate.forceWorld = arc::Vec3d(0.0, 0.0, -8.0);
    mpc.setDisturbanceEstimate(estimate);
    ASSERT_TRUE(mpc.solve(state, reference, command));
    EXPECT_GT(command.force.z(), nominalThrust + 2.0);

    mpc.setDisturbanceEstimate(arc::WrenchEstimate());
    ASSERT_TRUE(mpc.solve(state, reference, command));
    EXPECT_NEAR(command.force.z(), nominalThrust, 2.0);
}

TEST(UnderactTest, TiltCommandRespectsLimits) {
    arc::UnderAct mpc(makeConfig());
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.3, 0.5, 0.0);

    const arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::Pose ee = kinematics.forwardKinematics(state, false);
    arc::MpcReference reference = hoverReference(state, ee);
    reference.eePose.position.x() += 0.1;

    arc::WrenchCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, command));
    EXPECT_TRUE(command.force.allFinite());
    EXPECT_LE(command.force.z(), 92.0 + 1e-6);
    EXPECT_TRUE(command.torque.allFinite());
}

TEST(UnderactTest, RepeatedSolveReusesTrajectory) {
    arc::UnderAct mpc(makeConfig());
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.3, 0.5, 0.0);

    const arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::Pose ee = kinematics.forwardKinematics(state, false);
    const arc::MpcReference reference = hoverReference(state, ee);

    for (int iteration = 0; iteration < 120; ++ iteration) {
        arc::WrenchCommand command;
        ASSERT_TRUE(mpc.solve(state, reference, command));
        EXPECT_LT(mpc.solveTimeMs(), 50.0);
    }
}

TEST(UnderactTest, TimeStepsMatchGenerator) {
    arc::UnderAct mpc(makeConfig());
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }
    const auto& timeSteps = mpc.timeSteps();
    EXPECT_NEAR(timeSteps[0], 0.01, 1e-9);
    double total = 0.0;
    for (double step : timeSteps) {
        total += step;
    }
    EXPECT_NEAR(total, 0.64, 1e-9);
}

TEST(UnderactTest, WarmUpBuildsTrajectory) {
    arc::UnderAct mpc(makeConfig());
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.3, 0.5, 0.0);

    const arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::Pose ee = kinematics.forwardKinematics(state, false);
    const arc::MpcReference reference = hoverReference(state, ee);

    arc::WrenchCommand warmCommand;
    ASSERT_TRUE(mpc.warmUp(state, reference, warmCommand));
    EXPECT_TRUE(mpc.hasTrajectory());

    arc::MpcReference target = reference;
    target.eePose.position.x() += 0.1;
    arc::WrenchCommand command;
    ASSERT_TRUE(mpc.solve(state, target, command));
}

TEST(UnderactTest, StaleTrajectoryFallsBackToCold) {
    arc::UnderAct mpc(makeConfig());
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.3, 0.5, 0.0);

    const arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::Pose ee = kinematics.forwardKinematics(state, false);
    const arc::MpcReference reference = hoverReference(state, ee);

    arc::WrenchCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, command));
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    ASSERT_TRUE(mpc.solve(state, reference, command));
}

TEST(UnderactTest, SequenceSolveUsesNodeGrid) {
    arc::UnderAct mpc(makeConfig());
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.3, 0.5, 0.0);

    const arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::Pose ee = kinematics.forwardKinematics(state, false);
    const arc::MpcReference reference = hoverReference(state, ee);

    const auto& times = mpc.nodeTimes();
    ASSERT_EQ(times.size(), static_cast<size_t>(arc::kMpcHorizon + 1));
    EXPECT_DOUBLE_EQ(times[0], 0.0);
    EXPECT_NEAR(times[arc::kMpcHorizon], 0.64, 1e-9);
    for (int stage = 0; stage < arc::kMpcHorizon; ++ stage) {
        EXPECT_NEAR(times[stage + 1] - times[stage],
            mpc.timeSteps()[stage], 1e-12);
    }

    arc::MpcReferenceSequence sequence;
    sequence.fill(reference);
    sequence[arc::kMpcHorizon].baseVelocity = arc::Vec3d(0.1, 0.0, 0.0);
    arc::WrenchCommand command;
    ASSERT_TRUE(mpc.solve(state, sequence, command));
    EXPECT_TRUE(command.force.allFinite());
    EXPECT_TRUE(command.joint.allFinite());
}

TEST(UnderactTest, GravityParameterChangesHoverThrust) {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    config.robot.gravity = arc::Vec3d(0.0, 0.0, -5.0);
    arc::UnderAct mpc(config);
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.3, 0.5, 0.0);

    const arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::Pose ee = kinematics.forwardKinematics(state, false);
    const arc::MpcReference reference = hoverReference(state, ee);

    arc::WrenchCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, command));
    EXPECT_NEAR(command.force.z(), 4.4069 * 5.0, 3.0);
}

TEST(UnderactTest, ResetClearsSolver) {
    arc::UnderAct mpc(makeConfig());
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }
    mpc.reset();
    EXPECT_TRUE(mpc.initialized());
    EXPECT_EQ(mpc.lastStatus(), 0);
}

TEST(UnderactTest, ModelErrorForceChangesThrust) {
    arc::UnderAct mpc(makeConfig());
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.3, 0.5, 0.0);

    const arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::Pose ee = kinematics.forwardKinematics(state, false);
    const arc::MpcReference reference = hoverReference(state, ee);

    arc::WrenchCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, command));
    const double nominalThrust = command.force.z();

    mpc.setModelErrorWrench(arc::Vec3d(0.0, 0.0, 8.0), arc::Vec3d::Zero());
    ASSERT_TRUE(mpc.solve(state, reference, command));
    EXPECT_LT(command.force.z(), nominalThrust - 2.0);

    mpc.setModelErrorWrench(arc::Vec3d(0.0, 0.0, -8.0), arc::Vec3d::Zero());
    ASSERT_TRUE(mpc.solve(state, reference, command));
    EXPECT_GT(command.force.z(), nominalThrust + 2.0);
}

TEST(UnderactTest, PredictsBasePoseForIntegralTerm) {
    arc::UnderAct mpc(makeConfig());
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.3, 0.5, 0.0);

    const arc::ManipulationConfig config = makeConfig();
    const arc::RobotModel kinematics(config.robot.descriptionFile);
    const arc::WholeBodyParameters home = kinematics.wholeBodyParameters(
        config.robot.arm.homeJoint, 0.0);
    const arc::Pose ee = kinematics.forwardKinematics(state, false);
    const arc::MpcReference reference = hoverReference(state, ee);

    arc::Vec3d predictedPosition;
    Eigen::Quaterniond predictedOrientation;
    EXPECT_FALSE(mpc.samplePredictedComPose(0.0, predictedPosition, predictedOrientation));

    arc::WrenchCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, command));
    ASSERT_TRUE(mpc.samplePredictedComPose(0.0, predictedPosition, predictedOrientation));
    const arc::Vec3d expectedCom = state.position + state.orientation * home.com;
    EXPECT_TRUE(predictedPosition.isApprox(expectedCom, 1e-6));
    EXPECT_TRUE(predictedOrientation.isApprox(state.orientation, 1e-6));
    ASSERT_TRUE(mpc.samplePredictedComPose(mpc.nodeTimes()[1], predictedPosition, predictedOrientation));
    EXPECT_TRUE(predictedPosition.allFinite());
    EXPECT_NEAR(predictedOrientation.norm(), 1.0, 1e-9);
    EXPECT_FALSE(mpc.samplePredictedComPose(-0.1, predictedPosition, predictedOrientation));
    EXPECT_FALSE(mpc.samplePredictedComPose(mpc.nodeTimes()[arc::kMpcHorizon] + 0.1, predictedPosition, predictedOrientation));

    mpc.reset();
    EXPECT_FALSE(mpc.samplePredictedComPose(0.0, predictedPosition, predictedOrientation));
}

TEST(UnderactTest, RotorThrustConstraintFromUrdf) {
    arc::ManipulationConfig config = makeConfig();
    arc::UnderAct mpc(config);
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.3, 0.5, 0.0);

    const arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::WholeBodyParameters body = kinematics.wholeBodyParameters(state.jointPosition, 0.0);
    mpc.setModelParameters(body.mass, body.com, body.inertia);
    const arc::MpcReference reference = hoverReference(
        state, kinematics.forwardKinematics(state, false));

    arc::WrenchEstimate estimate;
    estimate.valid = true;
    estimate.torqueBody = arc::Vec3d(8.0, 0.0, 0.0);
    mpc.setDisturbanceEstimate(estimate);

    arc::WrenchCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, command));
    const arc::Vec3d com = body.com;
    arc::Vec6d wrench = arc::Vec6d::Zero();
    wrench.head<3>() = state.orientation.conjugate() * command.force;
    wrench.tail<3>() = command.torque;
    arc::Vec4d thrusts = arc::Vec4d::Zero();
    ASSERT_TRUE(kinematics.rotorThrusts(wrench, com, thrusts));
    for (int i = 0; i < 4; ++ i) {
        EXPECT_GE(thrusts[i], -1e-4);
        EXPECT_LE(thrusts[i], kinematics.rotors()[static_cast<size_t>(i)].maxThrust + 1e-4);
    }
}

} // namespace
