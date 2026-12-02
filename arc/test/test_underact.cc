#include <gtest/gtest.h>

#include <chrono>
#include <thread>

#include <grasp/mpc/eemodel.h>
#include <grasp/mpc/underact.h>

namespace {

double hoverThrust() {
    return 4.4069 * 9.81;
}

arc::MpcReference hoverReference(const arc::UamState& state, const arc::EeState& ee) {
    arc::MpcReference reference;
    reference.eePosition = ee.position;
    reference.eeOrientation = ee.orientation;
    reference.joint = state.jointPosition;
    reference.baseYaw = 0.0;
    reference.gripper = 0.0;
    return reference;
}

TEST(UnderactTest, HoverCommandIsFinite) {
    arc::Underact mpc;
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.3, 0.5, 0.0);

    const arc::UamKinematics kinematics;
    const arc::EeState ee = kinematics.forwardKinematics(state, false);
    const arc::MpcReference reference = hoverReference(state, ee);

    arc::UamCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, state.position, command));
    EXPECT_EQ(mpc.lastStatus(), 0);
    EXPECT_EQ(command.backend, arc::MpcBackendKind::Underact);
    EXPECT_TRUE(std::isfinite(command.thrust));
    EXPECT_TRUE(command.torque.allFinite());
    EXPECT_TRUE(command.joint.allFinite());
    EXPECT_NEAR(command.thrust, hoverThrust(), 2.0);
    EXPECT_LT(command.torque.norm(), 1.0);
    EXPECT_NEAR(command.orientation.norm(), 1.0, 1e-6);
    EXPECT_GT(mpc.solveTimeMs(), 0.0);
}

TEST(UnderactTest, TiltCommandRespectsLimits) {
    arc::Underact mpc;
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.3, 0.5, 0.0);

    const arc::UamKinematics kinematics;
    const arc::EeState ee = kinematics.forwardKinematics(state, false);
    arc::MpcReference reference = hoverReference(state, ee);
    reference.eePosition.x() += 0.1;

    arc::UamCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, state.position, command));
    EXPECT_GT(command.thrust, 0.0);
    EXPECT_LE(command.thrust, 92.0 + 1e-6);
    EXPECT_LE(std::abs(command.torque.x()), 10.0 + 1e-6);
    EXPECT_LE(std::abs(command.torque.y()), 10.0 + 1e-6);
    EXPECT_LE(std::abs(command.torque.z()), 10.0 + 1e-6);
    EXPECT_GT(command.torque.y(), 0.0);
}

TEST(UnderactTest, RepeatedSolveReusesTrajectory) {
    arc::Underact mpc;
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.3, 0.5, 0.0);

    const arc::UamKinematics kinematics;
    const arc::EeState ee = kinematics.forwardKinematics(state, false);
    const arc::MpcReference reference = hoverReference(state, ee);

    for (int iteration = 0; iteration < 120; ++ iteration) {
        arc::UamCommand command;
        ASSERT_TRUE(mpc.solve(state, reference, state.position, command));
        EXPECT_LT(mpc.solveTimeMs(), 50.0);
    }
}

TEST(UnderactTest, TimeStepsMatchGenerator) {
    arc::Underact mpc;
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
    arc::Underact mpc;
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.3, 0.5, 0.0);

    const arc::UamKinematics kinematics;
    const arc::EeState ee = kinematics.forwardKinematics(state, false);
    const arc::MpcReference reference = hoverReference(state, ee);
    EXPECT_TRUE(mpc.needsWarmUp());

    arc::UamCommand warmCommand;
    ASSERT_TRUE(mpc.warmUp(state, reference, state.position, warmCommand));
    EXPECT_TRUE(mpc.hasTrajectory());
    EXPECT_FALSE(mpc.needsWarmUp());

    arc::MpcReference target = reference;
    target.eePosition.x() += 0.1;
    arc::UamCommand command;
    ASSERT_TRUE(mpc.solve(state, target, state.position, command));
}

TEST(UnderactTest, StaleTrajectoryFallsBackToCold) {
    arc::Underact mpc;
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.3, 0.5, 0.0);

    const arc::UamKinematics kinematics;
    const arc::EeState ee = kinematics.forwardKinematics(state, false);
    const arc::MpcReference reference = hoverReference(state, ee);

    arc::UamCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, state.position, command));
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    ASSERT_TRUE(mpc.solve(state, reference, state.position, command));
}

TEST(UnderactTest, ResetClearsSolver) {
    arc::Underact mpc;
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }
    mpc.reset();
    EXPECT_TRUE(mpc.initialized());
    EXPECT_EQ(mpc.lastStatus(), 0);
    EXPECT_EQ(mpc.kind(), arc::MpcBackendKind::Underact);
}

} // namespace
