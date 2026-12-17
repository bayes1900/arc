#include <gtest/gtest.h>

#include <manipulation/kinematics/kinematics.h>
#include <manipulation/mpc/fullyact.h>

namespace {

TEST(FullyActTest, HoverCommandIsFinite) {
    arc::FullyActOptions options;
    arc::FullyAct mpc(options);
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d::Zero();
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d::Zero();

    const arc::UamKinematics kinematics;
    const arc::EeState ee = kinematics.forwardKinematics(state, false);

    arc::MpcReference reference;
    reference.eePosition = ee.position;
    reference.eeOrientation = ee.orientation;
    reference.joint = state.jointPosition;
    reference.basePosition = state.position;

    arc::UamCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, command));
    EXPECT_EQ(mpc.lastStatus(), 0);
    EXPECT_TRUE(command.force.allFinite());
    EXPECT_TRUE(command.torque.allFinite());
    EXPECT_TRUE(command.joint.allFinite());
    EXPECT_NEAR(command.force.x(), 0.0, 2.0);
    EXPECT_NEAR(command.force.y(), 0.0, 2.0);
    EXPECT_NEAR(command.force.z(), 4.3 * 9.81, 3.0);
    EXPECT_GT(mpc.solveTimeMs(), 0.0);
}

TEST(FullyActTest, SequenceSolveUsesNodeGrid) {
    arc::FullyActOptions options;
    arc::FullyAct mpc(options);
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d::Zero();
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d::Zero();

    const arc::UamKinematics kinematics;
    const arc::EeState ee = kinematics.forwardKinematics(state, false);
    arc::MpcReference reference;
    reference.eePosition = ee.position;
    reference.eeOrientation = ee.orientation;
    reference.joint = state.jointPosition;
    reference.basePosition = state.position;

    const auto& times = mpc.nodeTimes();
    ASSERT_EQ(times.size(), static_cast<size_t>(arc::kMpcHorizon + 1));
    EXPECT_DOUBLE_EQ(times[0], 0.0);
    EXPECT_NEAR(times[arc::kMpcHorizon], 0.64, 1e-9);
    for (int stage = 0; stage < arc::kMpcHorizon; ++ stage) {
        EXPECT_GT(times[stage + 1] - times[stage], 0.0);
    }

    arc::MpcReferenceSequence sequence;
    sequence.fill(reference);
    sequence[arc::kMpcHorizon].baseVelocity = arc::Vec3d(0.1, 0.0, 0.0);
    arc::UamCommand command;
    ASSERT_TRUE(mpc.solve(state, sequence, command));
    EXPECT_TRUE(command.force.allFinite());
    EXPECT_TRUE(command.joint.allFinite());
}

TEST(FullyActTest, DisturbanceEstimateReducesThrustDemand) {
    arc::FullyActOptions options;
    arc::FullyAct mpc(options);
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d::Zero();
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d::Zero();

    const arc::UamKinematics kinematics;
    const arc::EeState ee = kinematics.forwardKinematics(state, false);
    arc::MpcReference reference;
    reference.eePosition = ee.position;
    reference.eeOrientation = ee.orientation;
    reference.joint = state.jointPosition;
    reference.basePosition = state.position;

    arc::WrenchEstimate estimate;
    estimate.valid = true;
    estimate.forceWorld = arc::Vec3d(0.0, 0.0, -0.5 * options.mass * options.gravity);
    mpc.setDisturbanceEstimate(estimate);

    arc::UamCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, command));
    EXPECT_NEAR(command.force.z(), 1.5 * options.mass * options.gravity, 3.0);
}

TEST(FullyActTest, ArmReactionTorqueChangesCommandTorque) {
    arc::FullyAct mpc;
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d::Zero();
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d::Zero();

    const arc::UamKinematics kinematics;
    const arc::EeState ee = kinematics.forwardKinematics(state, false);
    arc::MpcReference reference;
    reference.eePosition = ee.position;
    reference.eeOrientation = ee.orientation;
    reference.joint = state.jointPosition;
    reference.basePosition = state.position;

    arc::UamCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, command));
    const double nominalTorque = command.torque.x();

    mpc.setArmReactionTorque(arc::Vec3d(0.5, 0.0, 0.0));
    ASSERT_TRUE(mpc.solve(state, reference, command));
    EXPECT_LT(command.torque.x(), nominalTorque - 0.05);
}

TEST(FullyActTest, ResetClearsSolver) {
    arc::FullyAct mpc;
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }
    mpc.reset();
    EXPECT_TRUE(mpc.initialized());
    EXPECT_EQ(mpc.lastStatus(), 0);
}

} // namespace
