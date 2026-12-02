#include <gtest/gtest.h>

#include <grasp/mpc/eemodel.h>
#include <grasp/mpc/fullyact.h>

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
    reference.gripper = 0.0;

    arc::UamCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, state.position, command));
    EXPECT_EQ(mpc.lastStatus(), 0);
    EXPECT_TRUE(command.force.allFinite());
    EXPECT_TRUE(command.torque.allFinite());
    EXPECT_TRUE(command.joint.allFinite());
    EXPECT_NEAR(command.force.x(), 0.0, 2.0);
    EXPECT_NEAR(command.force.y(), 0.0, 2.0);
    EXPECT_NEAR(command.force.z(), 4.3 * 9.81, 3.0);
    EXPECT_GT(mpc.solveTimeMs(), 0.0);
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
