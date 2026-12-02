#include <gtest/gtest.h>

#include <limits>

#include <grasp/control/graspcontroller.h>

namespace {

TEST(GraspControllerTest, HoverWhenTargetIsAtEe) {
    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.4, 0.8, -0.4);

    arc::UamKinematics kinematics;
    const arc::EeState ee = kinematics.forwardKinematics(state, false);

    arc::GraspTarget target;
    target.stamp = 0.0;
    target.age = 0.0;
    target.valid = true;
    target.pose = arc::poseFromXyzQuaternion(
        ee.position + ee.orientation * kinematics.params().toolOffset,
        ee.orientation);

    arc::GraspControllerConfig config;
    config.grasp.defaultJoint = state.jointPosition;
    config.baseOffset = arc::Vec3d::Zero();
    arc::GraspController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }
    controller.setTarget(target, 0.0);

    arc::UamCommand command;
    for (int i = 0; i < 20; ++ i) {
        controller.update(state, 0.01 + 0.02 * i, 0.02, 1.0, false, arc::Vec3d::Zero(), command);
    }
    ASSERT_TRUE(controller.update(state, 0.41, 0.02, 1.0, false, arc::Vec3d::Zero(), command));
    EXPECT_TRUE(command.force.allFinite());
    EXPECT_NEAR(command.force.z(), 4.3 * 9.81, 3.0);
}

TEST(GraspControllerTest, HoverWithoutTarget) {
    arc::GraspControllerConfig config;
    arc::GraspController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    arc::UamCommand command;
    EXPECT_FALSE(controller.update(state, 0.0, 0.02, 1.0, false, arc::Vec3d::Zero(), command));
    EXPECT_TRUE(command.force.allFinite());
    EXPECT_NEAR(command.force.z(), 4.3 * 9.81, 1e-9);
}

TEST(GraspControllerTest, HoverCorrectsAltitudeError) {
    arc::GraspControllerConfig config;
    config.mass = 4.3;
    arc::GraspController controller(config);

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.4, 0.8, -0.4);

    arc::UamCommand command;
    EXPECT_FALSE(controller.update(
        state, 0.0, 0.02, 1.0, false, arc::Vec3d::Zero(), command));
    EXPECT_NEAR(command.force.z(), 4.3 * 9.81, 1e-6);

    state.position.z() = 0.9;
    state.velocity.z() = -0.2;
    EXPECT_FALSE(controller.update(
        state, 0.01, 0.02, 1.0, false, arc::Vec3d::Zero(), command));
    EXPECT_GT(command.force.z(), 4.3 * 9.81);
}

TEST(GraspControllerTest, InvalidStateFallsBackToFiniteHover) {
    arc::GraspControllerConfig config;
    arc::GraspController controller(config);

    arc::UamState state;
    state.position = arc::Vec3d(
        std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0);
    state.velocity.z() = -0.1;
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.4, 0.8, -0.4);

    arc::UamCommand command;
    EXPECT_FALSE(controller.update(
        state, 0.0, 0.02, 1.0, false, arc::Vec3d::Zero(), command));
    EXPECT_TRUE(command.force.allFinite());
    EXPECT_NEAR(command.force.x(), 0.0, 1e-6);
    EXPECT_NEAR(command.force.y(), 0.0, 1e-6);
    EXPECT_NEAR(command.force.z(), 4.3 * 9.81, 1e-6);
}

} // namespace
