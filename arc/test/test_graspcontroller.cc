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
    target.pose = arc::misc::poseFromXyzQuaternion(
        ee.position + ee.orientation * kinematics.params().toolOffset,
        ee.orientation);

    arc::GraspControllerConfig config;
    config.grasp.defaultJoint = state.jointPosition;

    arc::GraspController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }
    controller.setTarget(target, 0.0);

    arc::UamCommand command;
    for (int i = 0; i < 20; ++ i) {
        controller.update(
            state, 0.01 + 0.02 * i, 0.02, 1.0, false,
            arc::Vec3d::Zero(), arc::GraspState::IDLE, command);
    }
    ASSERT_TRUE(controller.update(
        state, 0.41, 0.02, 1.0, false,
        arc::Vec3d::Zero(), arc::GraspState::IDLE, command));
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
    EXPECT_FALSE(controller.update(state, 0.0, 0.02, 1.0, false, arc::Vec3d::Zero(),
        arc::GraspState::IDLE, command));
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
        state, 0.0, 0.02, 1.0, false, arc::Vec3d::Zero(),
        arc::GraspState::IDLE, command));
    EXPECT_NEAR(command.force.z(), 4.3 * 9.81, 1e-6);

    state.position.z() = 0.9;
    state.velocity.z() = -0.2;
    EXPECT_FALSE(controller.update(
        state, 0.01, 0.02, 1.0, false, arc::Vec3d::Zero(),
        arc::GraspState::IDLE, command));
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
        state, 0.0, 0.02, 1.0, false, arc::Vec3d::Zero(),
        arc::GraspState::IDLE, command));
    EXPECT_TRUE(command.force.allFinite());
    EXPECT_NEAR(command.force.x(), 0.0, 1e-6);
    EXPECT_NEAR(command.force.y(), 0.0, 1e-6);
    EXPECT_NEAR(command.force.z(), 4.3 * 9.81, 1e-6);
}

TEST(GraspControllerTest, FarTargetFirstUpdateDoesNotJump) {
    arc::GraspControllerConfig config;
    arc::GraspController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.4, 0.8, -0.4);

    arc::GraspTarget target;
    target.valid = true;
    target.stamp = 0.0;
    target.age = 0.0;
    target.pose = arc::misc::poseFromXyzRpy(
        arc::Vec3d(2.0, 0.0, 1.0), 0.0, 0.0, 0.0);
    controller.setTarget(target, 0.0);

    arc::UamCommand command;
    for (int i = 0; i < 5; ++ i) {
        ASSERT_TRUE(controller.update(
            state, 0.01 + 0.01 * i, 0.01, 1.0, false,
            arc::Vec3d::Zero(), arc::GraspState::IDLE, command));
        EXPECT_TRUE(command.force.allFinite());
        EXPECT_TRUE(command.joint.allFinite());
    }
}

TEST(GraspControllerTest, AlignKeepsStationFollowing) {
    arc::GraspControllerConfig config;
    arc::GraspController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.4, 0.8, -0.4);

    arc::GraspTarget target;
    target.valid = true;
    target.stamp = 0.0;
    target.age = 0.0;
    target.pose = arc::misc::poseFromXyzRpy(
        arc::Vec3d(0.7, 0.0, 0.743), 0.0, 0.0, 0.0);
    controller.setTarget(target, 0.0);

    arc::UamCommand command;
    ASSERT_TRUE(controller.update(
        state, 0.0, 0.01, 1.0, false, arc::Vec3d::Zero(),
        arc::GraspState::ALIGN, command));
    const arc::Vec3d first = controller.referenceBuilder().station();
    ASSERT_TRUE(controller.update(
        state, 0.01, 0.01, 1.0, false, arc::Vec3d::Zero(),
        arc::GraspState::ALIGN, command));
    const arc::Vec3d second = controller.referenceBuilder().station();
    EXPECT_GT((second - first).norm(), 0.0);
}

TEST(GraspControllerTest, CloseFollowsLowSpeedTarget) {
    arc::GraspControllerConfig config;
    arc::GraspController controller(config);
    if (!controller.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d(0.0, -0.4, 0.8, -0.4);

    arc::GraspTarget target;
    target.valid = true;
    target.stamp = 0.0;
    target.age = 0.0;
    target.pose = arc::misc::poseFromXyzRpy(
        arc::Vec3d(0.7, 0.0, 0.743), 0.0, 0.0, 0.0);
    controller.setTarget(target, 0.0);

    arc::UamCommand command;
    double now = 0.0;
    for (int i = 0; i < 120; ++ i) {
        now += 0.1;
        controller.update(
            state, now, 0.1, 1.0, true, arc::Vec3d::Zero(),
            arc::GraspState::IDLE, command);
    }
    const arc::Vec3d first = controller.referenceBuilder().station();

    const double dt = 0.01;
    const double speed = 0.05;
    for (int i = 0; i < 50; ++ i) {
        now += dt;
        target.pose.translation().x() += speed * dt;
        target.stamp = now;
        target.age = 0.0;
        controller.setTarget(target, now);
        ASSERT_TRUE(controller.update(
            state, now, dt, 1.0, false, arc::Vec3d::Zero(),
            arc::GraspState::CLOSE, command));
    }
    const arc::Vec3d second = controller.referenceBuilder().station();
    EXPECT_NEAR(second.x() - first.x(), 50.0 * speed * dt, 5e-3);
}

TEST(GraspControllerTest, BaseTargetMatchesWorldTarget) {
    arc::UamState state;
    state.position = arc::Vec3d(1.0, 2.0, 1.5);
    state.orientation = Eigen::Quaterniond(
        Eigen::AngleAxisd(0.7, arc::Vec3d::UnitZ()));
    state.jointPosition = arc::Vec4d(0.0, -0.4, 0.8, -0.4);

    arc::GraspControllerConfig config;
    config.grasp.defaultJoint = state.jointPosition;
    config.graspOffset = Eigen::Isometry3d::Identity();
    config.preGraspOffset = 0.0;
    config.alignPositionTolerance = 1e-3;
    config.alignVerticalTolerance = 1e-3;
    config.alignRotationTolerance = 1e-3;
    config.lockTargetYaw = false;
    arc::GraspController controller(config);

    const arc::EeState tipWorld = controller.kinematics().forwardKinematics(state, true);
    const Eigen::Matrix3d rotation = state.orientation.toRotationMatrix();
    const arc::Vec3d tipBase = rotation.transpose() * (tipWorld.position - state.position);
    const Eigen::Quaterniond tipBaseQ(
        rotation.transpose() * tipWorld.orientation.toRotationMatrix());

    arc::GraspTarget baseTarget;
    baseTarget.valid = true;
    baseTarget.stamp = 0.0;
    baseTarget.age = 0.0;
    baseTarget.pose = arc::misc::poseFromXyzQuaternion(tipBase, tipBaseQ);

    controller.setTargetBase(baseTarget);
    EXPECT_TRUE(controller.converged(state, baseTarget, false)) << "base target";

    arc::GraspTarget worldTarget = baseTarget;
    worldTarget.pose.translation() = tipWorld.position;
    worldTarget.pose.linear() = tipWorld.orientation.toRotationMatrix();

    controller.setTarget(worldTarget, 0.0);
    EXPECT_TRUE(controller.converged(state, worldTarget, false)) << "world target";
}

} // namespace
