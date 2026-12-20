#include <base/iarc.h>
#include <gtest/gtest.h>

#include <manipulation/control/goal.h>

#include "test_urdf.h"

namespace {

arc::Vec4d makeHomeJoint() {
    return arc::Vec4d(0.0, 1.4, 1.3, 1.4);
}

arc::TaskTarget makeTarget(
    const arc::Vec3d& position,
    double yaw
) {
    arc::TaskTarget target;
    target.pose = arc::misc::poseFromXyzRpy(position, 0.0, 0.0, yaw);
    target.valid = true;
    return target;
}

arc::GoalSpec makeGraspSpec(bool lockTargetYaw=false) {
    arc::GoalSpec spec;
    spec.targetOffset = arc::misc::poseFromXyzRpy(
        arc::Vec3d::Zero(), 0.0, 0.0, 0.5 * arc::__pi__);
    spec.approachOffset = 0.12;
    spec.lockTargetYaw = lockTargetYaw;
    return spec;
}

arc::TaskCommand makeTask(
    const arc::GoalSpec& spec,
    bool approach=false,
    const arc::Vec3d& eeOffset=arc::Vec3d::Zero()
) {
    arc::TaskCommand task;
    task.goal = spec;
    task.approach = approach;
    task.eeOffset = eeOffset;
    return task;
}

TEST(GoalBuilderTest, ToolPoseMatchesTargetAfterTargetOffset) {
    arc::GoalBuilder builder(arc::RobotModel(arc_test::urdfPath()), makeHomeJoint(), 0.3);
    const arc::GoalSpec spec = makeGraspSpec();
    const arc::TaskTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.0);
    const Eigen::Isometry3d desired = builder.desiredToolPose(
        target, makeTask(spec), 0.0);
    const Eigen::Isometry3d expected = target.pose * spec.targetOffset;

    EXPECT_TRUE(desired.translation().isApprox(expected.translation(), 1e-9));
    EXPECT_TRUE(desired.linear().isApprox(expected.linear(), 1e-9));
}

TEST(GoalBuilderTest, LockedYawUsesNominalBaseHeading) {
    const arc::TaskTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.3);
    arc::GoalBuilder builder(arc::RobotModel(arc_test::urdfPath()), makeHomeJoint(), 0.3);
    const arc::GoalSpec spec = makeGraspSpec(true);
    const double nominalYaw = 1.0;
    const Eigen::Isometry3d tool = builder.desiredToolPose(
        target, makeTask(spec), nominalYaw);
    const double toolYaw = arc::misc::rpyFromQuaternion(
        Eigen::Quaterniond(tool.linear()))[2];
    EXPECT_NEAR(arc::misc::wrapAngle(toolYaw - nominalYaw),
        builder.toolYawInBase(), 1e-9);
}

TEST(GoalBuilderTest, UnlockedYawFollowsTarget) {
    const arc::TaskTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.3);
    arc::GoalBuilder builder(arc::RobotModel(arc_test::urdfPath()), makeHomeJoint(), 0.3);
    const arc::GoalSpec spec = makeGraspSpec(false);
    const Eigen::Isometry3d tool = builder.desiredToolPose(
        target, makeTask(spec), 0.0);
    const double toolYaw = arc::misc::rpyFromQuaternion(
        Eigen::Quaterniond(tool.linear()))[2];
    EXPECT_NEAR(arc::misc::wrapAngle(toolYaw - (0.3 + 0.5 * arc::__pi__)),
        0.0, 1e-9);
}

TEST(GoalBuilderTest, PreGraspOffsetsAlongTargetZ) {
    const arc::TaskTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.0);
    arc::GoalBuilder builder(arc::RobotModel(arc_test::urdfPath()), makeHomeJoint(), 0.3);
    const arc::GoalSpec spec = makeGraspSpec();
    const Eigen::Isometry3d graspPose = builder.desiredToolPose(
        target, makeTask(spec, false), 0.0);
    const Eigen::Isometry3d preGraspPose = builder.desiredToolPose(
        target, makeTask(spec, true), 0.0);
    EXPECT_TRUE((preGraspPose.translation() - graspPose.translation())
        .isApprox(target.pose.linear().col(2) * 0.12, 1e-9));
}

TEST(GoalBuilderTest, BuildGoalCopiesToolPoseAndVelocity) {
    arc::GoalBuilder builder(arc::RobotModel(arc_test::urdfPath()), makeHomeJoint(), 0.3);
    const arc::GoalSpec spec = makeGraspSpec(false);
    arc::TaskTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.3);
    target.linearVelocity = arc::Vec3d(0.1, -0.2, 0.0);

    const arc::Vec3d eeOffset(0.01, 0.0, 0.02);
    const arc::TaskCommand task = makeTask(spec, false, eeOffset);
    arc::TaskGoal goal;
    ASSERT_TRUE(builder.buildGoal(target, task, 0.5, goal));
    EXPECT_TRUE(goal.toolPose.translation().isApprox(
        builder.desiredToolPose(target, task, 0.5).translation(), 1e-12));
    EXPECT_TRUE(goal.toolVelocity.isApprox(target.linearVelocity, 1e-12));
}

TEST(GoalBuilderTest, DesiredBasePoseUsesHomeGeometry) {
    arc::GoalBuilder builder(arc::RobotModel(arc_test::urdfPath()), makeHomeJoint(), 0.3);
    const arc::GoalSpec spec = makeGraspSpec(false);
    const arc::TaskTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.3);
    arc::TaskGoal goal;
    ASSERT_TRUE(builder.buildGoal(
        target, makeTask(spec), 0.0, goal));

    const arc::Vec3d reconstructed = goal.basePose.translation()
        + goal.basePose.linear() * builder.toolOffsetInBase();
    EXPECT_TRUE(reconstructed.isApprox(
        goal.toolPose.translation(), 1e-9));

    const double baseYaw = arc::misc::rpyFromQuaternion(
        Eigen::Quaterniond(goal.basePose.linear()))[2];
    const double toolYaw = arc::misc::rpyFromQuaternion(
        Eigen::Quaterniond(goal.toolPose.linear()))[2];
    EXPECT_NEAR(arc::misc::wrapAngle(toolYaw - baseYaw),
        arc::misc::wrapAngle(builder.toolYawInBase()), 1e-9);
}

TEST(GoalBuilderTest, ToolGoalUsesTargetPoseDirectly) {
    arc::GoalBuilder builder(arc::RobotModel(arc_test::urdfPath()), makeHomeJoint(), 0.3);
    arc::GoalSpec spec;
    const arc::TaskTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.3);
    const arc::Vec3d offset(0.01, 0.0, 0.0);
    arc::TaskGoal goal;
    ASSERT_TRUE(builder.buildGoal(target, makeTask(spec, false, offset), 0.0, goal));
    EXPECT_TRUE(goal.toolPose.translation().isApprox(
        target.pose.translation() + offset, 1e-9));
    EXPECT_TRUE(goal.toolPose.linear().isApprox(target.pose.linear(), 1e-9));
    const arc::Vec3d reconstructed = goal.basePose.translation()
        + goal.basePose.linear() * builder.toolOffsetInBase();
    EXPECT_TRUE(reconstructed.isApprox(goal.toolPose.translation(), 1e-9));
}

TEST(GoalBuilderTest, BaseYawFollowsDesiredToolPoseYaw) {
    arc::GoalBuilder builder(arc::RobotModel(arc_test::urdfPath()), arc::Vec4d::Zero(), 0.3);
    arc::GoalSpec spec;

    arc::TaskTarget readyTarget;
    readyTarget.valid = true;
    readyTarget.pose = arc::misc::poseFromXyzRpy(
        arc::Vec3d(1.62, 0.0, 1.0), 0.0, 0.0, 0.0);
    readyTarget.pose.linear() = Eigen::Quaterniond(0.5, -0.5, -0.5, 0.5)
        .normalized().toRotationMatrix();
    arc::TaskTarget rolledTarget = readyTarget;
    rolledTarget.pose.linear() = Eigen::Quaterniond(
        0.7071067811865476, 0.0, -0.7071067811865476, 0.0)
        .normalized().toRotationMatrix();

    arc::TaskGoal readyGoal;
    arc::TaskGoal rolledGoal;
    ASSERT_TRUE(builder.buildGoal(
        readyTarget, makeTask(spec), 0.0, readyGoal));
    ASSERT_TRUE(builder.buildGoal(
        rolledTarget, makeTask(spec), 0.0, rolledGoal));
    const auto baseYaw = [&builder](const arc::TaskGoal& goal) {
        const double toolYaw = arc::misc::rpyFromQuaternion(
            Eigen::Quaterniond(goal.toolPose.linear()))[2];
        return arc::misc::wrapAngle(toolYaw - builder.toolYawInBase());
    };
    const double readyYaw = arc::misc::rpyFromQuaternion(
        Eigen::Quaterniond(readyGoal.basePose.linear()))[2];
    const double rolledYaw = arc::misc::rpyFromQuaternion(
        Eigen::Quaterniond(rolledGoal.basePose.linear()))[2];
    EXPECT_NEAR(arc::misc::wrapAngle(readyYaw - baseYaw(readyGoal)), 0.0, 1e-9);
    EXPECT_NEAR(arc::misc::wrapAngle(rolledYaw - baseYaw(rolledGoal)), 0.0, 1e-9);
    EXPECT_NEAR(arc::misc::wrapAngle(readyYaw), 0.0, 1e-9);
    EXPECT_NEAR(arc::misc::wrapAngle(rolledYaw - 0.5 * arc::__pi__), 0.0, 1e-9);
}

TEST(GoalBuilderTest, LockedYawSuppressesTargetYawRate) {
    arc::GoalBuilder builder(arc::RobotModel(arc_test::urdfPath()), makeHomeJoint(), 0.3);
    arc::TaskTarget target = makeTarget(arc::Vec3d(0.7, -0.0111, 0.743), 0.3);
    target.angularVelocity = arc::Vec3d(0.0, 0.0, 1.2);
    arc::TaskGoal locked;
    ASSERT_TRUE(builder.buildGoal(
        target, makeTask(makeGraspSpec(true)), 0.5, locked));
    EXPECT_TRUE(locked.toolAngularVelocity.isZero(1e-6));
    EXPECT_NEAR(locked.baseYawRate, 0.0, 1e-12);

    arc::TaskGoal unlocked;
    ASSERT_TRUE(builder.buildGoal(
        target, makeTask(makeGraspSpec(false)), 0.5, unlocked));
    EXPECT_TRUE(unlocked.toolAngularVelocity.isApprox(target.angularVelocity, 1e-12));
    EXPECT_NEAR(unlocked.baseYawRate, 1.2, 1e-12);
}

TEST(GoalBuilderTest, LockedYawPreservesRollAndPitchRate) {
    arc::GoalBuilder builder(arc::RobotModel(arc_test::urdfPath()), makeHomeJoint(), 0.3);
    arc::TaskTarget target = makeTarget(arc::Vec3d(0.7, -0.0111, 0.743), 0.3);
    target.angularVelocity = arc::Vec3d(0.4, 0.0, 0.0);
    arc::TaskGoal goal;
    ASSERT_TRUE(builder.buildGoal(
        target, makeTask(makeGraspSpec(true)), 0.5, goal));
    EXPECT_GT(goal.toolAngularVelocity.norm(), 0.1);
    EXPECT_TRUE(goal.toolAngularVelocity.allFinite());
}

TEST(GoalBuilderTest, RejectsNonFiniteTarget) {
    const arc::GoalBuilder builder(arc::RobotModel(arc_test::urdfPath()), makeHomeJoint(), 0.3);
    arc::TaskTarget target = makeTarget(arc::Vec3d(0.7, -0.0111, 0.743), 0.0);
    target.pose.translation().x() = std::numeric_limits<double>::quiet_NaN();
    arc::TaskGoal goal;
    EXPECT_FALSE(builder.buildGoal(target, makeTask(makeGraspSpec()), 0.0, goal));
}

TEST(GoalBuilderTest, RejectsBaseBelowMinimum) {
    const arc::GoalBuilder builder(arc::RobotModel(arc_test::urdfPath()), makeHomeJoint(), 10.0);
    const arc::TaskTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.0);
    arc::TaskGoal goal;
    EXPECT_FALSE(builder.buildGoal(
        target, makeTask(makeGraspSpec()), 0.0, goal));
}

} // namespace