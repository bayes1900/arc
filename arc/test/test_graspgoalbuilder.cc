#include <gtest/gtest.h>

#include <grasp/control/graspgoalbuilder.h>

#include <cmath>

namespace {

arc::GraspParams makeGrasp() {
    arc::GraspParams grasp;
    grasp.defaultJoint = arc::Vec4d(0.0, 1.4, 1.3, 1.4);
    return grasp;
}

arc::GraspTarget makeTarget(
    const arc::Vec3d& position,
    double yaw
) {
    arc::GraspTarget target;
    target.pose = arc::misc::poseFromXyzRpy(position, 0.0, 0.0, yaw);
    target.valid = true;
    return target;
}

arc::GraspGoalBuilder makeBuilder(bool lockTargetYaw = false) {
    arc::GraspGoalBuilderParams params;
    params.graspOffset = arc::misc::poseFromXyzRpy(
        arc::Vec3d::Zero(), 0.0, 0.0, 0.5 * arc::__pi__);
    params.preGraspOffset = 0.12;
    params.lockTargetYaw = lockTargetYaw;
    params.graspReadyJoint = makeGrasp().defaultJoint;
    return arc::GraspGoalBuilder(params, makeGrasp());
}

TEST(GraspGoalBuilderTest, ToolPointMatchesTargetAfterToolOffset) {
    arc::GraspGoalBuilder builder = makeBuilder();
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.0);
    const arc::GraspParams grasp = makeGrasp();
    const Eigen::Isometry3d desired = builder.desiredEePose(
        target, false, arc::Vec3d::Zero(), 0.0);
    const arc::Vec3d toolPoint = desired.translation()
        + desired.linear() * grasp.toolOffset;

    EXPECT_TRUE(toolPoint.isApprox(target.pose.translation(), 1e-9));
    EXPECT_NEAR(desired.translation().x(), 0.6679, 1e-4);
    EXPECT_NEAR(desired.translation().y(), -0.0221, 1e-4);
    EXPECT_NEAR(desired.translation().z(), 0.9285, 1e-4);
}

TEST(GraspGoalBuilderTest, LockedYawUsesNominalBaseHeading) {
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.3);
    arc::GraspGoalBuilder builder = makeBuilder(true);
    const double nominalYaw = 1.0;
    const Eigen::Isometry3d tool = builder.desiredToolPose(
        target, false, arc::Vec3d::Zero(), nominalYaw);
    const double toolYaw = arc::misc::rpyFromQuaternion(
        Eigen::Quaterniond(tool.linear()))[2];
    EXPECT_NEAR(arc::misc::wrapAngle(toolYaw - nominalYaw),
        builder.toolYawInBase(), 1e-9);
}

TEST(GraspGoalBuilderTest, UnlockedYawFollowsTarget) {
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.3);
    arc::GraspGoalBuilder builder = makeBuilder(false);
    const Eigen::Isometry3d tool = builder.desiredToolPose(
        target, false, arc::Vec3d::Zero(), 0.0);
    const double toolYaw = arc::misc::rpyFromQuaternion(
        Eigen::Quaterniond(tool.linear()))[2];
    EXPECT_NEAR(arc::misc::wrapAngle(toolYaw - (0.3 + 0.5 * arc::__pi__)),
        0.0, 1e-9);
}

TEST(GraspGoalBuilderTest, PreGraspOffsetsAlongTargetZ) {
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.0);
    arc::GraspGoalBuilder builder = makeBuilder();
    const Eigen::Isometry3d graspPose = builder.desiredToolPose(
        target, false, arc::Vec3d::Zero(), 0.0);
    const Eigen::Isometry3d preGraspPose = builder.desiredToolPose(
        target, true, arc::Vec3d::Zero(), 0.0);
    EXPECT_TRUE((preGraspPose.translation() - graspPose.translation())
        .isApprox(target.pose.linear().col(2) * 0.12, 1e-9));
}

TEST(GraspGoalBuilderTest, BuildGoalCopiesToolPoseAndVelocity) {
    arc::GraspGoalBuilder builder = makeBuilder(false);
    arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.3);
    target.linearVelocity = arc::Vec3d(0.1, -0.2, 0.0);

    const arc::Vec3d eeOffset(0.01, 0.0, 0.02);
    arc::GraspGoal goal;
    ASSERT_TRUE(builder.buildGoal(
        target, false, eeOffset, 0.5, goal));
    EXPECT_TRUE(goal.toolPose.translation().isApprox(
        builder.desiredToolPose(
            target, false, eeOffset, 0.5).translation(), 1e-12));
    EXPECT_TRUE(goal.toolVelocity.isApprox(target.linearVelocity, 1e-12));
}

TEST(GraspGoalBuilderTest, DesiredBasePoseUsesHomeGeometry) {
    arc::GraspGoalBuilder builder = makeBuilder(false);
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.3);
    arc::GraspGoal goal;
    ASSERT_TRUE(builder.buildGoal(
        target, false, arc::Vec3d::Zero(), 0.0, goal));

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

TEST(GraspGoalBuilderTest, ToolGoalUsesTargetPoseDirectly) {
    arc::GraspGoalBuilder builder = makeBuilder();
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.3);
    const arc::Vec3d offset(0.01, 0.0, 0.0);
    arc::GraspGoal goal;
    ASSERT_TRUE(builder.buildToolGoal(target, offset, 0.0, goal));
    EXPECT_TRUE(goal.toolPose.translation().isApprox(
        target.pose.translation() + offset, 1e-9));
    EXPECT_TRUE(goal.toolPose.linear().isApprox(target.pose.linear(), 1e-9));
    const arc::Vec3d reconstructed = goal.basePose.translation()
        + goal.basePose.linear() * builder.toolOffsetInBase();
    EXPECT_TRUE(reconstructed.isApprox(goal.toolPose.translation(), 1e-9));
}

TEST(GraspGoalBuilderTest, ToolGoalYawIgnoresRollAboutApproachAxis) {
    arc::GraspParams grasp = makeGrasp();
    grasp.defaultJoint = arc::Vec4d::Zero();
    arc::GraspGoalBuilderParams params;
    params.graspReadyJoint = grasp.defaultJoint;
    arc::GraspGoalBuilder builder(params, grasp);

    arc::GraspTarget readyTarget;
    readyTarget.valid = true;
    readyTarget.pose = arc::misc::poseFromXyzRpy(
        arc::Vec3d(1.62, 0.0, 1.0), 0.0, 0.0, 0.0);
    readyTarget.pose.linear() = Eigen::Quaterniond(0.5, -0.5, -0.5, 0.5)
        .normalized().toRotationMatrix();
    arc::GraspTarget rolledTarget = readyTarget;
    rolledTarget.pose.linear() = Eigen::Quaterniond(
        0.7071067811865476, 0.0, -0.7071067811865476, 0.0)
        .normalized().toRotationMatrix();

    arc::GraspGoal readyGoal;
    arc::GraspGoal rolledGoal;
    ASSERT_TRUE(builder.buildToolGoal(
        readyTarget, arc::Vec3d::Zero(), 0.0, readyGoal));
    ASSERT_TRUE(builder.buildToolGoal(
        rolledTarget, arc::Vec3d::Zero(), 0.0, rolledGoal));
    const double readyYaw = arc::misc::rpyFromQuaternion(
        Eigen::Quaterniond(readyGoal.basePose.linear()))[2];
    const double rolledYaw = arc::misc::rpyFromQuaternion(
        Eigen::Quaterniond(rolledGoal.basePose.linear()))[2];
    EXPECT_NEAR(arc::misc::wrapAngle(readyYaw), 0.0, 1e-9);
    EXPECT_NEAR(arc::misc::wrapAngle(rolledYaw), 0.0, 1e-9);
    EXPECT_TRUE(readyGoal.basePose.translation().isApprox(
        rolledGoal.basePose.translation(), 1e-9));
}

TEST(GraspGoalBuilderTest, RejectsBaseBelowMinimum) {
    arc::GraspGoalBuilderParams params;
    params.minBaseHeight = 10.0;
    params.graspReadyJoint = makeGrasp().defaultJoint;
    const arc::GraspGoalBuilder builder(params, makeGrasp());
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.0);
    arc::GraspGoal goal;
    EXPECT_FALSE(builder.buildGoal(
        target, false, arc::Vec3d::Zero(), 0.0, goal));
}

} // namespace