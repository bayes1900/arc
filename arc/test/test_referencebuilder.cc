#include <gtest/gtest.h>

#include <grasp/control/referencebuilder.h>

#include <cmath>

namespace {

arc::GraspTarget makeTarget(const arc::Vec3d& position, double yaw) {
    arc::GraspTarget target;
    target.pose = arc::misc::poseFromXyzRpy(position, 0.0, 0.0, yaw);
    target.valid = true;
    return target;
}

arc::ReferenceBuilder makeBuilder(bool lockTargetYaw = false) {
    arc::ReferenceBuilderParams params;
    params.graspOffset = arc::misc::poseFromXyzRpy(
        arc::Vec3d::Zero(), 0.0, 0.0, 0.5 * arc::__pi__);
    params.preGraspOffset = 0.12;
    params.lockTargetYaw = lockTargetYaw;
    params.stationSlew = 0.2;
    arc::GraspParams grasp;
    grasp.defaultJoint = arc::Vec4d(0.0, 1.4, 1.3, 1.4);
    return arc::ReferenceBuilder(params, grasp);
}

void settleStation(arc::ReferenceBuilder& builder, const arc::GraspTarget& target, bool preGrasp = false) {
    for (int step = 0; step < 2000; ++ step) {
        ASSERT_TRUE(builder.updateStation(
            target, preGrasp, 0.0, arc::Vec3d::Zero(), 0.1));
    }
}

TEST(ReferenceBuilderTest, StationDoesNotDependOnPhase) {
    arc::ReferenceBuilder builder = makeBuilder();
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.0);
    settleStation(builder, target);
    const arc::Vec3d station = builder.station();

    for (int step = 0; step < 20; ++ step) {
        builder.build(target, false, arc::Vec3d::Zero(), 0.1);
        builder.build(target, true, arc::Vec3d::Zero(), 0.1);
        builder.build(target, false, arc::Vec3d(0.0, 0.0, 0.1), 0.1);
        EXPECT_TRUE(builder.station().isApprox(station, 1e-12));
    }
}

TEST(ReferenceBuilderTest, StationRaisesByPreGraspOffset) {
    arc::ReferenceBuilder builder = makeBuilder();
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.0);
    settleStation(builder, target, false);
    const arc::Vec3d graspStation = builder.station();

    settleStation(builder, target, true);
    const arc::Vec3d approachStation = builder.station();
    EXPECT_NEAR(approachStation.z() - graspStation.z(), 0.12, 1e-9);
    EXPECT_NEAR(approachStation.x(), graspStation.x(), 1e-9);
    EXPECT_NEAR(approachStation.y(), graspStation.y(), 1e-9);
}

TEST(ReferenceBuilderTest, StationRaisesByLiftOffset) {
    arc::ReferenceBuilder builder = makeBuilder();
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.0);
    settleStation(builder, target);
    const arc::Vec3d graspStation = builder.station();

    const arc::Vec3d liftOffset(0.0, 0.0, 0.10);
    for (int step = 0; step < 2000; ++ step) {
        ASSERT_TRUE(builder.updateStation(
            target, false, 0.0, arc::Vec3d::Zero(), 0.1, liftOffset));
    }
    const arc::Vec3d liftStation = builder.station();
    EXPECT_NEAR(liftStation.z() - graspStation.z(), 0.10, 1e-9);
    EXPECT_NEAR(liftStation.x(), graspStation.x(), 1e-9);
    EXPECT_NEAR(liftStation.y(), graspStation.y(), 1e-9);
}

TEST(ReferenceBuilderTest, StationIsATaskTrajectoryNotBaseFeedback) {
    arc::ReferenceBuilder builder = makeBuilder();
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.0);

    ASSERT_TRUE(builder.updateStation(
        target, false, 0.0, arc::Vec3d::Zero(), 0.1));
    const arc::Vec3d first = builder.station();
    EXPECT_LE(first.norm(), 0.2 * 0.1 + 1e-12);
    EXPECT_GT(first.norm(), 0.0);

    const arc::Vec3d baseMeasurement(10.0, -5.0, 2.0);
    ASSERT_TRUE(builder.updateStation(target, false, 0.0, baseMeasurement, 0.1));
    const arc::Vec3d second = builder.station();
    EXPECT_GT((second - first).norm(), 0.0);
    EXPECT_LT(second.norm(), baseMeasurement.norm());

    settleStation(builder, target);
    const arc::Vec3d settled = builder.station();
    ASSERT_TRUE(builder.updateStation(target, false, 0.0, baseMeasurement, 0.1));
    EXPECT_TRUE(builder.station().isApprox(settled, 1e-12));
}

TEST(ReferenceBuilderTest, StationFollowsMovingTargetWithSlew) {
    arc::ReferenceBuilder builder = makeBuilder();
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.0);
    settleStation(builder, target);
    const arc::Vec3d before = builder.station();

    arc::GraspTarget moved = target;
    moved.pose.translation() += arc::Vec3d(0.3, 0.0, 0.0);
    ASSERT_TRUE(builder.updateStation(moved, false, 0.0, arc::Vec3d::Zero(), 0.1));
    const double step = (builder.station() - before).norm();
    EXPECT_LE(step, 0.2 * 0.1 + 1e-12);
    EXPECT_GT(step, 0.0);

    settleStation(builder, moved);
    EXPECT_GT(builder.station().x(), before.x() + 0.2);
}

TEST(ReferenceBuilderTest, ToolPointMatchesTargetAfterToolOffset) {
    arc::ReferenceBuilder builder = makeBuilder();
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.0);
    const arc::GraspParams grasp;
    const Eigen::Isometry3d desired = builder.desiredEePose(
        target, false, arc::Vec3d::Zero(), 0.0);
    const arc::Vec3d toolPoint = desired.translation()
        + desired.linear() * grasp.toolOffset;

    EXPECT_TRUE(toolPoint.isApprox(target.pose.translation(), 1e-9));
    EXPECT_NEAR(desired.translation().x(), 0.6679, 1e-4);
    EXPECT_NEAR(desired.translation().y(), -0.0221, 1e-4);
    EXPECT_NEAR(desired.translation().z(), 0.9285, 1e-4);
}

TEST(ReferenceBuilderTest, LockedYawKeepsBaseHeadingWithoutMovingToolPoint) {
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.3);
    const arc::GraspParams grasp;

    arc::ReferenceBuilder following = makeBuilder(false);
    const Eigen::Isometry3d followingPose = following.desiredEePose(
        target, false, arc::Vec3d::Zero(), 0.0);
    const arc::Vec3d followingTip = followingPose.translation()
        + followingPose.linear() * grasp.toolOffset;
    const double followingYaw = arc::misc::rpyFromQuaternion(
        Eigen::Quaterniond(followingPose.linear()))[2];
    EXPECT_NEAR(followingYaw, 0.3 + 0.5 * arc::__pi__, 1e-9);
    EXPECT_TRUE(followingTip.isApprox(target.pose.translation(), 1e-9));

    arc::ReferenceBuilder locked = makeBuilder(true);
    const Eigen::Isometry3d lockedPose = locked.desiredEePose(
        target, false, arc::Vec3d::Zero(), 0.0);
    const arc::Vec3d lockedTip = lockedPose.translation()
        + lockedPose.linear() * grasp.toolOffset;
    const double lockedYaw = arc::misc::rpyFromQuaternion(
        Eigen::Quaterniond(lockedPose.linear()))[2];
    EXPECT_NEAR(lockedYaw, 0.5 * arc::__pi__, 1e-9);
    EXPECT_TRUE(lockedTip.isApprox(target.pose.translation(), 1e-9));
}

TEST(ReferenceBuilderTest, FirstBuildStartsFromStation) {
    arc::ReferenceBuilder builder = makeBuilder();
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(2.0, 0.0, 1.0), 0.0);
    ASSERT_TRUE(builder.updateStation(
        target, false, 0.0, arc::Vec3d::Zero(), 0.1));

    arc::GraspParams grasp;
    grasp.defaultJoint = arc::Vec4d(0.0, 1.4, 1.3, 1.4);
    arc::UamKinematics kinematics(grasp);
    arc::UamState home;
    home.jointPosition = grasp.defaultJoint;
    const arc::Vec3d expected = builder.station()
        + arc::misc::rotationFromRpy(0.0, 0.0, builder.stationYaw())
        * kinematics.baseToEe(home).translation();

    const arc::MpcReference reference = builder.build(
        target, false, arc::Vec3d::Zero(), 0.1);
    EXPECT_TRUE(reference.eePosition.isApprox(expected, 1e-9));
    EXPECT_GT((reference.eePosition - target.pose.translation()).norm(), 1.0);
}

TEST(ReferenceBuilderTest, FirstBuildSlewsToFarTarget) {
    arc::ReferenceBuilder builder = makeBuilder();
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(2.0, 0.0, 1.0), 0.0);
    settleStation(builder, target);

    arc::MpcReference previous = builder.build(
        target, false, arc::Vec3d::Zero(), 0.1);
    for (int step = 0; step < 2000; ++ step) {
        const arc::MpcReference current = builder.build(
            target, false, arc::Vec3d::Zero(), 0.1);
        EXPECT_LE((current.eePosition - previous.eePosition).norm(),
            0.25 * 0.1 + 1e-9);
        previous = current;
    }
    const Eigen::Isometry3d desired = builder.desiredEePose(
        target, false, arc::Vec3d::Zero(), builder.stationYaw());
    EXPECT_LT((previous.eePosition - desired.translation()).norm(), 1e-6);
}

TEST(ReferenceBuilderTest, JointReferenceUsesConfiguredPosture) {
    arc::ReferenceBuilder builder = makeBuilder();
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.0);
    settleStation(builder, target);

    const arc::MpcReference reference = builder.build(
        target, false, arc::Vec3d::Zero(), 0.1);
    EXPECT_TRUE(reference.joint.isApprox(
        arc::Vec4d(0.0, 1.4, 1.3, 1.4), 1e-12));
}

TEST(ReferenceBuilderTest, ReferenceSlewsAcrossPhaseChange) {
    arc::ReferenceBuilder builder = makeBuilder();
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.0);
    settleStation(builder, target);

    const arc::MpcReference preGrasp = builder.build(
        target, true, arc::Vec3d::Zero(), 0.1);
    const arc::MpcReference grasp = builder.build(
        target, false, arc::Vec3d::Zero(), 0.1);
    const double step = (grasp.eePosition - preGrasp.eePosition).norm();
    EXPECT_LE(step, 0.25 * 0.1 + 1e-12);
    EXPECT_GT(step, 0.0);
}

arc::TaskTrajectory makeSequenceTrajectory() {
    arc::TaskTrajectory trajectory;
    const arc::Vec3d start(0.4, -0.1, 0.8);
    for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
        arc::ToolWaypoint& waypoint = trajectory.waypoints[i];
        waypoint.toolPosition = start + arc::Vec3d(0.01 * i, 0.0, 0.0);
        waypoint.toolOrientation = arc::misc::quaternionFromRpy(0.0, 0.0, 0.3);
        waypoint.toolLinearVelocity = arc::Vec3d(0.5, 0.0, 0.0);
        waypoint.toolAngularVelocity = arc::Vec3d(0.0, 0.0, 0.1);
        waypoint.time = 0.01 * i;
    }
    trajectory.count = arc::kMpcHorizon + 1;
    return trajectory;
}

TEST(ReferenceBuilderTest, SequenceAppliesToolOffset) {
    arc::ReferenceBuilder builder = makeBuilder();
    const arc::TaskTrajectory trajectory = makeSequenceTrajectory();
    const arc::MpcReferenceSequence sequence = builder.buildSequence(trajectory);

    const arc::GraspParams grasp;
    for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
        const arc::ToolWaypoint& waypoint = trajectory.waypoints[i];
        const arc::Vec3d expected = waypoint.toolPosition
            - waypoint.toolOrientation * grasp.toolOffset;
        EXPECT_TRUE(sequence[i].eePosition.isApprox(expected, 1e-12));
        EXPECT_TRUE(sequence[i].eeOrientation.isApprox(
            waypoint.toolOrientation, 1e-12));
    }
}

TEST(ReferenceBuilderTest, SequenceAppliesToolVelocity) {
    arc::ReferenceBuilder builder = makeBuilder();
    const arc::TaskTrajectory trajectory = makeSequenceTrajectory();
    const arc::MpcReferenceSequence sequence = builder.buildSequence(trajectory);

    const arc::GraspParams grasp;
    const arc::ToolWaypoint& waypoint = trajectory.waypoints[0];
    const arc::Vec3d toolArm = waypoint.toolOrientation * grasp.toolOffset;
    const arc::Vec3d expected = waypoint.toolLinearVelocity
        - waypoint.toolAngularVelocity.cross(toolArm);
    EXPECT_TRUE(sequence[0].eeVelocity.isApprox(expected, 1e-12));
}

TEST(ReferenceBuilderTest, SequenceAdvancesByControlDt) {
    arc::ReferenceBuilder builder = makeBuilder();
    const arc::TaskTrajectory trajectory = makeSequenceTrajectory();
    const arc::GraspParams grasp;
    builder.buildSequence(trajectory, 0.005);

    const arc::ToolWaypoint& first = trajectory.waypoints[0];
    const arc::ToolWaypoint& second = trajectory.waypoints[1];
    const arc::Vec3d toolPosition =
        0.5 * (first.toolPosition + second.toolPosition);
    const arc::Vec3d expected = toolPosition
        - first.toolOrientation * grasp.toolOffset;
    EXPECT_TRUE(builder.eeReference().isApprox(expected, 1e-12));
}

TEST(ReferenceBuilderTest, SequenceFillsJointAndBaseYaw) {
    arc::ReferenceBuilder builder = makeBuilder();
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.0);
    settleStation(builder, target);

    const arc::MpcReferenceSequence sequence =
        builder.buildSequence(makeSequenceTrajectory());
    for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
        EXPECT_TRUE(sequence[i].joint.isApprox(
            arc::Vec4d(0.0, 1.4, 1.3, 1.4), 1e-12));
        EXPECT_DOUBLE_EQ(sequence[i].baseYaw, builder.stationYaw());
    }
}

TEST(ReferenceBuilderTest, SequenceUsesStationVelocity) {
    arc::ReferenceBuilder builder = makeBuilder();
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.0);
    ASSERT_TRUE(builder.updateStation(
        target, false, 0.0, arc::Vec3d::Zero(), 0.1));
    const arc::Vec3d before = builder.station();
    arc::GraspTarget moved = target;
    moved.pose.translation() += arc::Vec3d(0.3, 0.0, 0.0);
    ASSERT_TRUE(builder.updateStation(
        moved, false, 0.0, arc::Vec3d::Zero(), 0.1));

    const arc::MpcReferenceSequence sequence =
        builder.buildSequence(makeSequenceTrajectory());
    const arc::Vec3d expected = (builder.station() - before) / 0.1;
    EXPECT_TRUE(sequence[0].baseVelocity.isApprox(expected, 1e-12));
    for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
        EXPECT_TRUE(sequence[i].baseVelocity.isApprox(expected, 1e-12));
    }
}

TEST(ReferenceBuilderTest, StationVelocityMatchesSlew) {
    arc::ReferenceBuilder builder = makeBuilder();
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.0);
    ASSERT_TRUE(builder.updateStation(
        target, false, 0.0, arc::Vec3d::Zero(), 0.1));
    const arc::Vec3d before = builder.station();
    arc::GraspTarget moved = target;
    moved.pose.translation() += arc::Vec3d(0.3, 0.0, 0.0);
    ASSERT_TRUE(builder.updateStation(
        moved, false, 0.0, arc::Vec3d::Zero(), 0.1));

    const arc::MpcReferenceSequence sequence =
        builder.buildSequence(makeSequenceTrajectory());
    EXPECT_GT(sequence[0].baseVelocity.norm(), 0.0);
    EXPECT_LE(sequence[0].baseVelocity.norm(), 0.2 + 1e-12);
    EXPECT_TRUE(sequence[0].baseVelocity.isApprox(
        (builder.station() - before) / 0.1, 1e-12));
    EXPECT_GT(sequence[0].baseVelocity.x(), 0.0);
}

TEST(ReferenceBuilderTest, StationVelocityIsZeroWhenReached) {
    arc::ReferenceBuilder builder = makeBuilder();
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.0);
    settleStation(builder, target);
    ASSERT_TRUE(builder.updateStation(
        target, false, 0.0, arc::Vec3d::Zero(), 0.1));

    const arc::MpcReferenceSequence sequence =
        builder.buildSequence(makeSequenceTrajectory());
    EXPECT_LT(sequence[0].baseVelocity.norm(), 1e-12);
}

TEST(ReferenceBuilderTest, StationFollowsLowSpeedTarget) {
    arc::ReferenceBuilder builder = makeBuilder();
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.0);
    settleStation(builder, target);
    const arc::Vec3d start = builder.station();

    const double dt = 0.01;
    const double speed = 0.05;
    arc::GraspTarget moved = target;
    for (int step = 0; step < 200; ++ step) {
        moved.pose.translation().x() += speed * dt;
        ASSERT_TRUE(builder.updateStation(
            moved, false, 0.0, arc::Vec3d::Zero(), dt));
        EXPECT_LE(builder.stationVelocity().norm(), 0.2 + 1e-9);
        EXPECT_GT(builder.stationVelocity().x(), 0.0);
    }
    EXPECT_NEAR(builder.station().x(),
        start.x() + speed * dt * 200, 5e-3);
    EXPECT_NEAR(builder.stationVelocity().x(), speed, 1e-3);
    EXPECT_NEAR(builder.station().y(), start.y(), 1e-9);
}

TEST(ReferenceBuilderTest, StationVelocityIsZeroForStaticTarget) {
    arc::ReferenceBuilder builder = makeBuilder();
    const arc::GraspTarget target = makeTarget(
        arc::Vec3d(0.7, -0.0111, 0.743), 0.0);
    settleStation(builder, target);
    ASSERT_TRUE(builder.updateStation(
        target, false, 0.0, arc::Vec3d::Zero(), 0.1));
    EXPECT_LT(builder.stationVelocity().norm(), 1e-12);
}

} // namespace