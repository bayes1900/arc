#include <gtest/gtest.h>

#include <manipulation/control/reference.h>
#include <manipulation/core/robotmodel.h>

#include "test_urdf.h"

namespace {

arc::RobotModel makeRobot() {
    return arc::RobotModel(arc_test::urdfPath());
}

arc::MpcReferenceAdapter makeAdapter() {
    return arc::MpcReferenceAdapter(makeRobot().eeToTool());
}

arc::TaskTrajectory makeSequenceTrajectory() {
    arc::TaskTrajectory trajectory;
    const arc::Vec3d toolStart(0.4, -0.1, 0.8);
    for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
        arc::Pose& tool = trajectory.toolWaypoints[i];
        tool.position = toolStart + arc::Vec3d(0.01 * i, 0.0, 0.0);
        tool.orientation = arc::misc::quaternionFromRpy(0.0, 0.0, 0.3);

        arc::BaseAnchor& base = trajectory.baseAnchors[i];
        base.position = arc::Vec3d(0.1 + 0.005 * i, -0.2, 0.9);
        base.yaw = 0.1 + 0.02 * i;
        trajectory.nodeTimes[i] = 0.02 * i;
    }
    return trajectory;
}

TEST(MpcReferenceAdapterTest, SequenceAppliesToolTransform) {
    const arc::RobotModel robot = makeRobot();
    const arc::MpcReferenceAdapter adapter(robot.eeToTool());
    const arc::TaskTrajectory trajectory = makeSequenceTrajectory();
    const arc::MpcReferenceSequence sequence = adapter.buildSequence(
        trajectory, arc::Vec4d::Zero());

    for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
        const arc::Pose& waypoint = trajectory.toolWaypoints[i];
        Eigen::Isometry3d toolPose = Eigen::Isometry3d::Identity();
        toolPose.linear() = waypoint.orientation.toRotationMatrix();
        toolPose.translation() = waypoint.position;
        const Eigen::Isometry3d expected = toolPose * robot.eeToTool().inverse();
        EXPECT_TRUE(sequence[i].eePose.position.isApprox(
            expected.translation(), 1e-12));
        EXPECT_TRUE(sequence[i].eePose.orientation.isApprox(
            Eigen::Quaterniond(expected.linear()).normalized(), 1e-12));
    }
}

TEST(MpcReferenceAdapterTest, EeVelocityReferenceMatchesWaypointMotion) {
    const arc::MpcReferenceAdapter adapter = makeAdapter();
    const arc::TaskTrajectory trajectory = makeSequenceTrajectory();
    const arc::MpcReferenceSequence sequence = adapter.buildSequence(
        trajectory, arc::Vec4d::Zero());
    for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
        EXPECT_TRUE(sequence[i].eeVelocity.isApprox(
            arc::Vec3d(0.5, 0.0, 0.0), 1e-9));
    }
}

TEST(MpcReferenceAdapterTest, SequenceCopiesBaseAnchors) {
    const arc::MpcReferenceAdapter adapter = makeAdapter();
    const arc::TaskTrajectory trajectory = makeSequenceTrajectory();
    const arc::Vec4d preferredJoint(0.1, 1.2, 1.0, 1.1);
    const arc::MpcReferenceSequence sequence = adapter.buildSequence(
        trajectory, preferredJoint);

    for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
        const arc::BaseAnchor& base = trajectory.baseAnchors[i];
        EXPECT_TRUE(sequence[i].basePosition.isApprox(base.position, 1e-12));
        EXPECT_TRUE(sequence[i].baseVelocity.isApprox(arc::Vec3d(0.25, 0.0, 0.0), 1e-9));
        EXPECT_NEAR(sequence[i].baseYaw(), base.yaw, 1e-12);
        EXPECT_TRUE(sequence[i].joint.isApprox(preferredJoint, 1e-12));
    }
}

TEST(MpcReferenceAdapterTest, SequenceFillsJointReference) {
    const arc::MpcReferenceAdapter adapter = makeAdapter();
    const arc::TaskTrajectory trajectory = makeSequenceTrajectory();
    const arc::Vec4d jointReference(0.3, 1.2, 0.9, 1.1);
    const arc::MpcReferenceSequence sequence = adapter.buildSequence(
        trajectory, jointReference);
    for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
        EXPECT_TRUE(sequence[i].joint.isApprox(jointReference, 1e-12));
    }
}

} // namespace