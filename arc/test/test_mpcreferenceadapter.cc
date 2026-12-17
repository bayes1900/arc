#include <gtest/gtest.h>

#include <manipulation/planning/reference.h>
#include <manipulation/kinematics/kinematics.h>

namespace {

arc::ArmParams makeGrasp() {
    arc::ArmParams grasp;
    grasp.defaultJoint = arc::Vec4d(0.0, 1.4, 1.3, 1.4);
    return grasp;
}

arc::TaskTrajectory makeSequenceTrajectory() {
    arc::TaskTrajectory trajectory;
    const arc::Vec3d toolStart(0.4, -0.1, 0.8);
    for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
        arc::ToolWaypoint& tool = trajectory.toolWaypoints[i];
        tool.toolPosition = toolStart + arc::Vec3d(0.01 * i, 0.0, 0.0);
        tool.toolOrientation = arc::misc::quaternionFromRpy(0.0, 0.0, 0.3);

        arc::BaseAnchor& base = trajectory.baseAnchors[i];
        base.position = arc::Vec3d(0.1 + 0.005 * i, -0.2, 0.9);
        base.yaw = 0.1 + 0.02 * i;
    }
    trajectory.count = arc::kMpcHorizon + 1;
    return trajectory;
}

TEST(MpcReferenceAdapterTest, SequenceAppliesToolOffset) {
    const arc::ArmParams grasp = makeGrasp();
    const arc::MpcReferenceAdapter adapter(grasp);
    const arc::TaskTrajectory trajectory = makeSequenceTrajectory();
    const arc::MpcReferenceSequence sequence = adapter.buildSequence(
        trajectory, arc::Vec4d::Zero());

    for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
        const arc::ToolWaypoint& waypoint = trajectory.toolWaypoints[i];
        const arc::Vec3d expected = waypoint.toolPosition
            - waypoint.toolOrientation * grasp.toolOffset;
        EXPECT_TRUE(sequence[i].eePosition.isApprox(expected, 1e-12));
        EXPECT_TRUE(sequence[i].eeOrientation.isApprox(
            waypoint.toolOrientation, 1e-12));
    }
}

TEST(MpcReferenceAdapterTest, EeVelocityReferenceIsZero) {
    const arc::MpcReferenceAdapter adapter(makeGrasp());
    const arc::TaskTrajectory trajectory = makeSequenceTrajectory();
    const arc::MpcReferenceSequence sequence = adapter.buildSequence(
        trajectory, arc::Vec4d::Zero());
    for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
        EXPECT_TRUE(sequence[i].eeVelocity.isZero());
    }
}

TEST(MpcReferenceAdapterTest, SequenceCopiesBaseAnchors) {
    const arc::MpcReferenceAdapter adapter(makeGrasp());
    const arc::TaskTrajectory trajectory = makeSequenceTrajectory();
    const arc::Vec4d preferredJoint(0.1, 1.2, 1.0, 1.1);
    const arc::MpcReferenceSequence sequence = adapter.buildSequence(
        trajectory, preferredJoint);

    for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
        const arc::BaseAnchor& base = trajectory.baseAnchors[i];
        EXPECT_TRUE(sequence[i].basePosition.isApprox(base.position, 1e-12));
        EXPECT_TRUE(sequence[i].baseVelocity.isZero());
        EXPECT_NEAR(sequence[i].baseYaw, base.yaw, 1e-12);
        EXPECT_NEAR(sequence[i].baseYawRate, 0.0, 1e-12);
        EXPECT_TRUE(sequence[i].joint.isApprox(preferredJoint, 1e-12));
    }
}

TEST(MpcReferenceAdapterTest, SequenceFillsJointReference) {
    const arc::MpcReferenceAdapter adapter(makeGrasp());
    const arc::TaskTrajectory trajectory = makeSequenceTrajectory();
    const arc::Vec4d jointReference(0.3, 1.2, 0.9, 1.1);
    const arc::MpcReferenceSequence sequence = adapter.buildSequence(
        trajectory, jointReference);
    for (int i = 0; i <= arc::kMpcHorizon; ++ i) {
        EXPECT_TRUE(sequence[i].joint.isApprox(jointReference, 1e-12));
    }
}

TEST(MpcReferenceAdapterTest, SequencePadsWithLastReference) {
    const arc::MpcReferenceAdapter adapter(makeGrasp());
    arc::TaskTrajectory trajectory = makeSequenceTrajectory();
    trajectory.count = 3;
    const arc::MpcReferenceSequence sequence = adapter.buildSequence(
        trajectory, arc::Vec4d::Zero());
    for (int i = 2; i <= arc::kMpcHorizon; ++ i) {
        EXPECT_TRUE(sequence[i].basePosition.isApprox(
            sequence[2].basePosition, 1e-12));
        EXPECT_TRUE(sequence[i].eePosition.isApprox(
            sequence[2].eePosition, 1e-12));
    }
}

} // namespace