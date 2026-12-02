#include <gtest/gtest.h>

#include <grasp/control/pbvs.h>

#include <cmath>

namespace {

arc::EeState makeEe(const arc::Vec3d& position, double yaw = 0.0) {
    arc::EeState ee;
    ee.position = position;
    ee.orientation = arc::quaternionFromRpy(0.0, 0.0, yaw);
    return ee;
}

TEST(PbvsTest, PreGraspOffsetsAlongLocalZ) {
    arc::PbvsController controller;
    arc::GraspTarget target;
    target.pose = arc::poseFromXyzRpy(arc::Vec3d(1.0, 2.0, 0.5), 0.0, 0.0, 0.0);

    const Eigen::Isometry3d grasp = controller.desiredEePose(
        target, Eigen::Isometry3d::Identity(), false);
    const Eigen::Isometry3d preGrasp = controller.desiredEePose(
        target, Eigen::Isometry3d::Identity(), true);

    EXPECT_TRUE(grasp.translation().isApprox(arc::Vec3d(1.0, 2.0, 0.5), 1e-12));
    EXPECT_TRUE(preGrasp.translation().isApprox(
        arc::Vec3d(1.0, 2.0, 0.5 + controller.params().preGraspOffset), 1e-12));
}

TEST(PbvsTest, ReferenceMovesTowardTarget) {
    arc::PbvsController controller;
    const arc::EeState current = makeEe(arc::Vec3d::Zero());
    const Eigen::Isometry3d desired = arc::poseFromXyzRpy(
        arc::Vec3d(1.0, 0.0, 0.0), 0.0, 0.0, 0.0);

    const arc::MpcReference reference = controller.computeReference(
        current, arc::Vec4d::Zero(), desired, 0.1, 0.1);

    EXPECT_GT(reference.eePosition.x(), 0.0);
    EXPECT_LE(reference.eePosition.x(), controller.params().maxLinearSpeed * 0.1 + 1e-12);
    EXPECT_NEAR(reference.eePosition.y(), 0.0, 1e-12);
    EXPECT_NEAR(reference.eePosition.z(), 0.0, 1e-12);
}

TEST(PbvsTest, ReferenceClampsLinearSpeed) {
    arc::PbvsController controller;
    const arc::EeState current = makeEe(arc::Vec3d::Zero());
    const Eigen::Isometry3d desired = arc::poseFromXyzRpy(
        arc::Vec3d(10.0, 0.0, 0.0), 0.0, 0.0, 0.0);

    const arc::MpcReference reference = controller.computeReference(
        current, arc::Vec4d::Zero(), desired, 0.1, 0.1);

    const double step = reference.eePosition.norm();
    EXPECT_LE(step, controller.params().maxLinearSpeed * 0.1 + 1e-12);
    EXPECT_GT(step, 0.0);
}

TEST(PbvsTest, ReferenceTurnsTowardTarget) {
    arc::PbvsController controller;
    const arc::EeState current = makeEe(arc::Vec3d::Zero(), 0.0);
    const Eigen::Isometry3d desired = arc::poseFromXyzRpy(
        arc::Vec3d::Zero(), 0.0, 0.0, 0.5);

    const arc::MpcReference reference = controller.computeReference(
        current, arc::Vec4d::Zero(), desired, 0.1);

    const Eigen::Quaterniond orientation(reference.eeOrientation);
    const double yaw = std::atan2(
        2.0 * (orientation.w() * orientation.z() + orientation.x() * orientation.y()),
        1.0 - 2.0 * (orientation.y() * orientation.y() + orientation.z() * orientation.z()));
    EXPECT_GT(yaw, 0.0);
    EXPECT_LT(yaw, 0.5);
}

TEST(PbvsTest, LargeRotationReferenceMovesTowardTarget) {
    arc::PbvsController controller;
    const arc::Mat3d currentRotation = arc::rotationFromRpy(
        -0.5 * arc::GRASP_PI, 0.0, 0.5 * arc::GRASP_PI);
    const arc::Mat3d desiredRotation = Eigen::AngleAxisd(
        0.5 * arc::GRASP_PI, arc::Vec3d::UnitY()).toRotationMatrix() * currentRotation;

    arc::EeState current;
    current.orientation = Eigen::Quaterniond(currentRotation);

    Eigen::Isometry3d desired = Eigen::Isometry3d::Identity();
    desired.linear() = desiredRotation;
    current.position = arc::Vec3d::Zero();

    const arc::MpcReference reference = controller.computeReference(
        current, arc::Vec4d::Zero(), desired, 0.1);

    const double before = arc::rotationError(
        desiredRotation, currentRotation).norm();
    const double after = arc::rotationError(
        desiredRotation, reference.eeOrientation.toRotationMatrix()).norm();
    EXPECT_LT(after, before);
}

TEST(PbvsTest, ConvergedWithinTolerance) {
    arc::PbvsController controller;
    const Eigen::Isometry3d desired = arc::poseFromXyzRpy(
        arc::Vec3d(1.0, 0.0, 0.0), 0.0, 0.0, 0.0);
    const arc::EeState current = makeEe(desired.translation());

    EXPECT_TRUE(controller.converged(current, desired));

    arc::EeState offset = current;
    offset.position.x() += 0.05;
    EXPECT_FALSE(controller.converged(offset, desired));
}

TEST(PbvsTest, DeadbandHoldsReference) {
    arc::PbvsController controller;
    const arc::EeState current = makeEe(arc::Vec3d(1.0, 0.0, 0.0));
    const Eigen::Isometry3d desired = arc::poseFromXyzRpy(
        arc::Vec3d(1.0 + 0.001, 0.0, 0.0), 0.0, 0.0, 0.0);

    const arc::MpcReference reference = controller.computeReference(
        current, arc::Vec4d::Zero(), desired, 0.1);

    EXPECT_TRUE(reference.eePosition.isApprox(current.position, 1e-12));
}

} // namespace
