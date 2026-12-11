#include <gtest/gtest.h>

#include <base/iarc.h>

#include <cmath>

namespace {

TEST(GraspGeometryTest, RpyCompositionMatchesEigen) {
    const double roll = 0.2;
    const double pitch = -0.3;
    const double yaw = 0.7;
    const arc::Mat3d rotation = arc::misc::rotationFromRpy(roll, pitch, yaw);
    const arc::Mat3d expected = Eigen::AngleAxisd(yaw, arc::Vec3d::UnitZ()).toRotationMatrix()
        * Eigen::AngleAxisd(pitch, arc::Vec3d::UnitY()).toRotationMatrix()
        * Eigen::AngleAxisd(roll, arc::Vec3d::UnitX()).toRotationMatrix();

    EXPECT_TRUE(rotation.isApprox(expected, 1e-12));
    EXPECT_NEAR(rotation.determinant(), 1.0, 1e-12);
}

TEST(GraspGeometryTest, PoseRoundTrip) {
    const arc::Vec3d xyz(1.0, -2.0, 0.5);
    const double roll = 0.1;
    const double pitch = -0.2;
    const double yaw = 0.3;
    const Eigen::Isometry3d pose = arc::misc::poseFromXyzRpy(xyz, roll, pitch, yaw);

    EXPECT_TRUE(pose.translation().isApprox(xyz, 1e-12));
    EXPECT_TRUE(pose.linear().isApprox(arc::misc::rotationFromRpy(roll, pitch, yaw), 1e-12));
}

TEST(GraspGeometryTest, RotationErrorIdentityIsZero) {
    const arc::Mat3d rotation = arc::misc::rotationFromRpy(0.1, 0.2, -0.3);
    EXPECT_LT(arc::misc::rotationError(rotation, rotation).norm(), 1e-12);
}

TEST(GraspGeometryTest, RotationErrorRecoversSmallDelta) {
    const arc::Mat3d current = arc::misc::rotationFromRpy(0.1, -0.2, 0.3);
    const arc::Vec3d delta(1e-3, -2e-3, 3e-3);
    const arc::Mat3d desired = Eigen::AngleAxisd(
        delta.norm(), delta.normalized()).toRotationMatrix() * current;

    const arc::Vec3d error = arc::misc::rotationError(desired, current);
    EXPECT_TRUE(error.isApprox(delta, 1e-9));
}

TEST(GraspGeometryTest, ClampValue) {
    EXPECT_DOUBLE_EQ(arc::misc::clampValue(5.0, -1.0, 1.0), 1.0);
    EXPECT_DOUBLE_EQ(arc::misc::clampValue(-5.0, -1.0, 1.0), -1.0);
    EXPECT_DOUBLE_EQ(arc::misc::clampValue(0.5, -1.0, 1.0), 0.5);
}

} // namespace
