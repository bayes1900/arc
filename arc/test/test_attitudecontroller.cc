#include <gtest/gtest.h>

#include <grasp/control/attitudecontroller.h>

#include <cmath>

namespace {

TEST(AttitudeControllerTest, VerticalForceGivesLevelOrientation) {
    arc::AttitudeController controller;
    const arc::AttitudeSetpoint setpoint = controller.compute(
        arc::Vec3d(0.0, 0.0, 42.0), 0.0);

    ASSERT_TRUE(setpoint.valid);
    EXPECT_NEAR(setpoint.thrust, 42.0, 1e-9);
    EXPECT_NEAR(setpoint.orientation.w(), 1.0, 1e-9);
    EXPECT_NEAR(setpoint.orientation.x(), 0.0, 1e-9);
    EXPECT_NEAR(setpoint.orientation.y(), 0.0, 1e-9);
    EXPECT_NEAR(setpoint.orientation.z(), 0.0, 1e-9);
}

TEST(AttitudeControllerTest, BodyZAxisAlignsWithForce) {
    arc::AttitudeController controller;
    const arc::Vec3d force(10.0, -5.0, 42.0);
    const arc::AttitudeSetpoint setpoint = controller.compute(force, 0.0);

    ASSERT_TRUE(setpoint.valid);
    const arc::Vec3d bodyZ = setpoint.orientation.toRotationMatrix().col(2);
    EXPECT_TRUE(bodyZ.isApprox(force.normalized(), 1e-9));
    EXPECT_NEAR(setpoint.thrust, force.norm(), 1e-9);
}

TEST(AttitudeControllerTest, ClampsTilt) {
    arc::AttitudeController controller;
    const arc::AttitudeSetpoint setpoint = controller.compute(
        arc::Vec3d(100.0, 0.0, 1.0), 0.0);

    ASSERT_TRUE(setpoint.valid);
    const double tilt = std::acos(arc::misc::clampValue(
        setpoint.orientation.toRotationMatrix()(2, 2), -1.0, 1.0));
    EXPECT_LE(tilt, controller.params().maxTilt + 1e-9);
    EXPECT_GT(tilt, 0.0);
}

TEST(AttitudeControllerTest, YawIsPreserved) {
    arc::AttitudeController controller;
    const double yaw = 0.5;
    const arc::AttitudeSetpoint setpoint = controller.compute(
        arc::Vec3d(0.0, 0.0, 42.0), yaw);

    ASSERT_TRUE(setpoint.valid);
    const Eigen::Quaterniond orientation = setpoint.orientation;
    const double actualYaw = std::atan2(
        2.0 * (orientation.w() * orientation.z() + orientation.x() * orientation.y()),
        1.0 - 2.0 * (orientation.y() * orientation.y() + orientation.z() * orientation.z()));
    EXPECT_NEAR(actualYaw, yaw, 1e-9);
}

TEST(AttitudeControllerTest, ZeroForceIsInvalid) {
    arc::AttitudeController controller;
    const arc::AttitudeSetpoint setpoint = controller.compute(
        arc::Vec3d::Zero(), 0.0);
    EXPECT_FALSE(setpoint.valid);
}

TEST(AttitudeControllerTest, ThrustIsClamped) {
    arc::AttitudeController controller;
    const arc::AttitudeSetpoint setpoint = controller.compute(
        arc::Vec3d(0.0, 0.0, 1000.0), 0.0);

    ASSERT_TRUE(setpoint.valid);
    EXPECT_NEAR(setpoint.thrust, controller.params().maxThrust, 1e-9);
}

} // namespace
