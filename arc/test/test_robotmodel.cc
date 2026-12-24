#include <base/iarc.h>
#include <gtest/gtest.h>

#include <manipulation/core/robotmodel.h>
#include <manipulation/core/data.h>

#include "test_urdf.h"

namespace {

TEST(RobotModelTest, HomePoseMatchesRegressionBaseline) {
    const arc::RobotModel kinematics(arc_test::urdfPath());
    arc::UamState state;
    state.jointPosition = arc::Vec4d(0.0, 1.4, 1.3, 1.4);
    const arc::Pose ee = kinematics.forwardKinematics(state, false);
    EXPECT_NEAR(ee.position.x(), 0.071985, 2e-4);
    EXPECT_NEAR(ee.position.y(), -0.0111, 2e-4);
    EXPECT_NEAR(ee.position.z(), -0.217479, 2e-4);

    const arc::WholeBodyParameters body = kinematics.wholeBodyParameters(
        state.jointPosition, 0.0);
    EXPECT_NEAR(body.mass, 4.4069, 1e-6);
    EXPECT_NEAR(body.com.x(), -0.0144, 1e-4);
    EXPECT_NEAR(body.com.y(), 0.0, 1e-4);
    EXPECT_NEAR(body.com.z(), -0.0438, 1e-4);
    EXPECT_NEAR(body.inertia(0, 0), 0.07511, 1e-4);
    EXPECT_NEAR(body.inertia(1, 1), 0.09237, 1e-4);
    EXPECT_NEAR(body.inertia(2, 2), 0.12653, 1e-4);
    EXPECT_NEAR(body.inertia(0, 2), 0.00978, 2e-4);

    const arc::WholeBodyParameters loaded = kinematics.wholeBodyParameters(
        state.jointPosition, 0.2);
    EXPECT_NEAR(loaded.mass, 4.6069, 1e-6);
}

TEST(RobotModelTest, JacobianMatchesFiniteDifference) {
    const arc::RobotModel kinematics(arc_test::urdfPath());
    arc::UamState state;
    state.jointPosition = arc::Vec4d(0.1, 1.2, 1.1, 1.3);
    const arc::Pose base = kinematics.forwardKinematics(state, true);
    const arc::Vec3d basePosition = base.position;
    const arc::Pose baseOrientation = base;
    (void)baseOrientation;
    const Eigen::Matrix<double, 6, 4> jacobian = kinematics.jacobian(state, true);
    const double step = 1e-5;
    for (int column = 0; column < 4; ++ column) {
        arc::UamState plus = state;
        arc::UamState minus = state;
        plus.jointPosition[column] += step;
        minus.jointPosition[column] -= step;
        const arc::Vec3d linear = (kinematics.forwardKinematics(plus, true).position
            - kinematics.forwardKinematics(minus, true).position) / (2.0 * step);
        EXPECT_TRUE(linear.isApprox(jacobian.block<3, 1>(0, column), 2e-4));
    }
    EXPECT_TRUE(basePosition.allFinite());
}

TEST(RobotModelTest, ComJacobianMatchesFiniteDifference) {
    const arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::Vec4d joint(0.1, 1.2, 1.1, 1.3);
    for (int loaded = 0; loaded < 2; ++ loaded) {
        const double payloadMass = loaded == 0 ? 0.0 : 0.2;
        const Eigen::Matrix<double, 3, 4> jacobian = kinematics.wholeBodyComJacobian(
            joint, payloadMass);
        const double step = 1e-5;
        for (int column = 0; column < 4; ++ column) {
            arc::Vec4d plus = joint;
            arc::Vec4d minus = joint;
            plus[column] += step;
            minus[column] -= step;
            const arc::Vec3d numeric = (kinematics.wholeBodyParameters(
                plus, payloadMass).com
                - kinematics.wholeBodyParameters(
                    minus, payloadMass).com) / (2.0 * step);
            EXPECT_TRUE(numeric.isApprox(jacobian.col(column), 2e-6));
        }
    }
}

TEST(RobotModelTest, PayloadAtToolOrigin) {
    const arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::Vec4d joint(0.2, 1.1, 1.0, 1.2);
    const arc::WholeBodyParameters base = kinematics.wholeBodyParameters(joint, 0.0);
    const arc::WholeBodyParameters loaded = kinematics.wholeBodyParameters(joint, 0.2);
    const arc::Vec3d expectedCom = (base.mass * base.com
        + 0.2 * kinematics.baseToTool(joint).translation()) / (base.mass + 0.2);
    EXPECT_TRUE(loaded.com.isApprox(expectedCom, 1e-9));

    const arc::Vec4d movedJoint(0.2, 0.7, 1.4, 1.5);
    const arc::WholeBodyParameters moved = kinematics.wholeBodyParameters(movedJoint, 0.2);
    EXPECT_GT((moved.com - loaded.com).norm(), 1e-3);
}

TEST(RobotModelTest, RequiresExplicitUrdfPath) {
    EXPECT_THROW(arc::RobotModel(""), std::runtime_error);
}

TEST(RobotModelTest, ArmLinkInertiasComeFromUrdf) {
    const arc::RobotModel kinematics(arc_test::urdfPath());
    const auto links = kinematics.armLinkInertias();
    double totalMass = 0.0;
    for (const auto& link : links) {
        totalMass += link.mass;
    }
    EXPECT_NEAR(totalMass, 0.6346863, 1e-5);
    EXPECT_GT(links[0].inertia(0, 0), 0.0);
}

TEST(RobotModelTest, RotorWrenchAndProjectionRespectMaxThrust) {
    const arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::Vec3d com = kinematics.wholeBodyParameters(
        arc::Vec4d(0.0, 1.4, 1.3, 1.4), 0.0).com;
    arc::WrenchCommand command;
    command.force = arc::Vec3d(0.0, 0.0, 200.0);
    command.torque = arc::Vec3d(20.0, 0.0, 0.0);
    arc::WrenchCommand projected;
    ASSERT_TRUE(kinematics.projectWrench(command, com, Eigen::Quaterniond::Identity(), projected));
    EXPECT_TRUE(projected.force.allFinite());
    EXPECT_TRUE(projected.torque.allFinite());
    arc::Vec6d wrench = arc::Vec6d::Zero();
    wrench.head<3>() = projected.force;
    wrench.tail<3>() = projected.torque;
    arc::Vec4d thrusts = arc::Vec4d::Zero();
    ASSERT_TRUE(kinematics.rotorThrusts(wrench, com, thrusts));
    for (int i = 0; i < 4; ++ i) {
        EXPECT_GE(thrusts[i], -1e-6);
        EXPECT_LE(thrusts[i], kinematics.rotors()[static_cast<size_t>(i)].maxThrust + 1e-6);
    }
    EXPECT_TRUE(kinematics.rotorWrench(thrusts, com).isApprox(wrench, 1e-6));

    const double hoverThrust = 4.4069 * 9.81 / 4.0;
    const arc::Vec4d equalThrusts = arc::Vec4d::Constant(hoverThrust);
    const arc::Vec6d hoverWrench = kinematics.rotorWrench(equalThrusts, com);
    EXPECT_NEAR(hoverWrench.z(), 4.4069 * 9.81, 1e-6);
}

TEST(RobotModelTest, ArmParametersComeFromUrdf) {
    const arc::RobotModel model(arc_test::urdfPath());
    const std::array<std::string, 4> expectedNames = {
        "arm_link1_yaw_joint", "arm_link2_pitch_joint",
        "arm_link3_pitch_joint", "arm_link4_pitch_joint"};
    for (int i = 0; i < 4; ++ i) {
        EXPECT_EQ(model.jointNames()[static_cast<size_t>(i)], expectedNames[static_cast<size_t>(i)]);
    }
    EXPECT_NEAR(model.jointMin()[0], -0.5 * arc::__pi__, 1e-9);
    EXPECT_NEAR(model.jointMax()[0], 0.5 * arc::__pi__, 1e-9);
    EXPECT_TRUE(model.jointMin().tail<3>().isApprox(arc::Vec3d::Constant(-0.5 * arc::__pi__)));
    EXPECT_TRUE(model.jointMax().tail<3>().isApprox(arc::Vec3d::Constant(0.5 * arc::__pi__)));
    EXPECT_TRUE(model.jointVelocityLimits().isApprox(arc::Vec4d::Constant(0.5236)));
    EXPECT_NEAR(model.totalMass(), 4.4069, 1e-6);
    EXPECT_TRUE(model.eeToTool().translation().isApprox(
        arc::Vec3d(0.0110, -0.0321, -0.1855), 1e-9));
    EXPECT_TRUE(model.eeToTool().linear().isIdentity(1e-9));
}

} // namespace
