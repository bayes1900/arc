#include <gtest/gtest.h>

#include <manipulation/wrench/dynamics.h>

#include <Eigen/Eigenvalues>

namespace {

arc::ArmDynamics makeArm() {
    arc::ArmDynamicsParams params;
    params.viscousFriction.setConstant(0.01);
    params.coulombFriction.setConstant(0.005);
    return arc::ArmDynamics(params);
}

arc::Vec4d makeJoint() {
    return arc::Vec4d(0.1, 1.2, 1.1, 1.3);
}

} // namespace

TEST(ArmDynamicsTest, MassMatrixSymmetricPositiveDefinite) {
    const arc::ArmDynamics arm = makeArm();
    const Eigen::Matrix4d matrix = arm.massMatrix(makeJoint());
    EXPECT_TRUE(matrix.isApprox(matrix.transpose(), 1e-9));
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver(matrix);
    ASSERT_EQ(solver.info(), Eigen::Success);
    EXPECT_GT(solver.eigenvalues().minCoeff(), 1e-8);
}

TEST(ArmDynamicsTest, InverseDynamicsRecoversAcceleration) {
    const arc::ArmDynamics arm = makeArm();
    const arc::Vec4d joint = makeJoint();
    const arc::Vec4d velocity(0.2, -0.3, 0.1, 0.05);
    const arc::Vec4d torque(0.5, -0.2, 0.3, 0.1);
    const arc::Vec3d gravity(0.0, 0.0, -9.81);
    const arc::Vec4d acceleration = arm.jointAcceleration(joint, velocity, torque, gravity);
    const arc::Vec4d recovered = arm.massMatrix(joint) * acceleration
        + arm.coriolis(joint, velocity)
        + arm.gravityTorque(joint, gravity)
        + arm.friction(velocity);
    EXPECT_TRUE(recovered.isApprox(torque, 1e-6));
}

TEST(ArmDynamicsTest, GravityTorqueZeroWithoutGravity) {
    const arc::ArmDynamics arm = makeArm();
    EXPECT_TRUE(arm.gravityTorque(makeJoint(), arc::Vec3d::Zero()).isZero(1e-12));
}

TEST(ArmDynamicsTest, ReactionWrenchZeroForStaticNoGravity) {
    const arc::ArmDynamics arm = makeArm();
    const Eigen::Matrix<double, 6, 1> wrench = arm.reactionWrench(
        makeJoint(), arc::Vec4d::Zero(), arc::Vec4d::Zero(), arc::Vec3d::Zero());
    EXPECT_TRUE(wrench.isZero(1e-9));
}

TEST(ArmDynamicsTest, ReactionForceOpposesGravityAtRest) {
    const arc::ArmDynamics arm = makeArm();
    const Eigen::Matrix<double, 6, 1> wrench = arm.reactionWrench(
        makeJoint(), arc::Vec4d::Zero(), arc::Vec4d::Zero(), arc::Vec3d(0.0, 0.0, -9.81));
    double totalMass = 0.0;
    for (const auto& link : arm.params().links) {
        totalMass += link.mass;
    }
    EXPECT_NEAR(wrench.z(), -9.81 * totalMass, 1e-6);
}

TEST(ArmDynamicsTest, FrictionOpposesPositiveVelocity) {
    const arc::ArmDynamics arm = makeArm();
    const arc::Vec4d friction = arm.friction(arc::Vec4d(1.0, 1.0, 1.0, 1.0));
    for (int i = 0; i < 4; ++ i) {
        EXPECT_GT(friction[i], 0.0);
    }
}