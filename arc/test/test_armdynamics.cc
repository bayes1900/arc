#include <base/iarc.h>
#include <gtest/gtest.h>

#include <manipulation/core/dynamics.h>

#include "test_urdf.h"

namespace {

arc::Vec4d makeJoint() {
    return arc::Vec4d(0.1, 1.2, 1.1, 1.3);
}

} // namespace

TEST(ArmDynamicsTest, ReactionWrenchZeroForStaticNoGravity) {
    const arc::RobotModel model(arc_test::urdfPath());
    const arc::ArmDynamics arm(model);
    const Eigen::Matrix<double, 6, 1> wrench = arm.reactionWrench(
        makeJoint(), arc::Vec4d::Zero(), arc::Vec4d::Zero(), arc::Vec3d::Zero());
    EXPECT_TRUE(wrench.isZero(1e-9));
}

TEST(ArmDynamicsTest, ReactionForceOpposesGravityAtRest) {
    const arc::RobotModel model(arc_test::urdfPath());
    const arc::ArmDynamics arm(model);
    const Eigen::Matrix<double, 6, 1> wrench = arm.reactionWrench(
        makeJoint(), arc::Vec4d::Zero(), arc::Vec4d::Zero(), arc::Vec3d(0.0, 0.0, -9.81));
    EXPECT_NEAR(wrench.z(), -9.81 * 0.6346863, 1e-6);
}

TEST(ArmDynamicsTest, PayloadChangesReactionWrench) {
    const arc::RobotModel model(arc_test::urdfPath());
    arc::ArmDynamics arm(model);
    const arc::Vec4d joint(0.0, 1.4, 1.3, 1.4);
    const arc::Vec3d gravity(0.0, 0.0, -9.81);
    const auto withoutPayload = arm.reactionWrench(joint, arc::Vec4d::Zero(), arc::Vec4d::Zero(), gravity);
    arm.setPayload(0.2);
    const auto withPayload = arm.reactionWrench(joint, arc::Vec4d::Zero(), arc::Vec4d::Zero(), gravity);
    EXPECT_NEAR(withPayload.z(), withoutPayload.z() - 9.81 * 0.2, 1e-6);
    EXPECT_GT((withPayload.tail<3>() - withoutPayload.tail<3>()).norm(), 1e-4);
}

TEST(ArmDynamicsTest, MovingLastJointOnlyAffectsLastLink) {
    const arc::RobotModel model(arc_test::urdfPath());
    const arc::ArmDynamics arm(model);
    const arc::Vec4d joint = arc::Vec4d::Zero();
    arc::Vec4d jointAcceleration = arc::Vec4d::Zero();
    jointAcceleration[3] = 1.0;
    const arc::Vec6d wrench = arm.reactionWrench(
        joint, arc::Vec4d::Zero(), jointAcceleration, arc::Vec3d::Zero());

    const std::array<arc::ArmLinkInertia, 4> links = model.armLinkInertias();
    const Eigen::Isometry3d linkPose = model.linkPose(3, joint);
    const arc::Vec3d center = linkPose * links[3].com;
    const arc::Vec3d axis = model.jointAxis(3, joint);
    const arc::Vec3d acceleration =
        axis.cross(center - model.jointPosition(3, joint)) * jointAcceleration[3];
    const arc::Vec3d force = links[3].mass * acceleration;
    const arc::Mat3d inertia = linkPose.linear() * links[3].inertia * linkPose.linear().transpose();
    const arc::Vec3d torque = center.cross(force) + inertia * (axis * jointAcceleration[3]);
    EXPECT_TRUE(wrench.head<3>().isApprox(-force, 1e-9));
    EXPECT_TRUE(wrench.tail<3>().isApprox(-torque, 1e-9));
}
