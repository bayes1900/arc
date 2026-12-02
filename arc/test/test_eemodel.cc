#include <gtest/gtest.h>

#include <grasp/mpc/eemodel.h>

#include <cmath>

namespace {

class EeModelTest : public ::testing::Test {
protected:
    arc::UamKinematics model_;
};

TEST_F(EeModelTest, ZeroJointPoseMatchesUrdf) {
    arc::UamState state;
    const arc::EeState ee = model_.forwardKinematics(state, false);

    EXPECT_NEAR(ee.position.x(), 0.27660172, 1e-6);
    EXPECT_NEAR(ee.position.y(), -0.0111, 1e-6);
    EXPECT_NEAR(ee.position.z(), -0.2895, 1e-6);

    Eigen::Quaterniond expected(-0.5, 0.5, 0.5, -0.5);
    expected.normalize();
    EXPECT_GT(std::abs(ee.orientation.dot(expected)), 1.0 - 1e-9);
}

TEST_F(EeModelTest, RandomJointPoseMatchesUrdf) {
    arc::UamState state;
    state.jointPosition = arc::Vec4d(0.2, -0.3, 0.4, -0.5);
    const arc::EeState ee = model_.forwardKinematics(state, false);

    EXPECT_NEAR(ee.position.x(), 0.29447501, 1e-6);
    EXPECT_NEAR(ee.position.y(), 0.0279743, 1e-6);
    EXPECT_NEAR(ee.position.z(), -0.15030595, 1e-6);

    Eigen::Quaterniond expected(-0.11668243732634073, 0.6221338629443457,
                                0.7609001245640319, -0.14270832434014244);
    expected.normalize();
    EXPECT_GT(std::abs(ee.orientation.dot(expected)), 1.0 - 1e-9);
}

TEST_F(EeModelTest, JacobianMatchesNumerical) {
    arc::UamState state;
    state.position = arc::Vec3d(1.0, 2.0, 0.5);
    state.orientation = arc::quaternionFromRpy(0.1, -0.2, 0.3);
    state.jointPosition = arc::Vec4d(0.2, -0.3, 0.4, -0.5);

    const Eigen::Matrix<double, 6, 4> jacobian = model_.jacobian(state, false);
    constexpr double epsilon = 1e-6;

    for (int i = 0; i < 4; ++ i) {
        arc::UamState plus = state;
        arc::UamState minus = state;
        plus.jointPosition[i] += epsilon;
        minus.jointPosition[i] -= epsilon;

        const arc::EeState eePlus = model_.forwardKinematics(plus, false);
        const arc::EeState eeMinus = model_.forwardKinematics(minus, false);
        const arc::Vec3d linear = (eePlus.position - eeMinus.position) / (2.0 * epsilon);
        const arc::Vec3d angular = arc::rotationError(
            eePlus.orientation.toRotationMatrix(),
            eeMinus.orientation.toRotationMatrix()
        ) / (2.0 * epsilon);

        EXPECT_NEAR(jacobian(0, i), linear.x(), 1e-5);
        EXPECT_NEAR(jacobian(1, i), linear.y(), 1e-5);
        EXPECT_NEAR(jacobian(2, i), linear.z(), 1e-5);
        EXPECT_NEAR(jacobian(3, i), angular.x(), 1e-5);
        EXPECT_NEAR(jacobian(4, i), angular.y(), 1e-5);
        EXPECT_NEAR(jacobian(5, i), angular.z(), 1e-5);
    }
}

TEST_F(EeModelTest, JointLimitsAndWorkspace) {
    arc::UamState state;
    EXPECT_TRUE(model_.jointLimitsValid(state.jointPosition));
    EXPECT_TRUE(model_.withinWorkspace(state));

    state.jointPosition[0] = 10.0;
    EXPECT_FALSE(model_.jointLimitsValid(state.jointPosition));
    EXPECT_FALSE(model_.withinWorkspace(state));

    const arc::Vec4d clamped = model_.clampJoint(arc::Vec4d(10.0, 0.0, 0.0, 0.0));
    EXPECT_DOUBLE_EQ(clamped[0], model_.params().jointMax[0]);
}

TEST_F(EeModelTest, InverseKinematicsStaysNearSeed) {
    arc::UamState reference;
    reference.position = arc::Vec3d(0.1, 0.0, 1.0);
    reference.orientation.setIdentity();
    reference.jointPosition = arc::Vec4d(0.0, -0.4, 0.8, -0.4);
    const arc::EeState desiredEe = model_.forwardKinematics(reference, false);
    const Eigen::Isometry3d desired = arc::poseFromXyzQuaternion(
        desiredEe.position, desiredEe.orientation);
    const Eigen::Isometry3d basePose = arc::poseFromXyzQuaternion(
        reference.position, reference.orientation);

    arc::Vec4d seed = reference.jointPosition + arc::Vec4d(0.15, -0.15, 0.15, -0.15);
    ASSERT_TRUE(model_.inverseKinematics(basePose, desired, seed));
    EXPECT_LT((seed - reference.jointPosition).norm(), 0.5);

    arc::UamState solved = reference;
    solved.jointPosition = seed;
    const arc::EeState actual = model_.forwardKinematics(solved, false);
    EXPECT_LT((actual.position - desiredEe.position).norm(), 0.02);
    EXPECT_LT(arc::rotationError(
        desired.linear(), actual.orientation.toRotationMatrix()).norm(), 0.1);
}

TEST_F(EeModelTest, ToolPoseOffsetsEe) {
    arc::UamState state;
    const arc::EeState ee = model_.forwardKinematics(state, false);
    const arc::EeState tool = model_.forwardKinematics(state, true);

    EXPECT_NEAR((tool.position - ee.position).norm(), model_.params().toolOffset.norm(), 1e-9);
    EXPECT_GT(std::abs(tool.orientation.dot(ee.orientation)), 1.0 - 1e-9);
}

} // namespace
