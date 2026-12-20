#include <base/iarc.h>
#include <gtest/gtest.h>

#include <manipulation/core/robotmodel.h>

#include "test_urdf.h"

namespace {

class EeModelTest : public ::testing::Test {
protected:
    EeModelTest()
        : model_(arc_test::urdfPath())
    {}
    arc::RobotModel model_;
};

TEST_F(EeModelTest, ZeroJointPoseMatchesUrdf) {
    arc::UamState state;
    const arc::Pose ee = model_.forwardKinematics(state, false);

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
    const arc::Pose ee = model_.forwardKinematics(state, false);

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
    state.orientation = arc::misc::quaternionFromRpy(0.1, -0.2, 0.3);
    state.jointPosition = arc::Vec4d(0.2, -0.3, 0.4, -0.5);

    const Eigen::Matrix<double, 6, 4> jacobian = model_.jacobian(state, false);
    constexpr double epsilon = 1e-6;

    for (int i = 0; i < 4; ++ i) {
        arc::UamState plus = state;
        arc::UamState minus = state;
        plus.jointPosition[i] += epsilon;
        minus.jointPosition[i] -= epsilon;

        const arc::Pose eePlus = model_.forwardKinematics(plus, false);
        const arc::Pose eeMinus = model_.forwardKinematics(minus, false);
        const arc::Vec3d linear = (eePlus.position - eeMinus.position) / (2.0 * epsilon);
        const arc::Vec3d angular = arc::misc::rotationError(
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

TEST_F(EeModelTest, ToolPoseOffsetsEe) {
    arc::UamState state;
    const arc::Pose ee = model_.forwardKinematics(state, false);
    const arc::Pose tool = model_.forwardKinematics(state, true);

    EXPECT_NEAR((tool.position - ee.position).norm(), model_.eeToTool().translation().norm(), 1e-9);
    EXPECT_GT(std::abs(tool.orientation.dot(ee.orientation)), 1.0 - 1e-9);
}

} // namespace
