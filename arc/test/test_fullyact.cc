#include <base/iarc.h>
#include <gtest/gtest.h>

#include <manipulation/core/robotmodel.h>
#include <manipulation/mpc/fullyact.h>

#include "test_urdf.h"

namespace {

arc::ManipulationConfig makeConfig() {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    return config;
}

TEST(FullyActTest, RejectsMismatchedUrdf) {
    const std::filesystem::path temp = std::filesystem::temp_directory_path()
        / "arc_fullyact_urdf_mismatch.urdf";
    {
        std::ifstream source(arc_test::urdfPath(), std::ios::binary);
        std::ofstream target(temp, std::ios::binary);
        target << source.rdbuf() << "\n";
    }
    arc::ManipulationConfig config = makeConfig();
    config.robot.descriptionFile = temp.string();
    EXPECT_THROW(arc::FullyAct mpc(config), std::runtime_error);
    std::filesystem::remove(temp);
}

TEST(FullyActTest, HoverCommandIsFinite) {
    arc::FullyAct mpc(makeConfig());
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d::Zero();
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d::Zero();

    const arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::Pose ee = kinematics.forwardKinematics(state, false);

    arc::MpcReference reference;
    reference.eePose = ee;
    reference.joint = state.jointPosition;
    reference.basePosition = state.position;

    arc::WrenchCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, command));
    EXPECT_EQ(mpc.lastStatus(), 0);
    EXPECT_TRUE(command.force.allFinite());
    EXPECT_TRUE(command.torque.allFinite());
    EXPECT_TRUE(command.joint.allFinite());
    EXPECT_NEAR(command.force.x(), 0.0, 2.0);
    EXPECT_NEAR(command.force.y(), 0.0, 2.0);
    EXPECT_NEAR(command.force.z(), 4.3 * 9.81, 3.0);
    EXPECT_GT(mpc.solveTimeMs(), 0.0);
}

TEST(FullyActTest, SequenceSolveUsesNodeGrid) {
    arc::FullyAct mpc(makeConfig());
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d::Zero();
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d::Zero();

    const arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::Pose ee = kinematics.forwardKinematics(state, false);
    arc::MpcReference reference;
    reference.eePose = ee;
    reference.joint = state.jointPosition;
    reference.basePosition = state.position;

    const auto& times = mpc.nodeTimes();
    ASSERT_EQ(times.size(), static_cast<size_t>(arc::kMpcHorizon + 1));
    EXPECT_DOUBLE_EQ(times[0], 0.0);
    EXPECT_NEAR(times[arc::kMpcHorizon], 0.64, 1e-9);
    for (int stage = 0; stage < arc::kMpcHorizon; ++ stage) {
        EXPECT_GT(times[stage + 1] - times[stage], 0.0);
    }

    arc::MpcReferenceSequence sequence;
    sequence.fill(reference);
    sequence[arc::kMpcHorizon].baseVelocity = arc::Vec3d(0.1, 0.0, 0.0);
    arc::WrenchCommand command;
    ASSERT_TRUE(mpc.solve(state, sequence, command));
    EXPECT_TRUE(command.force.allFinite());
    EXPECT_TRUE(command.joint.allFinite());
}

TEST(FullyActTest, DisturbanceEstimateReducesThrustDemand) {
    arc::FullyAct mpc(makeConfig());
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d::Zero();
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d::Zero();

    const arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::Pose ee = kinematics.forwardKinematics(state, false);
    arc::MpcReference reference;
    reference.eePose = ee;
    reference.joint = state.jointPosition;
    reference.basePosition = state.position;

    arc::WrenchEstimate estimate;
    estimate.valid = true;
    estimate.forceWorld = arc::Vec3d(0.0, 0.0, -0.5 * 4.4069 * 9.81);
    mpc.setDisturbanceEstimate(estimate);

    arc::WrenchCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, command));
    EXPECT_NEAR(command.force.z(), 1.5 * 4.4069 * 9.81, 4.0);
}

TEST(FullyActTest, ArmReactionTorqueChangesCommandTorque) {
    arc::FullyAct mpc(makeConfig());
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d::Zero();
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d::Zero();

    const arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::Pose ee = kinematics.forwardKinematics(state, false);
    arc::MpcReference reference;
    reference.eePose = ee;
    reference.joint = state.jointPosition;
    reference.basePosition = state.position;

    arc::WrenchCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, command));
    const double nominalTorque = command.torque.x();

    mpc.setArmReactionTorque(arc::Vec3d(0.5, 0.0, 0.0));
    ASSERT_TRUE(mpc.solve(state, reference, command));
    EXPECT_LT(command.torque.x(), nominalTorque - 0.05);
}

TEST(FullyActTest, GravityParameterChangesHoverThrust) {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    config.robot.gravity = arc::Vec3d(0.0, 0.0, -5.0);
    arc::FullyAct mpc(config);
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d::Zero();
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d::Zero();

    const arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::Pose ee = kinematics.forwardKinematics(state, false);
    arc::MpcReference reference;
    reference.eePose = ee;
    reference.joint = state.jointPosition;
    reference.basePosition = state.position;

    arc::WrenchCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, command));
    EXPECT_NEAR(command.force.z(), 4.4069 * 5.0, 3.0);
}

TEST(FullyActTest, ResetClearsSolver) {
    arc::FullyAct mpc(makeConfig());
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }
    mpc.reset();
    EXPECT_TRUE(mpc.initialized());
    EXPECT_EQ(mpc.lastStatus(), 0);
}

TEST(FullyActTest, ModelErrorForceChangesThrust) {
    arc::FullyAct mpc(makeConfig());
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d::Zero();
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d::Zero();

    const arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::Pose ee = kinematics.forwardKinematics(state, false);
    arc::MpcReference reference;
    reference.eePose = ee;
    reference.joint = state.jointPosition;
    reference.basePosition = state.position;

    arc::WrenchCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, command));
    const double nominalThrust = command.force.z();

    mpc.setModelErrorWrench(arc::Vec3d(0.0, 0.0, 8.0), arc::Vec3d::Zero());
    ASSERT_TRUE(mpc.solve(state, reference, command));
    EXPECT_LT(command.force.z(), nominalThrust - 2.0);

    mpc.setModelErrorWrench(arc::Vec3d(0.0, 0.0, -8.0), arc::Vec3d::Zero());
    ASSERT_TRUE(mpc.solve(state, reference, command));
    EXPECT_GT(command.force.z(), nominalThrust + 2.0);
}

TEST(FullyActTest, PredictsBasePoseForIntegralTerm) {
    arc::FullyAct mpc(makeConfig());
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d::Zero();

    const arc::ManipulationConfig config = makeConfig();
    const arc::RobotModel kinematics(config.robot.descriptionFile);
    const arc::WholeBodyParameters home = kinematics.wholeBodyParameters(
        config.robot.arm.homeJoint, 0.0);
    const arc::Pose ee = kinematics.forwardKinematics(state, false);
    arc::MpcReference reference;
    reference.eePose = ee;
    reference.joint = state.jointPosition;
    reference.basePosition = state.position;

    arc::Vec3d predictedPosition;
    Eigen::Quaterniond predictedOrientation;
    EXPECT_FALSE(mpc.samplePredictedComPose(0.0, predictedPosition, predictedOrientation));

    arc::WrenchCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, command));
    ASSERT_TRUE(mpc.samplePredictedComPose(0.0, predictedPosition, predictedOrientation));
    const arc::Vec3d expectedCom = state.position + state.orientation * home.com;
    EXPECT_TRUE(predictedPosition.isApprox(expectedCom, 1e-6));
    EXPECT_TRUE(predictedOrientation.isApprox(state.orientation, 1e-6));
    ASSERT_TRUE(mpc.samplePredictedComPose(mpc.nodeTimes()[1], predictedPosition, predictedOrientation));
    EXPECT_TRUE(predictedPosition.allFinite());
    EXPECT_NEAR(predictedOrientation.norm(), 1.0, 1e-9);
    EXPECT_FALSE(mpc.samplePredictedComPose(-0.1, predictedPosition, predictedOrientation));
    EXPECT_FALSE(mpc.samplePredictedComPose(mpc.nodeTimes()[arc::kMpcHorizon] + 0.1, predictedPosition, predictedOrientation));

    mpc.reset();
    EXPECT_FALSE(mpc.samplePredictedComPose(0.0, predictedPosition, predictedOrientation));
}

TEST(FullyActTest, RotorThrustConstraintFromUrdf) {
    arc::ManipulationConfig config;
    config.robot.descriptionFile = arc_test::urdfPath();
    arc::FullyAct mpc(config);
    if (!mpc.initialize()) {
        GTEST_SKIP() << "acados solver is not available";
    }

    arc::UamState state;
    state.position = arc::Vec3d(0.0, 0.0, 1.0);
    state.orientation = Eigen::Quaterniond::Identity();
    state.jointPosition = arc::Vec4d::Zero();

    const arc::RobotModel kinematics(arc_test::urdfPath());
    const arc::WholeBodyParameters body = kinematics.wholeBodyParameters(state.jointPosition, 0.0);
    mpc.setModelParameters(body.mass, body.com, body.inertia);
    arc::MpcReference reference;
    reference.eePose = kinematics.forwardKinematics(state, false);
    reference.joint = state.jointPosition;
    reference.basePosition = state.position;

    arc::WrenchEstimate estimate;
    estimate.valid = true;
    estimate.torqueBody = arc::Vec3d(8.0, 0.0, 0.0);
    mpc.setDisturbanceEstimate(estimate);

    arc::WrenchCommand command;
    ASSERT_TRUE(mpc.solve(state, reference, command));
    const arc::Vec3d com = body.com;
    arc::Vec6d wrench = arc::Vec6d::Zero();
    wrench.head<3>() = state.orientation.conjugate() * command.force;
    wrench.tail<3>() = command.torque;
    arc::Vec4d thrusts = arc::Vec4d::Zero();
    ASSERT_TRUE(kinematics.rotorThrusts(wrench, com, thrusts));
    for (int i = 0; i < 4; ++ i) {
        EXPECT_GE(thrusts[i], -1e-4);
        EXPECT_LE(thrusts[i], kinematics.rotors()[static_cast<size_t>(i)].maxThrust + 1e-4);
    }
}

} // namespace
