#include <gtest/gtest.h>

#include <manipulation/wrench/mhe.h>

#include "test_urdf.h"

namespace {

arc::WrenchMeasurement makeMeasurement(const arc::Vec3d& force) {
    arc::WrenchMeasurement measurement;
    measurement.forceWorld = force;
    measurement.angularVelocity.setZero();
    measurement.jointPosition = arc::Vec4d(0.0, 1.4, 1.3, 1.4);
    measurement.jointVelocity.setZero();
    measurement.valid = true;
    return measurement;
}

const arc::RobotModel& makeRobot() {
    static const arc::RobotModel robot(arc_test::urdfPath());
    return robot;
}

arc::MheWrenchEstimator makeEstimator(const arc::WrenchConfig& wrench=arc::WrenchConfig()) {
    return arc::MheWrenchEstimator(wrench, makeRobot());
}

} // namespace

TEST(MheWrenchEstimatorTest, InitializesSolver) {
    arc::MheWrenchEstimator estimator(arc::WrenchConfig(), makeRobot());
    ASSERT_TRUE(estimator.initialize());
    EXPECT_TRUE(estimator.initialized());
    EXPECT_TRUE(estimator.healthy());
    EXPECT_EQ(estimator.lastStatus(), 0);
}

TEST(MheWrenchEstimatorTest, ConstantForceConverges) {
    arc::MheWrenchEstimator estimator = makeEstimator();
    if (!estimator.initialize()) {
        GTEST_SKIP() << "acados wrench MHE solver is not available";
    }
    const arc::Vec3d force(1.0, -0.5, 0.25);
    arc::WrenchEstimate estimate;
    for (int i = 0; i < 40; ++ i) {
        estimate = estimator.update(
            makeMeasurement(force), arc::Vec3d::Zero(), arc::Vec4d::Zero(),
            arc::Vec3d::Zero(), 0.01);
    }
    ASSERT_TRUE(estimate.valid);
    EXPECT_TRUE(estimate.forceWorld.allFinite());
    EXPECT_NEAR(estimate.forceWorld.x(), force.x(), 0.25);
    EXPECT_NEAR(estimate.forceWorld.y(), force.y(), 0.25);
    EXPECT_NEAR(estimate.forceWorld.z(), force.z(), 0.25);
    EXPECT_GE(estimator.solveTimeMs(), 0.0);
}

TEST(MheWrenchEstimatorTest, GravityCompensatedArmStaysStable) {
    const arc::Vec3d gravity(0.0, 0.0, -9.81);
    arc::MheWrenchEstimator estimator = makeEstimator();
    if (!estimator.initialize()) {
        GTEST_SKIP() << "acados wrench MHE solver is not available";
    }
    arc::WrenchEstimate estimate;
    for (int i = 0; i < 40; ++ i) {
        estimate = estimator.update(
            makeMeasurement(arc::Vec3d(0.5, 0.0, 0.0)), arc::Vec3d::Zero(),
            arc::Vec4d::Zero(), gravity, 0.01);
    }
    ASSERT_TRUE(estimate.valid);
    EXPECT_TRUE(estimate.forceWorld.allFinite());
    EXPECT_NEAR(estimate.forceWorld.x(), 0.5, 0.5);
    EXPECT_LT(estimate.torqueBody.norm(), 0.2);
}

TEST(MheWrenchEstimatorTest, CovarianceAdaptationReducesForceVariance) {
    arc::WrenchConfig wrench;
    wrench.mhe.covarianceAdaptive = true;
    wrench.mhe.processForceStd = 0.01;
    wrench.mhe.measurementForceStd = 0.05;
    arc::MheWrenchEstimator estimator = makeEstimator(wrench);
    if (!estimator.initialize()) {
        GTEST_SKIP() << "acados wrench MHE solver is not available";
    }
    for (int i = 0; i < 40; ++ i) {
        estimator.update(
            makeMeasurement(arc::Vec3d(1.0, 0.0, 0.0)), arc::Vec3d::Zero(),
            arc::Vec4d::Zero(), arc::Vec3d::Zero(), 0.01);
    }
    EXPECT_TRUE(estimator.covariance().allFinite());
    EXPECT_LT(estimator.covariance()(3, 3), wrench.mhe.initialForceVariance);
    EXPECT_GT(estimator.covariance()(3, 3), 0.0);
}

TEST(MheWrenchEstimatorTest, FixedArrivalCostStaysHealthy) {
    arc::WrenchConfig wrench;
    wrench.mhe.covarianceAdaptive = false;
    arc::MheWrenchEstimator estimator = makeEstimator(wrench);
    if (!estimator.initialize()) {
        GTEST_SKIP() << "acados wrench MHE solver is not available";
    }
    for (int i = 0; i < 20; ++ i) {
        const arc::WrenchEstimate estimate = estimator.update(
            makeMeasurement(arc::Vec3d(0.5, 0.0, 0.0)), arc::Vec3d::Zero(),
            arc::Vec4d::Zero(), arc::Vec3d::Zero(), 0.01);
        EXPECT_TRUE(estimate.valid);
    }
    EXPECT_TRUE(estimator.healthy());
}

TEST(MheWrenchEstimatorTest, StepForceIsTracked) {
    arc::MheWrenchEstimator estimator = makeEstimator();
    if (!estimator.initialize()) {
        GTEST_SKIP() << "acados wrench MHE solver is not available";
    }
    arc::WrenchEstimate estimate;
    for (int i = 0; i < 60; ++ i) {
        const double force = i < 20 ? 0.0 : 2.0;
        estimate = estimator.update(
            makeMeasurement(arc::Vec3d(force, 0.0, 0.0)), arc::Vec3d::Zero(),
            arc::Vec4d::Zero(), arc::Vec3d::Zero(), 0.01);
    }
    ASSERT_TRUE(estimate.valid);
    EXPECT_NEAR(estimate.forceWorld.x(), 2.0, 0.5);
}

TEST(MheWrenchEstimatorTest, ExternalTorqueIsTracked) {
    arc::MheWrenchEstimator estimator = makeEstimator();
    const arc::Vec4d joint(0.0, 1.4, 1.3, 1.4);
    const arc::WholeBodyParameters body = makeRobot().wholeBodyParameters(joint, 0.0);
    estimator.setModelParameters(body.com, body.inertia, 0.0);
    if (!estimator.initialize()) {
        GTEST_SKIP() << "acados wrench MHE solver is not available";
    }
    const arc::Vec3d torque(0.2, 0.0, 0.0);
    const arc::Vec3d inertia = body.inertia.diagonal();
    arc::Vec3d angularVelocity = arc::Vec3d::Zero();
    arc::WrenchEstimate estimate;
    for (int i = 0; i < 60; ++ i) {
        arc::WrenchMeasurement measurement = makeMeasurement(arc::Vec3d::Zero());
        measurement.angularVelocity = angularVelocity;
        estimate = estimator.update(
            measurement, arc::Vec3d::Zero(), arc::Vec4d::Zero(),
            arc::Vec3d::Zero(), 0.01);
        angularVelocity += torque.cwiseQuotient(inertia) * 0.01;
    }
    ASSERT_TRUE(estimate.valid);
    EXPECT_NEAR(estimate.torqueBody.x(), torque.x(), 0.1);
}

TEST(MheWrenchEstimatorTest, ModelUpdateDoesNotResetWindow) {
    arc::WrenchConfig wrench;
    wrench.mhe.covarianceAdaptive = true;
    arc::MheWrenchEstimator estimator = makeEstimator(wrench);
    if (!estimator.initialize()) {
        GTEST_SKIP() << "acados wrench MHE solver is not available";
    }
    for (int i = 0; i < 10; ++ i) {
        estimator.update(
            makeMeasurement(arc::Vec3d(1.0, 0.0, 0.0)), arc::Vec3d::Zero(),
            arc::Vec4d::Zero(), arc::Vec3d::Zero(), 0.01);
    }
    const auto covariance = estimator.covariance();
    EXPECT_TRUE(covariance.allFinite());
    const arc::Vec4d joint(0.0, 1.4, 1.3, 1.4);
    const arc::WholeBodyParameters body = makeRobot().wholeBodyParameters(joint, 0.0);
    const arc::Mat3d scaledInertia = body.inertia * 1.1;
    estimator.setModelParameters(body.com + arc::Vec3d(0.01, 0.0, 0.0),
        scaledInertia, 0.0);
    EXPECT_TRUE(estimator.covariance().isApprox(covariance, 1e-12));
}

TEST(MheWrenchEstimatorTest, RejectsInvalidMeasurement) {
    arc::MheWrenchEstimator estimator(arc::WrenchConfig(), makeRobot());
    ASSERT_TRUE(estimator.initialize());
    arc::WrenchMeasurement measurement = makeMeasurement(arc::Vec3d::Zero());
    measurement.valid = false;
    const arc::WrenchEstimate estimate = estimator.update(
        measurement, arc::Vec3d::Zero(), arc::Vec4d::Zero(),
        arc::Vec3d(0.0, 0.0, -9.81), 0.01);
    EXPECT_FALSE(estimate.valid);
    EXPECT_EQ(estimator.consecutiveFailures(), 1);
}

TEST(MheWrenchEstimatorTest, ResetClearsWindow) {
    arc::MheWrenchEstimator estimator = makeEstimator();
    if (!estimator.initialize()) {
        GTEST_SKIP() << "acados wrench MHE solver is not available";
    }
    estimator.update(
        makeMeasurement(arc::Vec3d(1.0, 0.0, 0.0)), arc::Vec3d::Zero(),
        arc::Vec4d::Zero(), arc::Vec3d::Zero(), 0.01);
    estimator.reset();
    EXPECT_TRUE(estimator.healthy());
    EXPECT_EQ(estimator.consecutiveFailures(), 0);
    EXPECT_DOUBLE_EQ(estimator.solveTimeMs(), 0.0);
}