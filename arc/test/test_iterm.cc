#include <base/iarc.h>
#include <gtest/gtest.h>

#include <manipulation/wrench/iterm.h>

namespace {

arc::MpcIntegralConfig enabledConfig() {
    arc::MpcIntegralConfig config;
    config.forceGain = arc::Vec3d::Constant(2.0);
    config.torqueGain = arc::Vec3d::Constant(1.0);
    config.forceLimit = arc::Vec3d::Constant(100.0);
    config.torqueLimit = arc::Vec3d::Constant(100.0);
    return config;
}

TEST(WrenchIntegralTermTest, ZeroGainProducesZeroOutput) {
    arc::MpcIntegralConfig config = enabledConfig();
    config.forceGain = arc::Vec3d::Zero();
    config.torqueGain = arc::Vec3d::Zero();
    arc::WrenchIntegralTerm iterm(config);
    iterm.update(arc::Vec3d::Zero(), Eigen::Quaterniond::Identity(),
        arc::Vec3d(1.0, -2.0, 0.5), Eigen::Quaterniond(Eigen::AngleAxisd(0.2, arc::Vec3d::UnitZ())), 0.01);
    EXPECT_TRUE(iterm.forceWorld().isApprox(arc::Vec3d::Zero(), 1e-12));
    EXPECT_TRUE(iterm.torqueBody().isApprox(arc::Vec3d::Zero(), 1e-12));
}

TEST(WrenchIntegralTermTest, PositionErrorUsesTrapezoidalIntegration) {
    arc::MpcIntegralConfig config = enabledConfig();
    config.torqueGain = arc::Vec3d::Zero();
    arc::WrenchIntegralTerm iterm(config);
    const arc::Vec3d target = arc::Vec3d::Zero();
    const arc::Vec3d position(1.0, -2.0, 0.5);
    const Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    iterm.update(target, orientation, position, orientation, 0.1);
    EXPECT_TRUE(iterm.forceWorld().isApprox(arc::Vec3d(0.1, -0.2, 0.05), 1e-12));
    iterm.update(target, orientation, position, orientation, 0.1);
    EXPECT_TRUE(iterm.forceWorld().isApprox(arc::Vec3d(0.3, -0.6, 0.15), 1e-12));
}

TEST(WrenchIntegralTermTest, QuaternionErrorUsesReferenceBodyFrameAndCanonicalSign) {
    arc::MpcIntegralConfig config = enabledConfig();
    config.forceGain = arc::Vec3d::Zero();
    const Eigen::Quaterniond target(Eigen::AngleAxisd(1.2, arc::Vec3d::UnitZ()));
    const Eigen::Quaterniond bodyDelta(Eigen::AngleAxisd(0.1, arc::Vec3d::UnitX()));
    const Eigen::Quaterniond current = target * bodyDelta;
    const arc::Vec3d expected = 0.5 * 0.1 * bodyDelta.vec();

    arc::WrenchIntegralTerm iterm(config);
    iterm.update(arc::Vec3d::Zero(), target, arc::Vec3d::Zero(), current, 0.1);
    EXPECT_TRUE(iterm.torqueBody().isApprox(expected, 1e-9));

    Eigen::Quaterniond flipped = current;
    flipped.coeffs() *= -1.0;
    iterm.reset();
    iterm.update(arc::Vec3d::Zero(), target, arc::Vec3d::Zero(), flipped, 0.1);
    EXPECT_TRUE(iterm.torqueBody().isApprox(expected, 1e-9));

    const Eigen::Quaterniond negativeCurrent = target * Eigen::Quaterniond(Eigen::AngleAxisd(-0.1, arc::Vec3d::UnitX()));
    iterm.reset();
    iterm.update(arc::Vec3d::Zero(), target, arc::Vec3d::Zero(), negativeCurrent, 0.1);
    EXPECT_LT(iterm.torqueBody().x(), 0.0);
    EXPECT_NEAR(iterm.torqueBody().y(), 0.0, 1e-12);
    EXPECT_NEAR(iterm.torqueBody().z(), 0.0, 1e-12);
}

TEST(WrenchIntegralTermTest, LimitsAndAntiWindupClampIntegral) {
    arc::MpcIntegralConfig config = enabledConfig();
    config.forceLimit = arc::Vec3d(0.5, 1.0, 2.0);
    config.torqueGain = arc::Vec3d::Zero();
    arc::WrenchIntegralTerm iterm(config);
    const arc::Vec3d position(1.0, 1.0, 1.0);
    for (int step = 0; step < 15; ++ step) {
        iterm.update(arc::Vec3d::Zero(), Eigen::Quaterniond::Identity(),
            position, Eigen::Quaterniond::Identity(), 0.1);
    }
    EXPECT_TRUE(iterm.forceWorld().isApprox(arc::Vec3d(0.5, 1.0, 2.0), 1e-12));
    for (int step = 0; step < 2; ++ step) {
        iterm.update(arc::Vec3d::Zero(), Eigen::Quaterniond::Identity(),
            -position, Eigen::Quaterniond::Identity(), 0.1);
    }
    EXPECT_TRUE(iterm.forceWorld().isApprox(arc::Vec3d(0.3, 0.8, 1.8), 1e-12));
}

TEST(WrenchIntegralTermTest, ResetClearsIntegralAndLastError) {
    arc::MpcIntegralConfig config = enabledConfig();
    config.torqueGain = arc::Vec3d::Zero();
    arc::WrenchIntegralTerm iterm(config);
    iterm.update(arc::Vec3d::Zero(), Eigen::Quaterniond::Identity(),
        arc::Vec3d(1.0, 0.0, 0.0), Eigen::Quaterniond::Identity(), 0.1);
    EXPECT_GT(iterm.forceWorld().x(), 0.0);
    iterm.reset();
    EXPECT_TRUE(iterm.forceWorld().isApprox(arc::Vec3d::Zero(), 1e-12));
    EXPECT_TRUE(iterm.torqueBody().isApprox(arc::Vec3d::Zero(), 1e-12));
    iterm.update(arc::Vec3d::Zero(), Eigen::Quaterniond::Identity(),
        arc::Vec3d::Zero(), Eigen::Quaterniond::Identity(), 0.1);
    EXPECT_TRUE(iterm.forceWorld().isApprox(arc::Vec3d::Zero(), 1e-12));
}

TEST(WrenchIntegralTermTest, ChangeITermAddsOffsetToIntegral) {
    arc::MpcIntegralConfig config = enabledConfig();
    arc::WrenchIntegralTerm iterm(config);
    iterm.changeITerm(arc::Vec3d(1.0, 0.0, 0.0), arc::Vec3d(0.5, 0.0, 0.0));
    iterm.update(arc::Vec3d::Zero(), Eigen::Quaterniond::Identity(), arc::Vec3d::Zero(), Eigen::Quaterniond::Identity(), 0.01);
    EXPECT_NEAR(iterm.forceWorld().x(), 1.0, 1e-12);
    EXPECT_NEAR(iterm.torqueBody().x(), 0.5, 1e-12);
}

TEST(WrenchIntegralTermTest, SkipsNonFiniteInput) {
    arc::WrenchIntegralTerm iterm(enabledConfig());
    const double nan = std::numeric_limits<double>::quiet_NaN();
    iterm.update(arc::Vec3d::Zero(), Eigen::Quaterniond::Identity(),
        arc::Vec3d(nan, 0.0, 0.0), Eigen::Quaterniond::Identity(), 0.1);
    EXPECT_TRUE(iterm.forceWorld().isApprox(arc::Vec3d::Zero(), 1e-12));
    iterm.update(arc::Vec3d::Zero(), Eigen::Quaterniond::Identity(),
        arc::Vec3d(1.0, 0.0, 0.0), Eigen::Quaterniond::Identity(), 0.1);
    EXPECT_TRUE(iterm.forceWorld().allFinite());
    EXPECT_GT(iterm.forceWorld().x(), 0.0);
}

} // namespace
