#include <gtest/gtest.h>

#include <manipulation/wrench/actuator.h>

TEST(ActuatorWrenchSourceTest, BufferedSourceRoundTripsSample) {
    arc::BufferedActuatorWrenchSource source;
    EXPECT_FALSE(source.sample().valid);
    EXPECT_FALSE(source.fresh(1.0, 0.1));

    arc::ActuatorWrenchSample sample;
    sample.forceWorld = arc::Vec3d(1.0, 2.0, 3.0);
    sample.torqueBody = arc::Vec3d(0.1, 0.2, 0.3);
    sample.stamp = 0.5;
    sample.valid = true;
    source.update(sample);

    const arc::ActuatorWrenchSample stored = source.sample();
    EXPECT_TRUE(stored.valid);
    EXPECT_TRUE(stored.forceWorld.isApprox(sample.forceWorld));
    EXPECT_TRUE(stored.torqueBody.isApprox(sample.torqueBody));
    EXPECT_DOUBLE_EQ(stored.stamp, 0.5);
    EXPECT_TRUE(source.fresh(0.55, 0.1));
    EXPECT_FALSE(source.fresh(0.7, 0.1));
    EXPECT_FALSE(source.fresh(0.4, 0.1));
    arc::ActuatorWrenchSample freshSample;
    EXPECT_TRUE(source.freshSample(0.55, 0.1, freshSample));
    EXPECT_TRUE(freshSample.forceWorld.isApprox(sample.forceWorld));
    EXPECT_FALSE(source.freshSample(0.7, 0.1, freshSample));
}

TEST(ActuatorWrenchSourceTest, ResetClearsSample) {
    arc::BufferedActuatorWrenchSource source;
    arc::ActuatorWrenchSample sample;
    sample.valid = true;
    sample.stamp = 1.0;
    source.update(sample);
    source.reset();
    EXPECT_FALSE(source.sample().valid);
    EXPECT_FALSE(source.fresh(1.0, 0.1));
}