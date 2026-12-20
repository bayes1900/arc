#include <base/iarc.h>
#include <gtest/gtest.h>

#include <manipulation/control/verifier.h>

namespace {

arc::ObjectVerifier makeVerifier() {
    return arc::ObjectVerifier(arc::GripperConfig(), arc::VerifyConfig());
}

arc::ObjectVerifierInput makeInput(double now, double targetZ) {
    arc::ObjectVerifierInput input;
    input.now = now;
    input.targetValid = true;
    input.gripperPosition = 0.0;
    input.targetPose = arc::misc::poseFromXyzRpy(
        arc::Vec3d(0.7, -0.01, targetZ), 0.0, 0.0, 0.0);
    return input;
}

TEST(ObjectVerifierTest, ObjectRisingIsSecured) {
    arc::ObjectVerifier verifier = makeVerifier();
    for (int i = 0; i < 20; ++ i) {
        const double t = 0.05 * i;
        verifier.update(makeInput(t, 0.5 * t));
    }
    EXPECT_TRUE(verifier.secured());
}

TEST(ObjectVerifierTest, ObjectStayingStillIsNotSecured) {
    arc::ObjectVerifier verifier = makeVerifier();
    for (int i = 0; i < 10; ++ i) {
        verifier.update(makeInput(0.05 * i, 0.2));
    }
    EXPECT_FALSE(verifier.secured());
}

TEST(ObjectVerifierTest, OpenGripperResets) {
    arc::ObjectVerifier verifier = makeVerifier();
    arc::ObjectVerifierInput input = makeInput(0.0, 0.2);
    input.gripperPosition = 0.06;
    EXPECT_FALSE(verifier.update(input));
    EXPECT_FALSE(verifier.secured());
}

TEST(ObjectVerifierTest, InvalidTargetResets) {
    arc::ObjectVerifier verifier = makeVerifier();
    verifier.update(makeInput(0.0, 0.0));
    for (int i = 1; i <= 16; ++ i) {
        verifier.update(makeInput(0.05 * i, 0.5 * 0.05 * i));
    }
    ASSERT_TRUE(verifier.secured());

    arc::ObjectVerifierInput invalid = makeInput(0.3, 0.1);
    invalid.targetValid = false;
    EXPECT_FALSE(verifier.update(invalid));
    EXPECT_FALSE(verifier.secured());

    arc::ObjectVerifierInput recovered = makeInput(0.35, 0.1);
    EXPECT_FALSE(verifier.update(recovered));
    recovered.now = 0.4;
    recovered.targetPose.translation().z() = 0.12;
    EXPECT_FALSE(verifier.update(recovered));
}

TEST(ObjectVerifierTest, TimeRegressionResetsRiseTimer) {
    arc::ObjectVerifier verifier = makeVerifier();
    for (int i = 0; i <= 12; ++ i) {
        verifier.update(makeInput(0.05 * i, 0.1 + 0.02 * i));
    }
    arc::ObjectVerifierInput regression = makeInput(0.1, 0.34);
    EXPECT_FALSE(verifier.update(regression));
    EXPECT_FALSE(verifier.secured());
    EXPECT_FALSE(verifier.update(makeInput(0.15, 0.34)));
}

} // namespace
