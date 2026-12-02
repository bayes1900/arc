#include <gtest/gtest.h>

#include <grasp/core/graspgeometry.h>
#include <grasp/mission/graspverifier.h>

namespace {

arc::GraspVerifierInput makeInput(double now, double targetZ) {
    arc::GraspVerifierInput input;
    input.now = now;
    input.targetValid = true;
    input.gripperPosition = 0.0;
    input.targetPose = arc::poseFromXyzRpy(
        arc::Vec3d(0.7, -0.01, targetZ), 0.0, 0.0, 0.0);
    return input;
}

TEST(GraspVerifierTest, ObjectRisingIsSecured) {
    arc::GraspVerifier verifier;
    for (int i = 0; i < 10; ++ i) {
        const double t = 0.05 * i;
        verifier.update(makeInput(t, 0.1 * t));
    }
    EXPECT_TRUE(verifier.secured());
}

TEST(GraspVerifierTest, ObjectStayingStillIsNotSecured) {
    arc::GraspVerifier verifier;
    for (int i = 0; i < 10; ++ i) {
        verifier.update(makeInput(0.05 * i, 0.2));
    }
    EXPECT_FALSE(verifier.secured());
}

TEST(GraspVerifierTest, OpenGripperResets) {
    arc::GraspVerifier verifier;
    arc::GraspVerifierInput input = makeInput(0.0, 0.2);
    input.gripperPosition = 0.06;
    EXPECT_FALSE(verifier.update(input));
    EXPECT_FALSE(verifier.secured());
}

TEST(GraspVerifierTest, InvalidTargetResets) {
    arc::GraspVerifier verifier;
    verifier.update(makeInput(0.0, 0.0));
    verifier.update(makeInput(0.25, 0.1));
    ASSERT_TRUE(verifier.secured());

    arc::GraspVerifierInput invalid = makeInput(0.3, 0.1);
    invalid.targetValid = false;
    EXPECT_FALSE(verifier.update(invalid));
    EXPECT_FALSE(verifier.secured());
}

} // namespace
