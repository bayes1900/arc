#include <base/iarc.h>
#include <gtest/gtest.h>

#include <manipulation/core/tracker.h>

namespace {

arc::TrackerConfig trackerConfig() {
    return arc::TrackerConfig();
}

arc::TargetTracker makeTracker() {
    return arc::TargetTracker(trackerConfig(), 0.15);
}

arc::TaskTarget makeTarget(double stamp, const arc::Vec3d& position, double yaw=0.0) {
    arc::TaskTarget target;
    target.stamp = stamp;
    target.pose.translation() = position;
    target.pose.linear() = arc::misc::rotationFromRpy(0.0, 0.0, yaw);
    target.age = 0.01;
    target.valid = true;
    return target;
}

TEST(TargetTrackerTest, TracksStaticTarget) {
    arc::TargetTracker tracker = makeTracker();
    for (int i = 0; i < 20; ++ i) {
        const arc::TaskTarget target = makeTarget(0.05 * i, arc::Vec3d(1.0, 0.2, 0.5));
        EXPECT_TRUE(tracker.update(target, 0.05 * i + 0.01));
    }

    EXPECT_TRUE(tracker.tracking());
    EXPECT_TRUE(tracker.target().valid);
    EXPECT_NEAR(tracker.target().pose.translation().x(), 1.0, 1e-3);
    EXPECT_NEAR(tracker.target().pose.translation().y(), 0.2, 1e-3);
    EXPECT_NEAR(tracker.target().pose.translation().z(), 0.5, 1e-3);
}

TEST(TargetTrackerTest, RejectsPositionOutlier) {
    arc::TargetTracker tracker = makeTracker();
    for (int i = 0; i < 10; ++ i) {
        tracker.update(makeTarget(0.05 * i, arc::Vec3d(1.0, 0.2, 0.5)), 0.05 * i + 0.01);
    }
    const arc::Vec3d before = tracker.target().pose.translation();

    const arc::TaskTarget outlier = makeTarget(0.55, arc::Vec3d(3.0, 0.2, 0.5));
    EXPECT_FALSE(tracker.update(outlier, 0.56));
    EXPECT_TRUE(tracker.tracking());
    EXPECT_LT((tracker.target().pose.translation() - before).norm(), 1e-9);
}

TEST(TargetTrackerTest, LosesTargetAfterInvalidFrames) {
    arc::TargetTracker tracker = makeTracker();
    for (int i = 0; i < 10; ++ i) {
        tracker.update(makeTarget(0.05 * i, arc::Vec3d(1.0, 0.2, 0.5)), 0.05 * i + 0.01);
    }

    arc::TaskTarget invalid = makeTarget(0.55, arc::Vec3d(1.0, 0.2, 0.5));
    invalid.valid = false;
    EXPECT_FALSE(tracker.update(invalid, 0.56));
    EXPECT_FALSE(tracker.update(invalid, 0.61));
    EXPECT_FALSE(tracker.update(invalid, 0.66));
    EXPECT_FALSE(tracker.tracking());
}

TEST(TargetTrackerTest, PredictsConstantVelocity) {
    arc::TargetTracker tracker = makeTracker();
    for (int i = 0; i < 20; ++ i) {
        tracker.update(makeTarget(0.05 * i, arc::Vec3d(0.05 * i, 0.0, 0.5)), 0.05 * i + 0.01);
    }

    arc::TaskTarget predicted;
    ASSERT_TRUE(tracker.predicted(1.05, predicted));
    EXPECT_GT(predicted.pose.translation().x(), tracker.target().pose.translation().x());
    EXPECT_NEAR(predicted.pose.translation().y(), 0.0, 1e-6);
    EXPECT_NEAR(predicted.pose.translation().z(), 0.5, 1e-6);
}

TEST(TargetTrackerTest, RejectsStaleAndFutureMeasurements) {
    arc::TargetTracker tracker = makeTracker();
    arc::TaskTarget stale = makeTarget(100.0, arc::Vec3d(1.0, 0.2, 0.5));
    stale.age = 0.29;
    EXPECT_FALSE(tracker.update(stale, 100.0));
    EXPECT_FALSE(tracker.tracking());

    arc::TaskTarget future = makeTarget(2.0, arc::Vec3d(1.0, 0.2, 0.5));
    EXPECT_FALSE(tracker.update(future, 1.0));
    EXPECT_FALSE(tracker.tracking());

    arc::TaskTarget negative = makeTarget(1.0, arc::Vec3d(1.0, 0.2, 0.5));
    negative.age = -0.01;
    EXPECT_FALSE(tracker.update(negative, 1.01));
}

TEST(TargetTrackerTest, IgnoresDuplicateStamp) {
    arc::TargetTracker tracker = makeTracker();
    const arc::TaskTarget target = makeTarget(0.0, arc::Vec3d(1.0, 0.2, 0.5));
    ASSERT_TRUE(tracker.update(target, 0.01));
    const arc::TaskTarget before = tracker.target();

    EXPECT_FALSE(tracker.update(target, 0.02));
    EXPECT_DOUBLE_EQ(tracker.target().stamp, before.stamp);
    EXPECT_LT((tracker.target().pose.translation() - before.pose.translation()).norm(), 1e-12);
}

TEST(TargetTrackerTest, ResetsVelocityAfterLongGap) {
    arc::TargetTracker tracker = makeTracker();
    for (int i = 0; i < 20; ++ i) {
        tracker.update(makeTarget(0.05 * i, arc::Vec3d(0.05 * i, 0.0, 0.5)), 0.05 * i + 0.01);
    }
    ASSERT_GT(tracker.target().linearVelocity.norm(), 0.1);

    const arc::TaskTarget target = makeTarget(2.0, arc::Vec3d(2.0, 0.0, 0.5));
    EXPECT_TRUE(tracker.update(target, 2.01));
    EXPECT_NEAR(tracker.target().pose.translation().x(), 2.0, 1e-9);
    EXPECT_NEAR(tracker.target().linearVelocity.norm(), 0.0, 1e-9);
    EXPECT_NEAR(tracker.target().angularVelocity.norm(), 0.0, 1e-9);
}

TEST(TargetTrackerTest, EstimatesConstantAngularVelocity) {
    arc::TargetTracker tracker = makeTracker();
    for (int i = 0; i < 80; ++ i) {
        tracker.update(makeTarget(0.05 * i, arc::Vec3d(1.0, 0.2, 0.5), 0.05 * i), 0.05 * i + 0.01);
    }
    EXPECT_NEAR(tracker.target().angularVelocity.z(), 1.0, 0.05);
}

TEST(TargetTrackerTest, ClampsInitialVelocity) {
    arc::TargetTracker tracker = makeTracker();
    arc::TaskTarget target = makeTarget(0.0, arc::Vec3d(1.0, 0.2, 0.5));
    target.linearVelocity = arc::Vec3d(100.0, 0.0, 0.0);
    ASSERT_TRUE(tracker.update(target, 0.01));
    EXPECT_LE(tracker.target().linearVelocity.norm(), trackerConfig().maxLinearVelocity + 1e-9);
    arc::TaskTarget predicted;
    ASSERT_TRUE(tracker.predicted(0.06, predicted));
    EXPECT_NEAR(predicted.pose.translation().x(), tracker.target().pose.translation().x(), 0.1);
}

TEST(TargetTrackerTest, FiltersOrientation) {
    arc::TargetTracker tracker = makeTracker();
    for (int i = 0; i < 20; ++ i) {
        tracker.update(makeTarget(0.05 * i, arc::Vec3d(1.0, 0.2, 0.5), 0.02 * i), 0.05 * i + 0.01);
    }

    const Eigen::Quaterniond orientation(tracker.target().pose.linear());
    const double yaw = std::atan2(
        2.0 * (orientation.w() * orientation.z() + orientation.x() * orientation.y()),
        1.0 - 2.0 * (orientation.y() * orientation.y() + orientation.z() * orientation.z()));
    EXPECT_GT(yaw, 0.0);
    EXPECT_LT(yaw, 0.4);
}

} // namespace
