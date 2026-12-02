#include <gtest/gtest.h>

#include <grasp/mission/graspmission.h>

namespace {

arc::GraspMissionInput validInput(double now) {
    arc::GraspMissionInput input;
    input.now = now;
    input.targetValid = true;
    input.targetAge = 0.01;
    return input;
}

TEST(GraspMissionTest, FullPickPlaceSequence) {
    arc::GraspMissionConfig config;
    config.targetStableDuration = 0.3;
    config.alignStableDuration = 0.0;
    config.liftDuration = 0.5;
    config.verifyTimeout = 0.5;
    config.placeDuration = 0.5;
    config.retreatDuration = 0.5;
    arc::GraspMission mission(config);

    mission.start(7, 0.0);
    EXPECT_EQ(mission.state(), arc::GraspState::SEARCH);
    EXPECT_EQ(mission.tick(validInput(0.0)).state, arc::GraspState::TRACK);
    EXPECT_EQ(mission.tick(validInput(0.1)).state, arc::GraspState::TRACK);
    EXPECT_EQ(mission.tick(validInput(0.5)).state, arc::GraspState::APPROACH_VISUAL);

    arc::GraspMissionInput aligned = validInput(0.6);
    aligned.aligned = true;
    EXPECT_EQ(mission.tick(aligned).state, arc::GraspState::ALIGN);
    EXPECT_EQ(mission.tick(aligned).state, arc::GraspState::CLOSE);
    EXPECT_EQ(mission.tick(aligned).gripper, config.gripperClosed);

    const arc::GraspMissionOutput lift = mission.tick(validInput(1.7));
    EXPECT_EQ(lift.state, arc::GraspState::LIFT);
    EXPECT_NEAR(lift.eeOffset.z(), config.liftHeight, 1e-12);
    EXPECT_EQ(mission.tick(validInput(2.8)).state, arc::GraspState::VERIFY);

    arc::GraspMissionInput secured = validInput(2.9);
    secured.objectSecured = true;
    EXPECT_EQ(mission.tick(secured).state, arc::GraspState::PLACE);
    EXPECT_EQ(mission.tick(validInput(3.5)).state, arc::GraspState::RETREAT);
    EXPECT_EQ(mission.tick(validInput(4.0)).state, arc::GraspState::DONE);
    EXPECT_EQ(mission.result(), arc::GraspResult::SUCCESS);
}

TEST(GraspMissionTest, LostTargetRetries) {
    arc::GraspMissionConfig config;
    config.targetLostTimeout = 0.2;
    arc::GraspMission mission(config);
    mission.start(3, 0.0);
    mission.tick(validInput(0.0));
    mission.tick(validInput(0.1));
    mission.tick(validInput(0.5));

    arc::GraspMissionInput lost;
    lost.now = 0.6;
    lost.targetValid = false;
    lost.targetAge = 1.0;
    EXPECT_EQ(mission.tick(lost).state, arc::GraspState::SEARCH);
    EXPECT_EQ(mission.attempts(), 1);
}

TEST(GraspMissionTest, CollisionAbortsFatally) {
    arc::GraspMission mission;
    mission.start(1, 0.0);
    arc::GraspMissionInput input = validInput(0.1);
    input.collision = true;
    const arc::GraspMissionOutput output = mission.tick(input);
    EXPECT_EQ(output.state, arc::GraspState::ABORT);
    EXPECT_EQ(output.result, arc::GraspResult::FATAL);
}

TEST(GraspMissionTest, RetryLimit) {
    arc::GraspMissionConfig config;
    config.maxRetries = 1;
    arc::GraspMission mission(config);
    mission.start(1, 0.0);
    mission.retry(0.1);
    EXPECT_EQ(mission.state(), arc::GraspState::SEARCH);
    EXPECT_EQ(mission.attempts(), 1);

    mission.retry(0.2);
    EXPECT_EQ(mission.state(), arc::GraspState::ABORT);
    EXPECT_EQ(mission.result(), arc::GraspResult::RETRYABLE);
}

} // namespace
