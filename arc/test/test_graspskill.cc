#include <gtest/gtest.h>

#include <manipulation/skills/grasp.h>

namespace {

arc::SkillInput validInput(double now) {
    arc::SkillInput input;
    input.now = now;
    input.targetValid = true;
    input.targetAge = 0.01;
    return input;
}

TEST(GraspSkillTest, FullPickPlaceSequence) {
    arc::GraspMissionConfig config;
    config.targetStableDuration = 0.3;
    config.alignStableDuration = 0.0;
    config.liftDuration = 0.5;
    config.verifyTimeout = 0.5;
    config.placeDuration = 0.5;
    config.retreatDuration = 0.5;
    arc::GraspSkill skill(config);

    skill.start(7, 0.0);
    EXPECT_EQ(skill.state(), arc::TaskState::SEARCH);
    EXPECT_EQ(skill.tick(validInput(0.0)).state, arc::TaskState::TRACK);
    EXPECT_EQ(skill.tick(validInput(0.1)).state, arc::TaskState::TRACK);
    EXPECT_EQ(skill.tick(validInput(0.5)).state, arc::TaskState::APPROACH_VISUAL);

    arc::SkillInput aligned = validInput(0.6);
    aligned.aligned = true;
    EXPECT_EQ(skill.tick(aligned).state, arc::TaskState::ALIGN);
    EXPECT_EQ(skill.tick(aligned).state, arc::TaskState::CLOSE);
    EXPECT_EQ(skill.tick(aligned).gripper, config.gripperClosed);

    const arc::SkillOutput lift = skill.tick(validInput(1.7));
    EXPECT_EQ(lift.state, arc::TaskState::LIFT);
    EXPECT_EQ(lift.goalMode, arc::GoalMode::Grasp);
    EXPECT_NEAR(lift.eeOffset.z(), config.liftHeight, 1e-12);
    EXPECT_EQ(skill.tick(validInput(2.8)).state, arc::TaskState::VERIFY);

    arc::SkillInput secured = validInput(2.9);
    secured.objectSecured = true;
    EXPECT_EQ(skill.tick(secured).state, arc::TaskState::PLACE);
    EXPECT_EQ(skill.tick(validInput(3.5)).state, arc::TaskState::RETREAT);
    const arc::SkillOutput done = skill.tick(validInput(4.0));
    EXPECT_EQ(done.state, arc::TaskState::DONE);
    EXPECT_EQ(done.status, arc::SkillStatus::DONE);
    EXPECT_EQ(done.result, arc::TaskResult::SUCCESS);
}

TEST(GraspSkillTest, MpcFaultFails) {
    arc::GraspSkill skill;
    skill.start(1, 0.0);
    arc::SkillInput input = validInput(0.1);
    input.mpcFault = true;
    const arc::SkillOutput output = skill.tick(input);
    EXPECT_EQ(output.state, arc::TaskState::ABORT);
    EXPECT_EQ(output.status, arc::SkillStatus::FAILED);
    EXPECT_EQ(output.result, arc::TaskResult::FATAL);
}

TEST(GraspSkillTest, RetryResetsMission) {
    arc::GraspMissionConfig config;
    config.targetLostTimeout = 0.2;
    arc::GraspSkill skill(config);
    skill.start(3, 0.0);
    skill.tick(validInput(0.0));
    skill.tick(validInput(0.1));
    skill.tick(validInput(0.5));
    arc::SkillInput lost;
    lost.now = 0.6;
    lost.targetValid = false;
    lost.targetAge = 1.0;
    EXPECT_EQ(skill.tick(lost).state, arc::TaskState::SEARCH);
    skill.retry(0.7);
    EXPECT_EQ(skill.state(), arc::TaskState::SEARCH);
    EXPECT_EQ(skill.tick(validInput(0.8)).state, arc::TaskState::TRACK);
}

} // namespace