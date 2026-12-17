#include <gtest/gtest.h>

#include <manipulation/skills/place.h>
#include <manipulation/tasks/factory.h>
#include <manipulation/tasks/script.h>

namespace {

arc::SkillInput validInput(double now) {
    arc::SkillInput input;
    input.now = now;
    input.targetValid = true;
    input.targetAge = 0.01;
    return input;
}

TEST(GraspSkillsTest, FullPickPlaceSequence) {
    arc::TaskParams params;
    params.grasp.targetStableDuration = 0.3;
    params.grasp.alignStableDuration = 0.0;
    params.grasp.liftDuration = 0.5;
    params.grasp.verifyTimeout = 0.5;
    params.grasp.placeDuration = 0.5;
    params.grasp.retreatDuration = 0.5;
    arc::TaskProfile profile = arc::TaskFactory::build("grasp", params);
    arc::TaskScript script(std::move(profile.skills), profile.scriptConfig);
    script.start(7, 0.0);
    EXPECT_EQ(script.state(), arc::TaskState::SEARCH);
    EXPECT_EQ(script.tick(validInput(0.0)).state, arc::TaskState::TRACK);
    EXPECT_EQ(script.tick(validInput(0.1)).state, arc::TaskState::TRACK);
    const arc::SkillOutput approach = script.tick(validInput(0.5));
    EXPECT_EQ(approach.state, arc::TaskState::APPROACH_VISUAL);
    EXPECT_TRUE(approach.active);
    EXPECT_TRUE(approach.preGrasp);
    EXPECT_EQ(approach.goalMode, arc::GoalMode::Grasp);

    arc::SkillInput aligned = validInput(0.6);
    aligned.aligned = true;
    const arc::SkillOutput align = script.tick(aligned);
    EXPECT_EQ(align.state, arc::TaskState::ALIGN);
    EXPECT_TRUE(align.active);
    EXPECT_FALSE(align.preGrasp);
    const arc::SkillOutput close = script.tick(aligned);
    EXPECT_EQ(close.state, arc::TaskState::CLOSE);
    EXPECT_EQ(close.gripper, params.gripperClosed);

    const arc::SkillOutput lift = script.tick(validInput(1.7));
    EXPECT_EQ(lift.state, arc::TaskState::LIFT);
    EXPECT_EQ(lift.gripper, params.gripperClosed);
    EXPECT_NEAR(lift.eeOffset.z(), params.grasp.liftHeight, 1e-12);
    const arc::SkillOutput verify = script.tick(validInput(2.8));
    EXPECT_EQ(verify.state, arc::TaskState::VERIFY);
    EXPECT_NEAR(verify.eeOffset.z(), params.grasp.liftHeight, 1e-12);

    arc::SkillInput secured = validInput(2.9);
    secured.objectSecured = true;
    const arc::SkillOutput place = script.tick(secured);
    EXPECT_EQ(place.state, arc::TaskState::PLACE);
    EXPECT_NEAR(place.eeOffset.z(), params.grasp.liftHeight, 1e-12);
    EXPECT_EQ(script.tick(validInput(3.5)).state, arc::TaskState::RETREAT);
    const arc::SkillOutput done = script.tick(validInput(4.0));
    EXPECT_EQ(done.status, arc::SkillStatus::DONE);
    EXPECT_EQ(done.state, arc::TaskState::DONE);
    EXPECT_EQ(done.result, arc::TaskResult::SUCCESS);
    EXPECT_FALSE(done.active);
    EXPECT_EQ(script.state(), arc::TaskState::DONE);
}

TEST(GraspSkillsTest, TrackLossReturnsToSearch) {
    arc::TaskParams params;
    params.grasp.targetStableDuration = 0.5;
    arc::TaskProfile profile = arc::TaskFactory::build("grasp", params);
    arc::TaskScript script(std::move(profile.skills), profile.scriptConfig);
    script.start(1, 0.0);
    EXPECT_EQ(script.tick(validInput(0.1)).state, arc::TaskState::TRACK);
    arc::SkillInput lost = validInput(0.2);
    lost.targetValid = false;
    lost.targetAge = 1.0;
    const arc::SkillOutput search = script.tick(lost);
    EXPECT_EQ(search.state, arc::TaskState::SEARCH);
    EXPECT_FALSE(search.active);
    EXPECT_EQ(script.state(), arc::TaskState::SEARCH);
    EXPECT_EQ(script.tick(validInput(0.3)).state, arc::TaskState::TRACK);
}

TEST(GraspSkillsTest, AutoRetryOnApproachTimeout) {
    arc::TaskParams params;
    params.grasp.targetStableDuration = 0.0;
    params.grasp.approachTimeout = 0.05;
    params.grasp.maxRetries = 1;
    arc::TaskProfile profile = arc::TaskFactory::build("grasp", params);
    arc::TaskScript script(std::move(profile.skills), profile.scriptConfig);
    script.start(1, 0.0);
    EXPECT_EQ(script.tick(validInput(0.0)).state, arc::TaskState::TRACK);
    EXPECT_EQ(script.tick(validInput(0.0)).state, arc::TaskState::APPROACH_VISUAL);

    const arc::SkillOutput retried = script.tick(validInput(0.1));
    EXPECT_EQ(retried.status, arc::SkillStatus::RUNNING);
    EXPECT_EQ(retried.state, arc::TaskState::SEARCH);
    EXPECT_EQ(retried.result, arc::TaskResult::RETRYABLE);
    EXPECT_EQ(retried.detail, "retry");
    EXPECT_FALSE(retried.active);
    EXPECT_EQ(script.tick(validInput(0.2)).state, arc::TaskState::TRACK);
    EXPECT_EQ(script.tick(validInput(0.2)).state, arc::TaskState::APPROACH_VISUAL);

    const arc::SkillOutput exhausted = script.tick(validInput(0.3));
    EXPECT_EQ(exhausted.status, arc::SkillStatus::FAILED);
    EXPECT_EQ(exhausted.state, arc::TaskState::ABORT);
    EXPECT_EQ(exhausted.result, arc::TaskResult::RETRYABLE);
    EXPECT_EQ(exhausted.detail, "retry limit reached");
    EXPECT_FALSE(script.active());
}

TEST(GraspSkillsTest, SearchTimeoutAbortsWithoutRetry) {
    arc::TaskParams params;
    params.grasp.approachTimeout = 0.05;
    arc::TaskProfile profile = arc::TaskFactory::build("grasp", params);
    arc::TaskScript script(std::move(profile.skills), profile.scriptConfig);
    script.start(1, 0.0);
    arc::SkillInput missing = validInput(0.0);
    missing.targetValid = false;
    missing.targetAge = 1.0;
    EXPECT_EQ(script.tick(missing).state, arc::TaskState::SEARCH);
    missing.now = 0.1;
    const arc::SkillOutput failed = script.tick(missing);
    EXPECT_EQ(failed.status, arc::SkillStatus::FAILED);
    EXPECT_EQ(failed.state, arc::TaskState::ABORT);
    EXPECT_EQ(failed.result, arc::TaskResult::RETRYABLE);
    EXPECT_EQ(failed.detail, "target not found");
    EXPECT_FALSE(script.active());
}

TEST(GraspSkillsTest, MpcFaultAbortsFatally) {
    arc::TaskParams params;
    arc::TaskProfile profile = arc::TaskFactory::build("grasp", params);
    arc::TaskScript script(std::move(profile.skills), profile.scriptConfig);
    script.start(1, 0.0);
    arc::SkillInput input = validInput(0.1);
    input.mpcFault = true;
    const arc::SkillOutput output = script.tick(input);
    EXPECT_EQ(output.status, arc::SkillStatus::FAILED);
    EXPECT_EQ(output.state, arc::TaskState::ABORT);
    EXPECT_EQ(output.result, arc::TaskResult::FATAL);
    EXPECT_EQ(output.detail, "mpc fault");
}

TEST(GraspSkillsTest, PlaceRampsLiftOffset) {
    arc::PlaceSkillParams params;
    params.duration = 1.0;
    params.liftHeight = 0.05;
    arc::PlaceSkill skill(params);
    skill.reset(0.0);
    arc::SkillInput input = validInput(0.0);
    EXPECT_NEAR(skill.tick(input).eeOffset.z(), 0.05, 1e-12);
    input.now = 0.5;
    EXPECT_NEAR(skill.tick(input).eeOffset.z(), 0.025, 1e-12);
    input.now = 1.0;
    const arc::SkillOutput done = skill.tick(input);
    EXPECT_EQ(done.status, arc::SkillStatus::DONE);
    EXPECT_NEAR(done.eeOffset.z(), 0.0, 1e-12);
}

} // namespace