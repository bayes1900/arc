#include <gtest/gtest.h>

#include <grasp/skill/contactskill.h>
#include <grasp/skill/reachskill.h>
#include <grasp/skill/retreatskill.h>

namespace {

arc::SkillInput makeInput(double now) {
    arc::SkillInput input;
    input.now = now;
    input.targetValid = true;
    input.targetAge = 0.01;
    input.targetPosition = arc::Vec3d(2.0, 0.0, 1.0);
    input.targetOrientation = Eigen::Quaterniond::Identity();
    return input;
}

TEST(ReachSkillTest, OffsetsAlongTargetApproachAxis) {
    arc::ReachSkillParams params;
    params.approachDistance = 0.25;
    params.stableDuration = 0.1;
    arc::ReachSkill skill(params);
    skill.start(7, 0.0);

    const arc::SkillOutput output = skill.tick(makeInput(0.0));
    EXPECT_EQ(output.status, arc::SkillStatus::RUNNING);
    EXPECT_EQ(output.state, arc::GraspState::APPROACH_VISUAL);
    EXPECT_EQ(output.goalMode, arc::GoalMode::Tool);
    EXPECT_FALSE(output.preGrasp);
    EXPECT_TRUE(output.active);
    EXPECT_TRUE(output.eeOffset.isApprox(
        arc::Vec3d(0.0, 0.0, 0.25), 1e-9));
}

TEST(ReachSkillTest, RequiresStableAlignment) {
    arc::ReachSkillParams params;
    params.stableDuration = 0.2;
    arc::ReachSkill skill(params);
    skill.start(1, 0.0);

    arc::SkillInput aligned = makeInput(0.0);
    aligned.aligned = true;
    EXPECT_EQ(skill.tick(aligned).status, arc::SkillStatus::RUNNING);
    aligned.now = 0.1;
    EXPECT_EQ(skill.tick(aligned).status, arc::SkillStatus::RUNNING);
    aligned.now = 0.2;
    const arc::SkillOutput done = skill.tick(aligned);
    EXPECT_EQ(done.status, arc::SkillStatus::DONE);
    EXPECT_EQ(done.state, arc::GraspState::DONE);
    EXPECT_EQ(done.result, arc::GraspResult::SUCCESS);
    EXPECT_FALSE(done.active);
}

TEST(ReachSkillTest, FailsWhenTargetLost) {
    arc::ReachSkillParams params;
    params.targetLostTimeout = 0.3;
    arc::ReachSkill skill(params);
    skill.start(1, 0.0);
    skill.tick(makeInput(0.0));

    arc::SkillInput lost = makeInput(0.1);
    lost.targetValid = false;
    EXPECT_EQ(skill.tick(lost).status, arc::SkillStatus::RUNNING);
    lost.now = 0.5;
    const arc::SkillOutput failed = skill.tick(lost);
    EXPECT_EQ(failed.status, arc::SkillStatus::FAILED);
    EXPECT_EQ(failed.state, arc::GraspState::ABORT);
    EXPECT_EQ(failed.result, arc::GraspResult::RETRYABLE);
    EXPECT_EQ(failed.detail, "target lost");
}

arc::SkillInput contactInput(double now, double offset) {
    arc::SkillInput input = makeInput(now);
    const arc::Vec3d axis = input.targetOrientation * arc::Vec3d(0.0, 0.0, -1.0);
    input.toolPosition = input.targetPosition + offset * axis;
    input.toolOrientation = input.targetOrientation;
    return input;
}

TEST(ContactSkillTest, RampsOffsetAndHoldsUntilAligned) {
    arc::ContactSkillParams params;
    params.startOffset = -0.2;
    params.endOffset = 0.02;
    params.engageDuration = 0.4;
    params.stableDuration = 0.1;
    params.holdDuration = 0.2;
    params.timeout = 5.0;
    arc::ContactSkill skill(params);
    skill.start(1, 0.0);

    const arc::SkillOutput first = skill.tick(makeInput(0.0));
    EXPECT_EQ(first.state, arc::GraspState::ALIGN);
    EXPECT_EQ(first.goalMode, arc::GoalMode::Tool);
    EXPECT_EQ(first.gripper, params.gripper);
    EXPECT_NEAR(first.eeOffset.z(), 0.2, 1e-9);

    const arc::SkillOutput middle = skill.tick(makeInput(0.2));
    EXPECT_NEAR(middle.eeOffset.z(), 0.09, 1e-9);

    arc::SkillInput aligned = contactInput(0.4, params.endOffset);
    aligned.aligned = true;
    EXPECT_EQ(skill.tick(aligned).status, arc::SkillStatus::RUNNING);
    aligned.now = 0.55;
    aligned.toolPosition = contactInput(0.55, params.endOffset).toolPosition;
    EXPECT_EQ(skill.tick(aligned).status, arc::SkillStatus::RUNNING);
    aligned.now = 0.65;
    aligned.toolPosition = contactInput(0.65, params.endOffset).toolPosition;
    EXPECT_EQ(skill.tick(aligned).status, arc::SkillStatus::RUNNING);
    aligned.now = 0.8;
    aligned.toolPosition = contactInput(0.8, params.endOffset).toolPosition;
    const arc::SkillOutput done = skill.tick(aligned);
    EXPECT_EQ(done.status, arc::SkillStatus::DONE);
    EXPECT_EQ(done.state, arc::GraspState::DONE);
    EXPECT_EQ(done.result, arc::GraspResult::SUCCESS);
    EXPECT_NEAR(done.eeOffset.z(), -0.02, 1e-9);
}

TEST(ContactSkillTest, RequiresActualToolReach) {
    arc::ContactSkillParams params;
    params.startOffset = -0.2;
    params.endOffset = 0.02;
    params.engageDuration = 0.2;
    params.stableDuration = 0.0;
    params.holdDuration = 0.0;
    params.timeout = 2.0;
    arc::ContactSkill skill(params);
    skill.start(1, 0.0);

    arc::SkillInput behind = contactInput(0.3, 0.0);
    behind.aligned = true;
    EXPECT_EQ(skill.tick(behind).status, arc::SkillStatus::RUNNING);

    arc::SkillInput lateral = contactInput(0.35, params.endOffset);
    lateral.toolPosition.x() += 0.05;
    EXPECT_EQ(skill.tick(lateral).status, arc::SkillStatus::RUNNING);

    arc::SkillInput rotated = contactInput(0.4, params.endOffset);
    rotated.toolOrientation = Eigen::Quaterniond(
        Eigen::AngleAxisd(0.2, arc::Vec3d::UnitX()));
    EXPECT_EQ(skill.tick(rotated).status, arc::SkillStatus::RUNNING);

    EXPECT_EQ(skill.tick(contactInput(0.45, params.endOffset)).status, arc::SkillStatus::RUNNING);
    const arc::SkillOutput done = skill.tick(contactInput(0.5, params.endOffset));
    EXPECT_EQ(done.status, arc::SkillStatus::DONE);
}

TEST(ContactSkillTest, IgnoresAlignmentBeforeEngageDuration) {
    arc::ContactSkillParams params;
    params.engageDuration = 0.5;
    params.stableDuration = 0.0;
    params.holdDuration = 0.1;
    params.timeout = 2.0;
    arc::ContactSkill skill(params);
    skill.start(1, 0.0);

    for (int i = 0; i < 4; ++ i) {
        arc::SkillInput aligned = contactInput(0.1 * i, params.endOffset);
        aligned.aligned = true;
        EXPECT_EQ(skill.tick(aligned).status, arc::SkillStatus::RUNNING);
    }
}

TEST(ContactSkillTest, CompletesOnLatchedTaskSuccess) {
    arc::ContactSkillParams params;
    params.startOffset = -0.2;
    params.endOffset = 0.02;
    params.engageDuration = 0.2;
    params.stableDuration = 0.1;
    params.holdDuration = 0.2;
    params.timeout = 5.0;
    params.completeOnTaskSuccess = true;
    arc::ContactSkill skill(params);
    skill.start(1, 0.0);

    arc::SkillInput input = contactInput(0.1, 0.0);
    input.taskSuccess = true;
    EXPECT_EQ(skill.tick(input).status, arc::SkillStatus::RUNNING);
    input.now = 0.25;
    EXPECT_EQ(skill.tick(input).status, arc::SkillStatus::RUNNING);
    input.now = 0.4;
    EXPECT_EQ(skill.tick(input).status, arc::SkillStatus::RUNNING);
    input.now = 0.5;
    const arc::SkillOutput done = skill.tick(input);
    EXPECT_EQ(done.status, arc::SkillStatus::DONE);
    EXPECT_EQ(done.result, arc::GraspResult::SUCCESS);
}

TEST(ContactSkillTest, IgnoresTaskSuccessByDefault) {
    arc::ContactSkillParams params;
    params.startOffset = -0.2;
    params.endOffset = 0.02;
    params.engageDuration = 0.2;
    params.holdDuration = 0.1;
    params.timeout = 2.0;
    arc::ContactSkill skill(params);
    skill.start(1, 0.0);
    arc::SkillInput input = contactInput(0.5, 0.0);
    input.taskSuccess = true;
    EXPECT_EQ(skill.tick(input).status, arc::SkillStatus::RUNNING);
}

TEST(ContactSkillTest, TimesOutWithoutAlignment) {
    arc::ContactSkillParams params;
    params.engageDuration = 0.1;
    params.timeout = 0.5;
    arc::ContactSkill skill(params);
    skill.start(1, 0.0);
    arc::SkillInput input = makeInput(0.0);
    EXPECT_EQ(skill.tick(input).status, arc::SkillStatus::RUNNING);
    input.now = 0.6;
    const arc::SkillOutput failed = skill.tick(input);
    EXPECT_EQ(failed.status, arc::SkillStatus::FAILED);
    EXPECT_EQ(failed.result, arc::GraspResult::RETRYABLE);
    EXPECT_EQ(failed.detail, "contact timeout");
}

TEST(ReachSkillTest, AddsLocalEndOffsetToApproach) {
    arc::ReachSkillParams params;
    params.approachDistance = 0.25;
    params.endOffsetInTarget = arc::Vec3d(-0.075, 0.0, -0.09);
    const Eigen::Quaterniond orientation(0.7071067811865476, 0.0, -0.7071067811865476, 0.0);
    arc::ReachSkill skill(params);
    skill.start(1, 0.0);
    arc::SkillInput input = makeInput(0.0);
    input.targetOrientation = orientation;
    const arc::Vec3d expected = orientation * arc::Vec3d(-0.075, 0.0, 0.16);
    EXPECT_TRUE(skill.tick(input).eeOffset.isApprox(expected, 1e-9));
}

TEST(ContactSkillTest, RampsLocalOffsetVector) {
    arc::ContactSkillParams params;
    params.useLocalOffsets = true;
    params.startLocalOffset = arc::Vec3d(0.057, 0.0, -0.01);
    params.endLocalOffset = arc::Vec3d(-0.963, 0.0, -0.01);
    params.engageDuration = 2.0;
    params.holdDuration = 0.1;
    params.timeout = 10.0;
    params.completeOnTaskSuccess = true;
    const Eigen::Quaterniond orientation(0.7071067811865476, 0.0, -0.7071067811865476, 0.0);
    arc::ContactSkill skill(params);
    skill.start(1, 0.0);
    arc::SkillInput input = makeInput(0.0);
    input.targetOrientation = orientation;
    const arc::SkillOutput first = skill.tick(input);
    EXPECT_TRUE((first.eeOffset - orientation * params.startLocalOffset).norm() < 1e-9);
    arc::SkillInput middleInput = makeInput(1.0);
    middleInput.targetOrientation = orientation;
    const arc::SkillOutput middle = skill.tick(middleInput);
    const arc::Vec3d midLocal = 0.5 * (params.startLocalOffset + params.endLocalOffset);
    EXPECT_TRUE((middle.eeOffset - orientation * midLocal).norm() < 1e-9);
    arc::SkillInput endInput = makeInput(2.0);
    endInput.targetOrientation = orientation;
    const arc::SkillOutput end = skill.tick(endInput);
    EXPECT_TRUE((end.eeOffset - orientation * params.endLocalOffset).norm() < 1e-9);
    input = makeInput(2.05);
    input.targetOrientation = orientation;
    input.taskSuccess = true;
    EXPECT_EQ(skill.tick(input).status, arc::SkillStatus::RUNNING);
    input.now = 2.16;
    EXPECT_EQ(skill.tick(input).status, arc::SkillStatus::DONE);
}

TEST(RetreatSkillTest, FollowsLocalOffsetVector) {
    arc::RetreatSkillParams params;
    params.useLocalOffsets = true;
    params.startLocalOffset = arc::Vec3d(-0.963, 0.0, -0.01);
    params.endLocalOffset = arc::Vec3d(-0.963, 0.0, 0.24);
    params.duration = 1.0;
    params.holdDuration = 0.1;
    const Eigen::Quaterniond orientation(0.5, -0.5, -0.5, 0.5);
    arc::RetreatSkill skill(params);
    skill.start(1, 0.0);
    arc::SkillInput input = makeInput(0.0);
    input.targetOrientation = orientation;
    EXPECT_TRUE((skill.tick(input).eeOffset - orientation * params.startLocalOffset).norm() < 1e-9);
    input.now = 1.0;
    EXPECT_TRUE((skill.tick(input).eeOffset - orientation * params.endLocalOffset).norm() < 1e-9);
    input.now = 1.05;
    input.targetValid = false;
    EXPECT_TRUE((skill.tick(input).eeOffset - orientation * params.endLocalOffset).norm() < 1e-9);
    input.now = 1.2;
    const arc::SkillOutput done = skill.tick(input);
    EXPECT_EQ(done.status, arc::SkillStatus::DONE);
    EXPECT_EQ(done.state, arc::GraspState::DONE);
    EXPECT_EQ(done.result, arc::GraspResult::SUCCESS);
}

TEST(RetreatSkillTest, RampsBackThenCompletes) {
    arc::RetreatSkillParams params;
    params.startOffset = 0.02;
    params.endOffset = -0.25;
    params.duration = 1.0;
    params.holdDuration = 0.2;
    arc::RetreatSkill skill(params);
    skill.start(1, 0.0);

    const arc::SkillOutput first = skill.tick(makeInput(0.0));
    EXPECT_EQ(first.state, arc::GraspState::RETREAT);
    EXPECT_EQ(first.goalMode, arc::GoalMode::Tool);
    EXPECT_NEAR(first.eeOffset.z(), -0.02, 1e-9);

    const arc::SkillOutput middle = skill.tick(makeInput(0.5));
    EXPECT_NEAR(middle.eeOffset.z(), 0.115, 1e-9);

    EXPECT_EQ(skill.tick(makeInput(1.1)).status, arc::SkillStatus::RUNNING);
    const arc::SkillOutput done = skill.tick(makeInput(1.2));
    EXPECT_EQ(done.status, arc::SkillStatus::DONE);
    EXPECT_EQ(done.state, arc::GraspState::DONE);
    EXPECT_EQ(done.result, arc::GraspResult::SUCCESS);
    EXPECT_NEAR(done.eeOffset.z(), 0.25, 1e-9);
}

TEST(RetreatSkillTest, FollowsTargetOrientation) {
    arc::RetreatSkillParams params;
    params.duration = 0.0;
    params.holdDuration = 0.0;
    arc::RetreatSkill skill(params);
    skill.start(1, 0.0);
    arc::SkillInput input = makeInput(0.0);
    const Eigen::Quaterniond orientation(
        Eigen::AngleAxisd(0.5 * arc::__pi__, arc::Vec3d::UnitY()));
    input.targetOrientation = orientation;
    const arc::Vec3d axis = orientation * arc::Vec3d(0.0, 0.0, -1.0);
    const arc::SkillOutput output = skill.tick(input);
    EXPECT_EQ(output.status, arc::SkillStatus::DONE);
    EXPECT_TRUE(output.eeOffset.isApprox(axis * params.endOffset, 1e-9));
}

} // namespace