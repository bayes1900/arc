#include <gtest/gtest.h>

#include <manipulation/tasks/factory.h>

#include <string>
#include <vector>

namespace {

std::vector<std::string> skillNames(const arc::TaskProfile& profile) {
    std::vector<std::string> names;
    for (const auto& skill : profile.skills) {
        names.emplace_back(skill->name());
    }
    return names;
}

TEST(TaskFactoryTest, BuildsGraspSequence) {
    arc::TaskParams params;
    const arc::TaskProfile profile = arc::TaskFactory::build("grasp", params);
    EXPECT_EQ(profile.name, "grasp");
    EXPECT_EQ(skillNames(profile), (std::vector<std::string>{
        "track", "approach", "align", "close", "lift", "verify", "place", "retreat"}));
    EXPECT_TRUE(profile.controlMode == arc::TaskControlMode::FixedRate);
    EXPECT_FALSE(profile.usesTaskStatus);
    EXPECT_TRUE(profile.scriptConfig.autoRetry);
    EXPECT_EQ(profile.scriptConfig.maxRetries, 3);
    EXPECT_EQ(profile.scriptConfig.retryDetail, "retry");
    EXPECT_FALSE(profile.hasIntegralAxisOverride);
}

TEST(TaskFactoryTest, BuildsPressButtonSequence) {
    arc::TaskParams params;
    const arc::TaskProfile profile = arc::TaskFactory::build("press_button", params);
    EXPECT_EQ(profile.name, "press_button");
    EXPECT_EQ(skillNames(profile), (std::vector<std::string>{"reach", "contact", "retreat"}));
    EXPECT_TRUE(profile.controlMode == arc::TaskControlMode::SyncedPoll);
    EXPECT_TRUE(profile.usesTaskStatus);
    EXPECT_FALSE(profile.scriptConfig.autoRetry);
    EXPECT_EQ(profile.scriptConfig.maxRetries, -1);
    EXPECT_FALSE(profile.hasIntegralAxisOverride);
}

TEST(TaskFactoryTest, BuildsPullLeverSequence) {
    arc::TaskParams params;
    const arc::TaskProfile profile = arc::TaskFactory::build("pull_lever", params);
    EXPECT_EQ(profile.name, "pull_lever");
    EXPECT_EQ(skillNames(profile), (std::vector<std::string>{"reach", "contact", "contact", "retreat"}));
    EXPECT_TRUE(profile.controlMode == arc::TaskControlMode::SyncedPoll);
    EXPECT_TRUE(profile.usesTaskStatus);
}

TEST(TaskFactoryTest, BuildsPushSliderSequenceWithIntegralOverride) {
    arc::TaskParams params;
    params.pushSliderIntegralAxis = arc::Vec3d(0.0, -1.0, 0.0);
    const arc::TaskProfile profile = arc::TaskFactory::build("push_slider", params);
    EXPECT_EQ(profile.name, "push_slider");
    EXPECT_EQ(skillNames(profile), (std::vector<std::string>{"reach", "contact", "contact", "retreat"}));
    EXPECT_TRUE(profile.controlMode == arc::TaskControlMode::SyncedPoll);
    EXPECT_TRUE(profile.usesTaskStatus);
    EXPECT_TRUE(profile.hasIntegralAxisOverride);
    EXPECT_TRUE(profile.toolIntegralAxisInTarget.isApprox(params.pushSliderIntegralAxis, 1e-12));
}

TEST(TaskFactoryTest, FallsBackToGraspForUnknownTask) {
    arc::TaskParams params;
    const arc::TaskProfile profile = arc::TaskFactory::build("unknown_task", params);
    EXPECT_EQ(profile.name, "grasp");
    EXPECT_EQ(profile.skills.size(), 8u);
}

} // namespace