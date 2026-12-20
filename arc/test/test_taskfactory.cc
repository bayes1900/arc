#include <base/iarc.h>
#include <gtest/gtest.h>

#include <manipulation/tasks/factory.h>

namespace {

std::vector<std::string> skillNames(const arc::TaskProfile& profile) {
    std::vector<std::string> names;
    for (const auto& skill : profile.skills) {
        names.emplace_back(skill->name());
    }
    return names;
}

TEST(TaskFactoryTest, BuildsGraspSequence) {
    arc::TasksConfig params;
    const arc::TaskProfile profile = arc::TaskFactory::build("grasp", params);
    EXPECT_EQ(skillNames(profile), (std::vector<std::string>{
        "track", "approach", "align", "close", "lift", "verify", "place", "retreat"}));
    EXPECT_TRUE(profile.scriptConfig.autoRetry);
    EXPECT_EQ(profile.scriptConfig.maxRetries, 3);
    EXPECT_EQ(profile.scriptConfig.retryDetail, "retry");
    EXPECT_TRUE(profile.usesObjectVerifier);
}

TEST(TaskFactoryTest, BuildsPressButtonSequence) {
    arc::TasksConfig params;
    const arc::TaskProfile profile = arc::TaskFactory::build("press_button", params);
    EXPECT_EQ(skillNames(profile), (std::vector<std::string>{"reach", "contact", "retreat"}));
    EXPECT_FALSE(profile.scriptConfig.autoRetry);
    EXPECT_EQ(profile.scriptConfig.maxRetries, -1);
}

TEST(TaskFactoryTest, BuildsPullLeverSequence) {
    arc::TasksConfig params;
    const arc::TaskProfile profile = arc::TaskFactory::build("pull_lever", params);
    EXPECT_EQ(skillNames(profile), (std::vector<std::string>{"reach", "contact", "contact", "retreat"}));
}

TEST(TaskFactoryTest, BuildsPushSliderSequence) {
    arc::TasksConfig params;
    const arc::TaskProfile profile = arc::TaskFactory::build("push_slider", params);
    EXPECT_EQ(skillNames(profile), (std::vector<std::string>{"reach", "contact", "contact", "retreat"}));
}

TEST(TaskFactoryTest, RejectsUnknownTask) {
    arc::TasksConfig params;
    EXPECT_THROW(arc::TaskFactory::build("unknown_task", params), std::invalid_argument);
    EXPECT_THROW(arc::TaskFactory::build("", params), std::invalid_argument);
}

} // namespace