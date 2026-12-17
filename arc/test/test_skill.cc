#include <gtest/gtest.h>

#include <grasp/skill/taskscript.h>

#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace {

class CountingSkill : public arc::Skill {
public:
    CountingSkill(std::string name, int ticks, bool fail = false)
        : name_(std::move(name))
        , ticks_(ticks)
        , fail_(fail)
    {}
    const char* name() const override {
        return name_.c_str();
    }
    void reset(double now) override {
        (void)now;
        count_ = 0;
    }
    arc::SkillOutput tick(const arc::SkillInput& input) override {
        (void)input;
        ++ count_;
        arc::SkillOutput output;
        output.state = count_ >= ticks_ ? arc::GraspState::DONE : arc::GraspState::TRACK;
        output.gripper = 0.25;
        output.active = true;
        output.result = arc::GraspResult::NONE;
        if (count_ < ticks_) {
            output.status = arc::SkillStatus::RUNNING;
        } else if (fail_) {
            output.status = arc::SkillStatus::FAILED;
            output.result = arc::GraspResult::FATAL;
            output.detail = "boom";
        } else {
            output.status = arc::SkillStatus::DONE;
            output.result = arc::GraspResult::SUCCESS;
        }
        return output;
    }
    int count() const {
        return count_;
    }

private:
    std::string name_;
    int ticks_;
    bool fail_;
    int count_{0};
};

arc::SkillInput makeInput(double now) {
    arc::SkillInput input;
    input.now = now;
    input.targetValid = true;
    return input;
}

TEST(TaskScriptTest, RunsSingleSkillToDone) {
    std::vector<std::unique_ptr<arc::Skill>> skills;
    skills.push_back(std::make_unique<CountingSkill>("one", 2));
    arc::TaskScript script(std::move(skills));
    script.start(7, 0.0);
    EXPECT_EQ(script.state(), arc::GraspState::SEARCH);
    EXPECT_TRUE(script.active());

    const arc::SkillOutput first = script.tick(makeInput(0.1));
    EXPECT_EQ(first.status, arc::SkillStatus::RUNNING);
    EXPECT_EQ(first.state, arc::GraspState::TRACK);
    EXPECT_EQ(first.targetId, 7);
    EXPECT_EQ(first.gripper, 0.25);

    const arc::SkillOutput second = script.tick(makeInput(0.2));
    EXPECT_EQ(second.status, arc::SkillStatus::DONE);
    EXPECT_EQ(second.state, arc::GraspState::DONE);
    EXPECT_EQ(second.result, arc::GraspResult::SUCCESS);
    EXPECT_EQ(script.state(), arc::GraspState::DONE);
    EXPECT_FALSE(script.active());
}

TEST(TaskScriptTest, AdvancesToNextSkill) {
    std::vector<std::unique_ptr<arc::Skill>> skills;
    skills.push_back(std::make_unique<CountingSkill>("one", 1));
    auto* second = new CountingSkill("two", 1);
    skills.push_back(std::unique_ptr<arc::Skill>(second));
    arc::TaskScript script(std::move(skills));
    script.start(3, 0.0);

    const arc::SkillOutput first = script.tick(makeInput(0.1));
    EXPECT_EQ(first.status, arc::SkillStatus::DONE);
    EXPECT_EQ(second->count(), 1);
    EXPECT_EQ(script.targetId(), 3);
}

TEST(TaskScriptTest, FailureAborts) {
    std::vector<std::unique_ptr<arc::Skill>> skills;
    skills.push_back(std::make_unique<CountingSkill>("bad", 1, true));
    arc::TaskScript script(std::move(skills));
    script.start(1, 0.0);

    const arc::SkillOutput output = script.tick(makeInput(0.1));
    EXPECT_EQ(output.status, arc::SkillStatus::FAILED);
    EXPECT_EQ(output.state, arc::GraspState::ABORT);
    EXPECT_EQ(output.result, arc::GraspResult::FATAL);
    EXPECT_EQ(output.detail, "boom");
    EXPECT_FALSE(script.active());
}

TEST(TaskScriptTest, RetryRestartsSkills) {
    std::vector<std::unique_ptr<arc::Skill>> skills;
    skills.push_back(std::make_unique<CountingSkill>("one", 2));
    arc::TaskScript script(std::move(skills));
    script.start(1, 0.0);
    EXPECT_EQ(script.tick(makeInput(0.1)).status, arc::SkillStatus::RUNNING);
    script.retry(1.0);
    EXPECT_EQ(script.state(), arc::GraspState::SEARCH);
    EXPECT_TRUE(script.active());
    EXPECT_EQ(script.tick(makeInput(1.1)).status, arc::SkillStatus::RUNNING);
    EXPECT_EQ(script.tick(makeInput(1.2)).status, arc::SkillStatus::DONE);
}

TEST(TaskScriptTest, AbortDeactivatesOutput) {
    std::vector<std::unique_ptr<arc::Skill>> skills;
    skills.push_back(std::make_unique<CountingSkill>("one", 5));
    arc::TaskScript script(std::move(skills));
    script.start(1, 0.0);
    const arc::SkillOutput running = script.tick(makeInput(0.1));
    EXPECT_TRUE(running.active);
    script.abort(0.2, arc::GraspResult::FATAL, "tilt limit");
    const arc::SkillOutput aborted = script.tick(makeInput(0.3));
    EXPECT_FALSE(aborted.active);
    EXPECT_EQ(aborted.state, arc::GraspState::ABORT);
    EXPECT_EQ(aborted.result, arc::GraspResult::FATAL);
    EXPECT_EQ(aborted.detail, "tilt limit");
    EXPECT_FALSE(script.lastOutput().active);
}

TEST(TaskScriptTest, ResetReturnsToIdle) {
    std::vector<std::unique_ptr<arc::Skill>> skills;
    skills.push_back(std::make_unique<CountingSkill>("one", 2));
    arc::TaskScript script(std::move(skills));
    script.start(1, 0.0);
    script.tick(makeInput(0.1));
    script.reset(2.0);
    EXPECT_EQ(script.state(), arc::GraspState::IDLE);
    EXPECT_EQ(script.targetId(), -1);
    EXPECT_FALSE(script.active());
}

} // namespace