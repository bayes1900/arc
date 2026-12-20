#include <base/iarc.h>
#include <gtest/gtest.h>

#include <manipulation/tasks/script.h>

namespace {

class CountingSkill : public arc::Skill {
public:
    CountingSkill(std::string name, int ticks, bool fail=false)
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
    arc::SkillOutput entryOutput(const arc::SkillInput& input) const override {
        (void)input;
        arc::SkillOutput output;
        output.status = arc::SkillStatus::RUNNING;
        output.state = arc::TaskState::TRACK;
        output.gripper = 0.25;
        output.active = true;
        return output;
    }
    arc::SkillOutput tick(const arc::SkillInput& input) override {
        (void)input;
        ++ count_;
        arc::SkillOutput output;
        output.state = count_ >= ticks_ ? arc::TaskState::DONE : arc::TaskState::TRACK;
        output.gripper = 0.25;
        output.active = true;
        output.result = arc::TaskResult::NONE;
        if (count_ < ticks_) {
            output.status = arc::SkillStatus::RUNNING;
        } else if (fail_) {
            output.status = arc::SkillStatus::FAILED;
            output.result = arc::TaskResult::FATAL;
            output.detail = "boom";
        } else {
            output.status = arc::SkillStatus::DONE;
            output.result = arc::TaskResult::SUCCESS;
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
    input.targetPoseValid = true;
    return input;
}

TEST(TaskScriptTest, RunsSingleSkillToDone) {
    std::vector<std::unique_ptr<arc::Skill>> skills;
    skills.push_back(std::make_unique<CountingSkill>("one", 2));
    arc::TaskScript script(std::move(skills), arc::TaskScriptConfig());
    script.start(7, 0.0);
    EXPECT_EQ(script.state(), arc::TaskState::SEARCH);
    EXPECT_TRUE(script.active());

    const arc::SkillOutput first = script.tick(makeInput(0.1));
    EXPECT_EQ(first.status, arc::SkillStatus::RUNNING);
    EXPECT_EQ(first.state, arc::TaskState::TRACK);
    EXPECT_EQ(first.targetId, 7);
    EXPECT_EQ(first.gripper, 0.25);

    const arc::SkillOutput second = script.tick(makeInput(0.2));
    EXPECT_EQ(second.status, arc::SkillStatus::DONE);
    EXPECT_EQ(second.state, arc::TaskState::DONE);
    EXPECT_EQ(second.result, arc::TaskResult::SUCCESS);
    EXPECT_EQ(script.state(), arc::TaskState::DONE);
    EXPECT_FALSE(script.active());
}

TEST(TaskScriptTest, AdvancesToNextSkill) {
    std::vector<std::unique_ptr<arc::Skill>> skills;
    skills.push_back(std::make_unique<CountingSkill>("one", 1));
    auto* second = new CountingSkill("two", 1);
    skills.push_back(std::unique_ptr<arc::Skill>(second));
    arc::TaskScript script(std::move(skills), arc::TaskScriptConfig());
    script.start(3, 0.0);

    const arc::SkillOutput entered = script.tick(makeInput(0.1));
    EXPECT_EQ(entered.status, arc::SkillStatus::RUNNING);
    EXPECT_EQ(entered.state, arc::TaskState::TRACK);
    EXPECT_EQ(entered.gripper, 0.25);
    EXPECT_EQ(second->count(), 0);
    const arc::SkillOutput done = script.tick(makeInput(0.2));
    EXPECT_EQ(done.status, arc::SkillStatus::DONE);
    EXPECT_EQ(second->count(), 1);
    EXPECT_EQ(script.targetId(), 3);
}

TEST(TaskScriptTest, FailureAborts) {
    std::vector<std::unique_ptr<arc::Skill>> skills;
    skills.push_back(std::make_unique<CountingSkill>("bad", 1, true));
    arc::TaskScript script(std::move(skills), arc::TaskScriptConfig());
    script.start(1, 0.0);

    const arc::SkillOutput output = script.tick(makeInput(0.1));
    EXPECT_EQ(output.status, arc::SkillStatus::FAILED);
    EXPECT_EQ(output.state, arc::TaskState::ABORT);
    EXPECT_EQ(output.result, arc::TaskResult::FATAL);
    EXPECT_EQ(output.detail, "boom");
    EXPECT_FALSE(script.active());
}

TEST(TaskScriptTest, RetryRestartsSkills) {
    std::vector<std::unique_ptr<arc::Skill>> skills;
    skills.push_back(std::make_unique<CountingSkill>("one", 2));
    arc::TaskScript script(std::move(skills), arc::TaskScriptConfig());
    script.start(1, 0.0);
    EXPECT_EQ(script.tick(makeInput(0.1)).status, arc::SkillStatus::RUNNING);
    script.retry(1.0);
    EXPECT_EQ(script.state(), arc::TaskState::SEARCH);
    EXPECT_TRUE(script.active());
    EXPECT_EQ(script.tick(makeInput(1.1)).status, arc::SkillStatus::RUNNING);
    EXPECT_EQ(script.tick(makeInput(1.2)).status, arc::SkillStatus::DONE);
}

TEST(TaskScriptTest, AbortDeactivatesOutput) {
    std::vector<std::unique_ptr<arc::Skill>> skills;
    skills.push_back(std::make_unique<CountingSkill>("one", 5));
    arc::TaskScript script(std::move(skills), arc::TaskScriptConfig());
    script.start(1, 0.0);
    const arc::SkillOutput running = script.tick(makeInput(0.1));
    EXPECT_TRUE(running.active);
    script.abort(arc::TaskResult::FATAL, "tilt limit");
    const arc::SkillOutput aborted = script.tick(makeInput(0.3));
    EXPECT_FALSE(aborted.active);
    EXPECT_EQ(aborted.state, arc::TaskState::ABORT);
    EXPECT_EQ(aborted.result, arc::TaskResult::FATAL);
    EXPECT_EQ(aborted.detail, "tilt limit");
    EXPECT_FALSE(script.lastOutput().active);
}

TEST(TaskScriptTest, ResetReturnsToIdle) {
    std::vector<std::unique_ptr<arc::Skill>> skills;
    skills.push_back(std::make_unique<CountingSkill>("one", 2));
    arc::TaskScript script(std::move(skills), arc::TaskScriptConfig());
    script.start(1, 0.0);
    script.tick(makeInput(0.1));
    script.reset(2.0);
    EXPECT_EQ(script.state(), arc::TaskState::IDLE);
    EXPECT_EQ(script.targetId(), -1);
    EXPECT_FALSE(script.active());
}

} // namespace