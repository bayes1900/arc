#pragma once

#include <base/iarc.h>
#include <manipulation/tasks/skill.h>

namespace arc {

class TaskScript {
public:
    explicit TaskScript(std::vector<std::unique_ptr<Skill>> skills = {})
        : skills_(std::move(skills))
    {}
    void start(int targetId, double now) {
        targetId_ = targetId;
        index_ = 0;
        active_ = !skills_.empty();
        aborted_ = false;
        done_ = false;
        result_ = TaskResult::NONE;
        detail_.clear();
        state_ = TaskState::SEARCH;
        lastOutput_ = SkillOutput{};
        if (!skills_.empty()) {
            skills_[0]->start(targetId, now);
        }
    }
    void abort(double now, TaskResult result = TaskResult::RETRYABLE, const std::string& detail = "") {
        (void)now;
        result_ = result;
        detail_ = detail;
        active_ = false;
        aborted_ = true;
        done_ = false;
        state_ = TaskState::ABORT;
        lastOutput_.active = false;
    }
    void retry(double now) {
        if (skills_.empty()) {
            abort(now, TaskResult::RETRYABLE, "retry limit reached");
            return;
        }
        index_ = 0;
        active_ = true;
        aborted_ = false;
        done_ = false;
        result_ = TaskResult::RETRYABLE;
        detail_.clear();
        state_ = skills_[0]->retry(now);
        if (state_ == TaskState::ABORT) {
            active_ = false;
            aborted_ = true;
            result_ = TaskResult::RETRYABLE;
            detail_ = skills_[0]->detail();
        }
    }
    void reset(double now) {
        targetId_ = -1;
        index_ = 0;
        active_ = false;
        aborted_ = false;
        done_ = false;
        result_ = TaskResult::NONE;
        detail_.clear();
        state_ = TaskState::IDLE;
        lastOutput_ = SkillOutput{};
        for (auto& skill : skills_) {
            skill->reset(now);
        }
    }
    TaskState state() const {
        return state_;
    }
    TaskResult result() const {
        return result_;
    }
    int targetId() const {
        return targetId_;
    }
    bool active() const {
        return active_;
    }
    const SkillOutput& lastOutput() const {
        return lastOutput_;
    }
    SkillOutput tick(const SkillInput& input) {
        SkillOutput output = lastOutput_;
        output.state = state_;
        output.result = result_;
        output.targetId = targetId_;
        output.detail = detail_;
        if (!active_ || skills_.empty()) {
            output.status = done_ ? SkillStatus::DONE : (aborted_ ? SkillStatus::FAILED : SkillStatus::RUNNING);
            output.active = false;
            return output;
        }
        SkillOutput current = skills_[index_]->tick(input);
        while (current.status == SkillStatus::DONE && index_ + 1 < skills_.size()) {
            ++ index_;
            skills_[index_]->reset(input.now);
            current = skills_[index_]->tick(input);
        }
        if (current.targetId < 0) {
            current.targetId = targetId_;
        }
        if (current.status == SkillStatus::DONE) {
            active_ = false;
            done_ = true;
            state_ = TaskState::DONE;
            result_ = TaskResult::SUCCESS;
            current.state = TaskState::DONE;
            current.result = TaskResult::SUCCESS;
            current.active = false;
        } else if (current.status == SkillStatus::FAILED) {
            active_ = false;
            aborted_ = true;
            done_ = false;
            state_ = TaskState::ABORT;
            if (current.result == TaskResult::NONE) {
                current.result = TaskResult::RETRYABLE;
            }
            result_ = current.result;
            detail_ = current.detail;
            current.state = TaskState::ABORT;
            current.active = false;
        } else {
            state_ = current.state;
            result_ = current.result;
            detail_ = current.detail;
        }
        output = current;
        output.targetId = targetId_;
        lastOutput_ = output;
        return output;
    }

private:
    std::vector<std::unique_ptr<Skill>> skills_;
    std::size_t index_{0};
    int targetId_{-1};
    bool active_{false};
    bool aborted_{false};
    bool done_{false};
    TaskState state_{TaskState::IDLE};
    TaskResult result_{TaskResult::NONE};
    std::string detail_;
    SkillOutput lastOutput_;
};

} // arc