#pragma once

#include <base/iarc.h>
#include <manipulation/tasks/skill.h>

namespace arc {

struct TaskScriptConfig {
    bool autoRetry{false};
    int maxRetries{-1};
    std::string retryDetail;
};

class TaskScript {
public:
    TaskScript(std::vector<std::unique_ptr<Skill>> skills, const TaskScriptConfig& config)
        : skills_(std::move(skills))
        , config_(config)
    {}
    void start(int targetId, double now) {
        clearRunState_();
        lastOutput_.targetId = targetId;
        lastOutput_.state = TaskState::SEARCH;
        active_ = !skills_.empty();
        if (active_) {
            skills_[0]->reset(now);
        }
    }
    void abort(TaskResult result, const std::string& detail) {
        active_ = false;
        lastOutput_.status = SkillStatus::FAILED;
        lastOutput_.active = false;
        lastOutput_.state = TaskState::ABORT;
        lastOutput_.result = result;
        lastOutput_.detail = detail;
    }
    void retry(double now) {
        if (skills_.empty() || retryLimitReached_()) {
            abort(TaskResult::RETRYABLE, "retry limit reached");
            return;
        }
        beginRetryAttempt_();
        resetSkills_(now);
    }
    void reset(double now) {
        clearRunState_();
        resetSkills_(now);
    }
    TaskState state() const {
        return lastOutput_.state;
    }
    int targetId() const {
        return lastOutput_.targetId;
    }
    bool active() const {
        return active_;
    }
    const SkillOutput& lastOutput() const {
        return lastOutput_;
    }
    SkillOutput tick(const SkillInput& input) {
        SkillOutput output = lastOutput_;
        output.status = stateStatus_();
        if (!active_ || skills_.empty()) {
            output.active = false;
            return output;
        }
        SkillOutput current = skills_[index_]->tick(input);
        if (current.status == SkillStatus::DONE && index_ + 1 < skills_.size()) {
            ++ index_;
            skills_[index_]->reset(input.now);
            current = skills_[index_]->entryOutput(input);
            current.status = SkillStatus::RUNNING;
            current.result = TaskResult::NONE;
        }
        if (current.status == SkillStatus::FAILED && config_.autoRetry
            && current.result == TaskResult::RETRYABLE && current.autoRetry) {
            if (retryLimitReached_()) {
                current.detail = "retry limit reached";
            } else {
                beginRetryAttempt_();
                resetSkills_(input.now);
                SkillOutput retryOutput = makeRetryOutput_(input);
                lastOutput_ = retryOutput;
                return retryOutput;
            }
        }
        if (current.status == SkillStatus::DONE) {
            active_ = false;
            current.state = TaskState::DONE;
            current.result = TaskResult::SUCCESS;
            current.active = false;
        } else if (current.status == SkillStatus::FAILED) {
            active_ = false;
            current.state = TaskState::ABORT;
            current.active = false;
            if (current.result == TaskResult::NONE) {
                current.result = TaskResult::RETRYABLE;
            }
        }
        output = current;
        output.targetId = lastOutput_.targetId;
        lastOutput_ = output;
        return output;
    }

private:
    SkillStatus stateStatus_() const {
        if (lastOutput_.state == TaskState::DONE) {
            return SkillStatus::DONE;
        }
        if (lastOutput_.state == TaskState::ABORT) {
            return SkillStatus::FAILED;
        }
        return SkillStatus::RUNNING;
    }
    void clearRunState_() {
        index_ = 0;
        attempts_ = 0;
        active_ = false;
        lastOutput_ = SkillOutput{};
    }
    void resetSkills_(double now) {
        for (auto& skill : skills_) {
            skill->reset(now);
        }
    }
    SkillOutput makeRetryOutput_(const SkillInput& input) const {
        SkillOutput output = skills_[0]->entryOutput(input);
        output.status = SkillStatus::RUNNING;
        output.state = TaskState::SEARCH;
        output.result = TaskResult::RETRYABLE;
        output.targetId = lastOutput_.targetId;
        output.detail = lastOutput_.detail;
        output.active = false;
        output.autoRetry = false;
        return output;
    }
    bool retryLimitReached_() const {
        return config_.maxRetries >= 0 && attempts_ >= config_.maxRetries;
    }
    void beginRetryAttempt_() {
        if (config_.maxRetries >= 0) {
            ++ attempts_;
        }
        index_ = 0;
        active_ = true;
        const int targetId = lastOutput_.targetId;
        lastOutput_ = SkillOutput{};
        lastOutput_.targetId = targetId;
        lastOutput_.status = SkillStatus::RUNNING;
        lastOutput_.state = TaskState::SEARCH;
        lastOutput_.result = TaskResult::RETRYABLE;
        lastOutput_.detail = config_.retryDetail;
    }
    std::vector<std::unique_ptr<Skill>> skills_;
    TaskScriptConfig config_;
    std::size_t index_{0};
    int attempts_{0};
    bool active_{false};
    SkillOutput lastOutput_;
};

} // arc
