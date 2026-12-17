#pragma once

#include <manipulation/tasks/mission.h>
#include <manipulation/tasks/skill.h>

namespace arc {

class GraspSkill : public Skill {
public:
    explicit GraspSkill(const GraspMissionConfig& config = GraspMissionConfig())
        : mission_(config)
    {}
    const char* name() const override {
        return "grasp";
    }
    void reset(double now) override {
        mission_.reset(now);
    }
    void start(int targetId, double now) override {
        mission_.start(targetId, now);
    }
    TaskState retry(double now) override {
        mission_.retry(now);
        return mission_.state();
    }
    std::string detail() const override {
        return mission_.detail();
    }
    TaskState state() const {
        return mission_.state();
    }
    int targetId() const {
        return mission_.targetId();
    }
    SkillOutput tick(const SkillInput& input) override {
        GraspMissionInput missionInput;
        missionInput.now = input.now;
        missionInput.targetValid = input.targetValid;
        missionInput.targetAge = input.targetAge;
        missionInput.aligned = input.aligned;
        missionInput.objectSecured = input.objectSecured;
        missionInput.mpcFault = input.mpcFault;
        const GraspMissionOutput missionOutput = mission_.tick(missionInput);
        SkillOutput output;
        output.state = missionOutput.state;
        output.result = missionOutput.result;
        output.targetId = missionOutput.targetId;
        output.gripper = missionOutput.gripper;
        output.active = missionOutput.active;
        output.preGrasp = missionOutput.preGrasp;
        output.eeOffset = missionOutput.eeOffset;
        output.detail = missionOutput.detail;
        output.goalMode = GoalMode::Grasp;
        if (mission_.state() == TaskState::DONE) {
            output.status = SkillStatus::DONE;
        } else if (mission_.state() == TaskState::ABORT) {
            output.status = SkillStatus::FAILED;
        } else {
            output.status = SkillStatus::RUNNING;
        }
        return output;
    }

private:
    GraspMission mission_;
};

} // arc