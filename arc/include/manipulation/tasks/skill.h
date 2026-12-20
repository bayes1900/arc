#pragma once

#include <base/iarc.h>
#include <manipulation/core/data.h>

namespace arc {

enum class SkillStatus : uint8_t {
    RUNNING = 0,
    DONE = 1,
    FAILED = 2,
};

struct SkillInput {
    double now{0.0};
    bool targetValid{false};
    bool targetPoseValid{false};
    double targetAge{0.0};
    bool aligned{false};
    bool objectSecured{false};
    Pose targetPose;
    Pose toolPose;
};

struct SkillOutput {
    SkillStatus status{SkillStatus::RUNNING};
    TaskState state{TaskState::IDLE};
    TaskResult result{TaskResult::NONE};
    int targetId{-1};
    double gripper{1.0};
    bool active{false};
    bool approach{false};
    Vec3d eeOffset{Vec3d::Zero()};
    TargetLatchMode latch{TargetLatchMode::NONE};
    bool autoRetry{false};
    std::string detail;
};

struct Skill {
    virtual ~Skill() = default;
    virtual const char* name() const = 0;
    virtual void reset(double now) = 0;
    virtual SkillOutput entryOutput(const SkillInput& input) const = 0;
    virtual SkillOutput tick(const SkillInput& input) = 0;

protected:
    static double smoothStep_(double elapsed, double duration) {
        if (duration <= 1e-6) {
            return 1.0;
        }
        const double fraction = std::clamp(elapsed / duration, 0.0, 1.0);
        return fraction * fraction * (3.0 - 2.0 * fraction);
    }
    static bool normalizedOrientation_(const Pose& pose, Eigen::Quaterniond& orientation) {
        orientation = pose.orientation;
        if (!orientation.coeffs().allFinite() || orientation.squaredNorm() < 1e-6) {
            return false;
        }
        orientation.normalize();
        return true;
    }
    static SkillOutput runningOutput_(
        TaskState state,
        double gripper,
        bool active,
        bool approach,
        const char* detail,
        const Vec3d& eeOffset=Vec3d::Zero(),
        TargetLatchMode latch=TargetLatchMode::NONE
    ) {
        SkillOutput output;
        output.status = SkillStatus::RUNNING;
        output.state = state;
        output.result = TaskResult::NONE;
        output.gripper = gripper;
        output.active = active;
        output.approach = approach;
        output.eeOffset = eeOffset;
        output.latch = latch;
        output.detail = detail;
        return output;
    }
    static SkillOutput doneOutput_(SkillOutput output, const std::string& detail) {
        output.status = SkillStatus::DONE;
        output.result = TaskResult::SUCCESS;
        output.active = false;
        output.state = TaskState::DONE;
        output.detail = detail;
        return output;
    }
    static SkillOutput failedOutput_(SkillOutput output, TaskResult result, const std::string& detail, bool autoRetry=false) {
        output.status = SkillStatus::FAILED;
        output.state = TaskState::ABORT;
        output.result = result;
        output.active = false;
        output.autoRetry = autoRetry;
        output.detail = detail;
        return output;
    }
};

struct WaitAlignedSkillParams {
    double stableDuration{0.0};
    double timeout{5.0};
    double targetLostTimeout{0.5};
    double gripper{1.0};
};

class WaitAlignedSkill : public Skill {
public:
    WaitAlignedSkill(
        const std::string& name,
        TaskState state,
        bool approach,
        const std::string& detail,
        const WaitAlignedSkillParams& params
    )
        : name_(name)
        , state_(state)
        , approach_(approach)
        , detail_(detail)
        , params_(params)
    {}
    const char* name() const override {
        return name_.c_str();
    }
    void reset(double now) override {
        startTime_ = now;
        alignedSince_ = -1.0;
    }
    SkillOutput entryOutput(const SkillInput& input) const override {
        (void)input;
        return baseOutput_();
    }
    SkillOutput tick(const SkillInput& input) override {
        SkillOutput output = baseOutput_();
        const double elapsed = input.now - startTime_;
        if (!input.targetValid) {
            alignedSince_ = -1.0;
            if (input.targetAge > params_.targetLostTimeout) {
                return failedOutput_(output, TaskResult::RETRYABLE, "target lost", true);
            }
            if (elapsed > params_.timeout) {
                return failedOutput_(output, TaskResult::RETRYABLE, detail_ + " timeout", true);
            }
            return output;
        }
        if (elapsed > params_.timeout) {
            return failedOutput_(output, TaskResult::RETRYABLE, detail_ + " timeout", true);
        }
        if (input.aligned) {
            if (alignedSince_ < 0.0) {
                alignedSince_ = input.now;
            }
            if (input.now - alignedSince_ >= params_.stableDuration) {
                return doneOutput_(output, detail_ + " done");
            }
            return output;
        }
        alignedSince_ = -1.0;
        return output;
    }

private:
    SkillOutput baseOutput_() const {
        return runningOutput_(state_, params_.gripper, true, approach_, detail_.c_str());
    }

    std::string name_;
    TaskState state_;
    bool approach_;
    std::string detail_;
    WaitAlignedSkillParams params_;
    double startTime_{0.0};
    double alignedSince_{-1.0};
};

} // arc
