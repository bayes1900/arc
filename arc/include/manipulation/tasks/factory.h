#pragma once

#include <base/iarc.h>
#include <manipulation/config/tasks.h>
#include <manipulation/tasks/profile.h>
#include <manipulation/tasks/skills/align.h>
#include <manipulation/tasks/skills/approach.h>
#include <manipulation/tasks/skills/close.h>
#include <manipulation/tasks/skills/contact.h>
#include <manipulation/tasks/skills/lift.h>
#include <manipulation/tasks/skills/place.h>
#include <manipulation/tasks/skills/reach.h>
#include <manipulation/tasks/skills/retreat.h>
#include <manipulation/tasks/skills/track.h>
#include <manipulation/tasks/skills/verify.h>

namespace arc {

class TaskFactory {
public:
    static TaskProfile build(const std::string& taskType, const TasksConfig& params) {
        if (taskType == "grasp") {
            return buildGrasp_(params);
        }
        if (taskType == "press_button") {
            return buildPress_(params);
        }
        if (taskType == "pull_lever") {
            return buildPull_(params);
        }
        if (taskType == "push_slider") {
            return buildPush_(params);
        }
        throw std::invalid_argument("unknown task_type: " + taskType);
    }

private:
    static GoalTolerance tolerance_(double position, double rotation) {
        GoalTolerance tolerance;
        tolerance.position = position;
        tolerance.rotation = rotation;
        return tolerance;
    }
    static GoalSpec graspGoalSpec_(const GraspTaskConfig& grasp) {
        GoalSpec spec;
        spec.targetOffset = grasp.graspOffset();
        spec.approachAxisInTarget = grasp.approachAxisInTarget;
        spec.approachOffset = grasp.approachOffset;
        spec.lockTargetYaw = grasp.lockTargetYaw;
        spec.alignTolerance = tolerance_(grasp.alignPositionTolerance, grasp.alignRotationTolerance);
        spec.approachTolerance = tolerance_(grasp.approachPositionTolerance, grasp.approachRotationTolerance);
        return spec;
    }
    static GoalSpec toolGoalSpec_(const ToolTaskConfig& tool) {
        GoalSpec spec;
        spec.alignTolerance = tolerance_(tool.positionTolerance, tool.rotationTolerance);
        spec.approachTolerance = spec.alignTolerance;
        return spec;
    }
    static TaskProfile baseProfile_(const TasksConfig& params) {
        TaskProfile profile;
        profile.gripper = params.gripper;
        return profile;
    }
    static TaskProfile buildGrasp_(const TasksConfig& params) {
        TaskProfile profile = baseProfile_(params);
        const GraspTaskConfig& grasp = params.grasp;
        profile.usesObjectVerifier = true;
        profile.goal = graspGoalSpec_(grasp);
        profile.verify = grasp.verify;
        TrackSkillParams track;
        track.stableDuration = grasp.targetStableDuration;
        track.searchTimeout = grasp.approachTimeout;
        track.approach = grasp.approach;
        track.gripper = params.gripper.open;
        profile.skills.push_back(std::make_unique<TrackSkill>(track));
        ApproachSkillParams approach;
        approach.timeout = grasp.approachTimeout;
        approach.targetLostTimeout = grasp.targetLostTimeout;
        approach.approach = grasp.approach;
        approach.gripper = params.gripper.open;
        profile.skills.push_back(std::make_unique<ApproachSkill>(approach));
        AlignSkillParams align;
        align.stableDuration = grasp.alignStableDuration;
        align.timeout = grasp.alignTimeout;
        align.targetLostTimeout = grasp.targetLostTimeout;
        align.gripper = params.gripper.open;
        profile.skills.push_back(std::make_unique<AlignSkill>(align));
        CloseSkillParams close;
        close.duration = grasp.closeTimeout;
        close.gripper = params.gripper.closed;
        profile.skills.push_back(std::make_unique<CloseSkill>(close));
        LiftSkillParams lift;
        lift.duration = grasp.liftDuration;
        lift.minDuration = grasp.minLiftDuration;
        lift.liftHeight = grasp.liftHeight;
        lift.gripper = params.gripper.closed;
        profile.skills.push_back(std::make_unique<LiftSkill>(lift));
        VerifySkillParams verify;
        verify.timeout = grasp.verifyTimeout;
        verify.liftHeight = grasp.liftHeight;
        verify.gripper = params.gripper.closed;
        profile.skills.push_back(std::make_unique<VerifySkill>(verify));
        PlaceSkillParams place;
        place.duration = grasp.placeDuration;
        place.liftHeight = grasp.liftHeight;
        place.gripper = params.gripper.closed;
        profile.skills.push_back(std::make_unique<PlaceSkill>(place));
        const Vec3d graspAxis = normalizedAxis_(grasp.approachAxisInTarget, "task approach axis must be non-zero");
        RetreatSkillParams retreat;
        retreat.startLocalOffset = Vec3d::Zero();
        retreat.endLocalOffset = -graspAxis * grasp.approachOffset;
        retreat.duration = grasp.retreatDuration;
        retreat.holdDuration = 0.0;
        retreat.gripper = params.gripper.open;
        retreat.latch = TargetLatchMode::HOLD;
        profile.skills.push_back(std::make_unique<RetreatSkill>(retreat));
        profile.scriptConfig.autoRetry = true;
        profile.scriptConfig.maxRetries = grasp.maxRetries;
        profile.scriptConfig.retryDetail = "retry";
        return profile;
    }
    static TaskProfile buildPress_(const TasksConfig& params) {
        TaskProfile profile = baseProfile_(params);
        profile.goal = toolGoalSpec_(params.tool);
        const ToolTaskConfig& tool = params.tool;
        const ContactConfig& contactParams = tool.contact;
        profile.skills.push_back(std::make_unique<ReachSkill>(
            makeReach_(params, Vec3d::Zero(), params.gripper.open)));
        const Vec3d approachAxis = normalizedAxis_(tool.approachAxisInTarget, "task approach axis must be non-zero");
        profile.skills.push_back(std::make_unique<ContactSkill>(makeContact_(
            params, -approachAxis * tool.reachOffset, approachAxis * contactParams.depth,
            contactParams.duration, contactParams.timeout, params.gripper.closed)));
        profile.skills.push_back(std::make_unique<RetreatSkill>(makeToolRetreat_(
            params, approachAxis * contactParams.depth, -approachAxis * tool.retreatDistance)));
        return profile;
    }
    static Vec3d normalizedAxis_(const Vec3d& axis, const char* message) {
        if (!axis.allFinite() || axis.norm() <= 1e-6) {
            throw std::invalid_argument(message);
        }
        return Vec3d(axis.normalized());
    }
    static ReachSkillParams makeReach_(const TasksConfig& params, const Vec3d& endOffset, double gripper) {
        const ToolTaskConfig& tool = params.tool;
        ReachSkillParams reach;
        reach.approachAxisInTarget = tool.approachAxisInTarget;
        reach.approachDistance = tool.reachOffset;
        reach.endOffsetInTarget = endOffset;
        reach.stableDuration = tool.reachStableDuration;
        reach.timeout = tool.reachTimeout;
        reach.targetLostTimeout = tool.targetLostTimeout;
        reach.gripper = gripper;
        return reach;
    }
    static ContactSkillParams makeContact_(const TasksConfig& params, const Vec3d& startLocalOffset,
        const Vec3d& endLocalOffset, double duration, double timeout, double gripper) {
        const ToolTaskConfig& tool = params.tool;
        const ContactConfig& contactParams = tool.contact;
        ContactSkillParams contact;
        contact.startLocalOffset = startLocalOffset;
        contact.endLocalOffset = endLocalOffset;
        contact.engageDuration = duration;
        contact.stableDuration = contactParams.stableDuration;
        contact.holdDuration = contactParams.holdDuration;
        contact.timeout = timeout;
        contact.targetLostTimeout = tool.targetLostTimeout;
        contact.alongTolerance = contactParams.alongTolerance;
        contact.lateralTolerance = contactParams.lateralTolerance;
        contact.rotationTolerance = contactParams.rotationTolerance;
        contact.gripper = gripper;
        return contact;
    }
    static RetreatSkillParams makeToolRetreat_(
        const TasksConfig& params, const Vec3d& startLocalOffset, const Vec3d& endLocalOffset) {
        RetreatSkillParams retreat;
        retreat.startLocalOffset = startLocalOffset;
        retreat.endLocalOffset = endLocalOffset;
        retreat.duration = params.tool.retreatDuration;
        retreat.gripper = params.gripper.open;
        retreat.latch = TargetLatchMode::HOLD;
        return retreat;
    }
    static TaskProfile buildLocalContactTask_(const TasksConfig& params, const Vec3d& startOffset,
        const Vec3d& direction, double distance, double duration, double timeout) {
        TaskProfile profile = baseProfile_(params);
        profile.goal = toolGoalSpec_(params.tool);
        const ToolTaskConfig& tool = params.tool;
        const ContactConfig& contactParams = tool.contact;
        const Vec3d approachAxis = normalizedAxis_(tool.approachAxisInTarget,
            "task approach axis must be non-zero");
        profile.skills.push_back(std::make_unique<ReachSkill>(
            makeReach_(params, startOffset, params.gripper.closed)));
        profile.skills.push_back(std::make_unique<ContactSkill>(makeContact_(params,
            startOffset - approachAxis * tool.reachOffset, startOffset,
            contactParams.duration, contactParams.timeout, params.gripper.closed)));
        const Vec3d endOffset = startOffset
            + distance * normalizedAxis_(direction, "task direction must be non-zero");
        profile.skills.push_back(std::make_unique<ContactSkill>(makeContact_(
            params, startOffset, endOffset, duration, timeout, params.gripper.closed)));
        profile.skills.push_back(std::make_unique<RetreatSkill>(makeToolRetreat_(
            params, endOffset, endOffset - approachAxis * tool.retreatDistance)));
        return profile;
    }
    static TaskProfile buildPull_(const TasksConfig& params) {
        const PullLeverConfig& lever = params.tool.pullLever;
        return buildLocalContactTask_(params, lever.startOffset, lever.direction,
            lever.distance, lever.duration, lever.timeout);
    }
    static TaskProfile buildPush_(const TasksConfig& params) {
        const PushSliderConfig& slider = params.tool.pushSlider;
        return buildLocalContactTask_(params, slider.startOffset, slider.direction,
            slider.distance, slider.duration, slider.timeout);
    }
};

} // arc