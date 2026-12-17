#pragma once

#include <manipulation/tasks/params.h>
#include <manipulation/tasks/profile.h>
#include <manipulation/skills/align.h>
#include <manipulation/skills/approach.h>
#include <manipulation/skills/close.h>
#include <manipulation/skills/contact.h>
#include <manipulation/skills/lift.h>
#include <manipulation/skills/place.h>
#include <manipulation/skills/reach.h>
#include <manipulation/skills/retreat.h>
#include <manipulation/skills/track.h>
#include <manipulation/skills/verify.h>

namespace arc {

class TaskFactory {
public:
    static TaskProfile build(const std::string& taskType, const TaskParams& params) {
        if (taskType.empty() || taskType == "grasp") {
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
        return buildGrasp_(params);
    }

private:
    static TaskProfile baseProfile_(const std::string& name, const TaskParams& params) {
        TaskProfile profile;
        profile.name = name;
        profile.gripperOpen = params.gripperOpen;
        profile.gripperClosed = params.gripperClosed;
        return profile;
    }
    static TaskProfile buildGrasp_(const TaskParams& params) {
        TaskProfile profile = baseProfile_("grasp", params);
        const GraspTaskParams& grasp = params.grasp;
        TrackSkillParams track;
        track.stableDuration = grasp.targetStableDuration;
        track.searchTimeout = grasp.approachTimeout;
        track.preGrasp = grasp.preGrasp;
        track.gripper = params.gripperOpen;
        profile.skills.push_back(std::make_unique<TrackSkill>(track));
        ApproachSkillParams approach;
        approach.timeout = grasp.approachTimeout;
        approach.targetLostTimeout = grasp.targetLostTimeout;
        approach.preGrasp = grasp.preGrasp;
        approach.gripper = params.gripperOpen;
        profile.skills.push_back(std::make_unique<ApproachSkill>(approach));
        AlignSkillParams align;
        align.stableDuration = grasp.alignStableDuration;
        align.timeout = grasp.alignTimeout;
        align.targetLostTimeout = grasp.targetLostTimeout;
        align.gripper = params.gripperOpen;
        profile.skills.push_back(std::make_unique<AlignSkill>(align));
        CloseSkillParams close;
        close.duration = grasp.closeTimeout;
        close.gripper = params.gripperClosed;
        profile.skills.push_back(std::make_unique<CloseSkill>(close));
        LiftSkillParams lift;
        lift.duration = grasp.liftDuration;
        lift.minDuration = grasp.minLiftDuration;
        lift.liftHeight = grasp.liftHeight;
        lift.gripper = params.gripperClosed;
        profile.skills.push_back(std::make_unique<LiftSkill>(lift));
        VerifySkillParams verify;
        verify.timeout = grasp.verifyTimeout;
        verify.liftHeight = grasp.liftHeight;
        verify.gripper = params.gripperClosed;
        profile.skills.push_back(std::make_unique<VerifySkill>(verify));
        PlaceSkillParams place;
        place.duration = grasp.placeDuration;
        place.liftHeight = grasp.liftHeight;
        place.gripper = params.gripperClosed;
        profile.skills.push_back(std::make_unique<PlaceSkill>(place));
        RetreatSkillParams retreat;
        retreat.startOffset = 0.0;
        retreat.endOffset = 0.0;
        retreat.duration = grasp.retreatDuration;
        retreat.holdDuration = 0.0;
        retreat.gripper = params.gripperOpen;
        retreat.goalMode = GoalMode::Grasp;
        profile.skills.push_back(std::make_unique<RetreatSkill>(retreat));
        profile.scriptConfig.autoRetry = true;
        profile.scriptConfig.maxRetries = grasp.maxRetries;
        profile.scriptConfig.retryDetail = "retry";
        profile.controlMode = TaskControlMode::FixedRate;
        return profile;
    }
    static TaskProfile buildPress_(const TaskParams& params) {
        TaskProfile profile = baseProfile_("press_button", params);
        profile.controlMode = TaskControlMode::SyncedPoll;
        profile.usesTaskStatus = true;
        const ToolTaskParams& tool = params.tool;
        ReachSkillParams reach;
        reach.approachDistance = tool.reachOffset;
        reach.stableDuration = tool.reachStableDuration;
        reach.timeout = tool.reachTimeout;
        reach.targetLostTimeout = tool.targetLostTimeout;
        reach.gripper = params.gripperOpen;
        profile.skills.push_back(std::make_unique<ReachSkill>(reach));
        ContactSkillParams contact;
        contact.startOffset = -tool.reachOffset;
        contact.endOffset = tool.contactDepth;
        contact.engageDuration = tool.contactDuration;
        contact.stableDuration = tool.contactStableDuration;
        contact.holdDuration = tool.contactHoldDuration;
        contact.timeout = tool.contactTimeout;
        contact.targetLostTimeout = tool.targetLostTimeout;
        contact.alongTolerance = tool.contactAlongTolerance;
        contact.lateralTolerance = tool.contactLateralTolerance;
        contact.rotationTolerance = tool.contactRotationTolerance;
        contact.completeOnTaskSuccess = tool.contactUseTaskSuccess;
        contact.gripper = params.gripperClosed;
        profile.skills.push_back(std::make_unique<ContactSkill>(contact));
        RetreatSkillParams retreat;
        retreat.startOffset = tool.contactDepth;
        retreat.endOffset = -tool.retreatDistance;
        retreat.duration = tool.retreatDuration;
        retreat.gripper = params.gripperOpen;
        profile.skills.push_back(std::make_unique<RetreatSkill>(retreat));
        return profile;
    }
    static TaskProfile buildPull_(const TaskParams& params) {
        TaskProfile profile = baseProfile_("pull_lever", params);
        profile.controlMode = TaskControlMode::SyncedPoll;
        profile.usesTaskStatus = true;
        const ToolTaskParams& tool = params.tool;
        ReachSkillParams reach;
        reach.approachDistance = tool.reachOffset;
        reach.endOffsetInTarget = tool.pullLeverStartOffset;
        reach.stableDuration = tool.reachStableDuration;
        reach.timeout = tool.reachTimeout;
        reach.targetLostTimeout = tool.targetLostTimeout;
        reach.gripper = params.gripperClosed;
        profile.skills.push_back(std::make_unique<ReachSkill>(reach));
        ContactSkillParams insert;
        insert.useLocalOffsets = true;
        insert.startLocalOffset = tool.pullLeverStartOffset + Vec3d(0.0, 0.0, tool.reachOffset);
        insert.endLocalOffset = tool.pullLeverStartOffset;
        insert.engageDuration = tool.contactDuration;
        insert.stableDuration = tool.contactStableDuration;
        insert.holdDuration = tool.contactHoldDuration;
        insert.timeout = tool.contactTimeout;
        insert.targetLostTimeout = tool.targetLostTimeout;
        insert.alongTolerance = tool.contactAlongTolerance;
        insert.lateralTolerance = tool.contactLateralTolerance;
        insert.rotationTolerance = tool.contactRotationTolerance;
        insert.gripper = params.gripperClosed;
        profile.skills.push_back(std::make_unique<ContactSkill>(insert));
        ContactSkillParams contact;
        contact.useLocalOffsets = true;
        contact.startLocalOffset = tool.pullLeverStartOffset;
        const Vec3d pullDirection = tool.pullLeverDirection.norm() > 1e-6
            ? Vec3d(tool.pullLeverDirection.normalized()) : Vec3d(0.0, -1.0, -0.4).normalized();
        contact.endLocalOffset = tool.pullLeverStartOffset + tool.pullLeverDistance * pullDirection;
        contact.engageDuration = tool.pullLeverDuration;
        contact.stableDuration = tool.contactStableDuration;
        contact.holdDuration = tool.contactHoldDuration;
        contact.timeout = tool.pullLeverTimeout;
        contact.targetLostTimeout = tool.targetLostTimeout;
        contact.completeOnTaskSuccess = tool.contactUseTaskSuccess;
        contact.gripper = params.gripperClosed;
        profile.skills.push_back(std::make_unique<ContactSkill>(contact));
        RetreatSkillParams retreat;
        retreat.useLocalOffsets = true;
        retreat.startLocalOffset = contact.endLocalOffset;
        retreat.endLocalOffset = contact.endLocalOffset + Vec3d(0.0, 0.0, tool.retreatDistance);
        retreat.duration = tool.retreatDuration;
        retreat.gripper = params.gripperOpen;
        profile.skills.push_back(std::make_unique<RetreatSkill>(retreat));
        return profile;
    }
    static TaskProfile buildPush_(const TaskParams& params) {
        TaskProfile profile = baseProfile_("push_slider", params);
        profile.controlMode = TaskControlMode::SyncedPoll;
        profile.usesTaskStatus = true;
        profile.hasIntegralAxisOverride = true;
        profile.toolIntegralAxisInTarget = params.pushSliderIntegralAxis;
        const ToolTaskParams& tool = params.tool;
        ReachSkillParams reach;
        reach.approachDistance = tool.reachOffset;
        reach.endOffsetInTarget = tool.pushSliderStartOffset;
        reach.stableDuration = tool.reachStableDuration;
        reach.timeout = tool.reachTimeout;
        reach.targetLostTimeout = tool.targetLostTimeout;
        reach.gripper = params.gripperClosed;
        profile.skills.push_back(std::make_unique<ReachSkill>(reach));
        ContactSkillParams insert;
        insert.useLocalOffsets = true;
        insert.startLocalOffset = tool.pushSliderStartOffset + Vec3d(0.0, 0.0, tool.reachOffset);
        insert.endLocalOffset = tool.pushSliderStartOffset;
        insert.engageDuration = tool.contactDuration;
        insert.stableDuration = tool.contactStableDuration;
        insert.holdDuration = tool.contactHoldDuration;
        insert.timeout = tool.contactTimeout;
        insert.targetLostTimeout = tool.targetLostTimeout;
        insert.alongTolerance = tool.contactAlongTolerance;
        insert.lateralTolerance = tool.contactLateralTolerance;
        insert.rotationTolerance = tool.contactRotationTolerance;
        insert.gripper = params.gripperClosed;
        profile.skills.push_back(std::make_unique<ContactSkill>(insert));
        ContactSkillParams contact;
        contact.useLocalOffsets = true;
        contact.startLocalOffset = tool.pushSliderStartOffset;
        const Vec3d pushDirection = tool.pushSliderDirection.norm() > 1e-6
            ? Vec3d(tool.pushSliderDirection.normalized()) : Vec3d(-1.0, 0.0, 0.0);
        contact.endLocalOffset = tool.pushSliderStartOffset + tool.pushSliderDistance * pushDirection;
        contact.engageDuration = tool.pushSliderDuration;
        contact.stableDuration = tool.contactStableDuration;
        contact.holdDuration = tool.contactHoldDuration;
        contact.timeout = tool.pushSliderTimeout;
        contact.targetLostTimeout = tool.targetLostTimeout;
        contact.completeOnTaskSuccess = tool.contactUseTaskSuccess;
        contact.gripper = params.gripperClosed;
        profile.skills.push_back(std::make_unique<ContactSkill>(contact));
        RetreatSkillParams retreat;
        retreat.useLocalOffsets = true;
        retreat.startLocalOffset = contact.endLocalOffset;
        retreat.endLocalOffset = contact.endLocalOffset + Vec3d(0.0, 0.0, tool.retreatDistance);
        retreat.duration = tool.retreatDuration;
        retreat.gripper = params.gripperOpen;
        profile.skills.push_back(std::make_unique<RetreatSkill>(retreat));
        return profile;
    }
};

} // arc