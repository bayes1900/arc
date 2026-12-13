#pragma once

#include <grasp/core/graspdata.h>

#include <algorithm>

namespace arc {

class MpcReferenceAdapter {
public:
    explicit MpcReferenceAdapter(const GraspParams& grasp)
        : grasp_(grasp)
    {}

    MpcReferenceSequence buildSequence(
        const TaskTrajectory& trajectory,
        const Vec4d& preferredJoint
    ) const {
        MpcReferenceSequence sequence;
        const int count = std::max(
            1, std::min(trajectory.count, kMpcHorizon + 1));
        for (int i = 0; i < count; ++ i) {
            const ToolWaypoint& tool = trajectory.toolWaypoints[i];
            const BaseAnchor& base = trajectory.baseAnchors[i];
            const Vec3d toolArm = tool.toolOrientation * grasp_.toolOffset;
            MpcReference& reference = sequence[i];
            reference.eePosition = tool.toolPosition - toolArm;
            reference.eeVelocity.setZero();
            reference.eeOrientation = tool.toolOrientation;
            reference.joint = preferredJoint;
            reference.basePosition = base.position;
            reference.baseVelocity.setZero();
            reference.baseYaw = base.yaw;
            reference.baseYawRate = 0.0;
        }
        for (int i = count; i <= kMpcHorizon; ++ i) {
            sequence[i] = sequence[count - 1];
        }
        return sequence;
    }

private:
    GraspParams grasp_;
};

} // arc