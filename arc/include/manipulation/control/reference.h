#pragma once

#include <base/iarc.h>
#include <manipulation/core/data.h>

namespace arc {

class MpcReferenceAdapter {
public:
    MpcReferenceAdapter(const Eigen::Isometry3d& eeToTool)
        : eeToTool_(eeToTool)
        , toolToEe_(eeToTool.inverse())
    {}
    MpcReferenceSequence buildSequence(const TaskTrajectory& trajectory, const Vec4d& preferredJoint) const {
        MpcReferenceSequence sequence;
        for (int i = 0; i <= kMpcHorizon; ++ i) {
            const Pose& tool = trajectory.toolWaypoints[i];
            const BaseAnchor& base = trajectory.baseAnchors[i];
            Eigen::Isometry3d toolPose = Eigen::Isometry3d::Identity();
            toolPose.linear() = tool.orientation.toRotationMatrix();
            toolPose.translation() = tool.position;
            const Eigen::Isometry3d eePose = toolPose * toolToEe_;
            MpcReference& reference = sequence[i];
            reference.eePose.position = eePose.translation();
            reference.eePose.orientation = Eigen::Quaterniond(eePose.linear()).normalized();
            reference.joint = preferredJoint;
            reference.basePosition = base.position;
            reference.baseOrientation = misc::quaternionFromRpy(0.0, 0.0, base.yaw);
        }
        for (int i = 0; i <= kMpcHorizon; ++ i) {
            const int next = i < kMpcHorizon ? i + 1 : kMpcHorizon;
            const int prev = i < kMpcHorizon ? i : kMpcHorizon - 1;
            const double dt = trajectory.nodeTimes[next] - trajectory.nodeTimes[prev];
            if (std::isfinite(dt) && dt > 1e-6) {
                sequence[i].eeVelocity = (trajectory.toolWaypoints[next].position - trajectory.toolWaypoints[prev].position) / dt;
                sequence[i].baseVelocity = (sequence[next].basePosition - sequence[prev].basePosition) / dt;
                const double yawRate = misc::wrapAngle(trajectory.baseAnchors[next].yaw - trajectory.baseAnchors[prev].yaw) / dt;
                sequence[i].baseAngularVelocity = Vec3d(0.0, 0.0, yawRate);
            }
        }
        return sequence;
    }

private:
    Eigen::Isometry3d eeToTool_;
    Eigen::Isometry3d toolToEe_;
};

} // arc
