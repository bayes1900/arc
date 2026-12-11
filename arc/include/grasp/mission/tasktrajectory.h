#pragma once

#include <grasp/core/graspdata.h>

namespace arc {

class TaskTrajectoryBuilder {
public:
    virtual ~TaskTrajectoryBuilder() = default;

    virtual TaskTrajectory build(
        const Vec3d& startToolPosition,
        const Eigen::Quaterniond& startToolOrientation,
        const Vec3d& startToolVelocity,
        const Eigen::Isometry3d& goalToolPose,
        const Vec3d& goalToolVelocity,
        const GraspTarget& target,
        GraspState phase,
        const std::array<double, kMpcHorizon + 1>& nodeTimes
    ) = 0;
};

} // arc