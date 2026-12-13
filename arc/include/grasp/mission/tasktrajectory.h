#pragma once

#include <grasp/core/graspdata.h>

namespace arc {

struct TaskTrajectoryInput {
    Vec3d startToolPosition{Vec3d::Zero()};
    Eigen::Quaterniond startToolOrientation{1.0, 0.0, 0.0, 0.0};
    Vec3d startToolVelocity{Vec3d::Zero()};
    Vec3d startBasePosition{Vec3d::Zero()};
    Vec3d startBaseVelocity{Vec3d::Zero()};
    double startBaseYaw{0.0};
    double startBaseYawRate{0.0};
    GraspGoal goal;
    GraspState phase{GraspState::IDLE};
    std::array<double, kMpcHorizon + 1> nodeTimes{};
};

class TaskTrajectoryBuilder {
public:
    virtual ~TaskTrajectoryBuilder() = default;

    virtual TaskTrajectory build(const TaskTrajectoryInput& input) = 0;
};

} // arc