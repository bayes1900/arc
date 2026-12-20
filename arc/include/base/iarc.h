#pragma once

#include <base/base.h>
#include <base/misc.h>

namespace arc {

struct OdomState {
    Eigen::Vector3d pos{Eigen::Vector3d::Zero()};
    Eigen::Vector3d vel{Eigen::Vector3d::Zero()};
    Eigen::Vector3d acc{Eigen::Vector3d::Zero()};
    Eigen::Vector3d yaw{Eigen::Vector3d::Zero()};
};

struct Pose {
    Vec3d position{Vec3d::Zero()};
    Eigen::Quaterniond orientation{1.0, 0.0, 0.0, 0.0};
};

} // arc
