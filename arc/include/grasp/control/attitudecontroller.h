#pragma once

#include <base/iarc.h>
#include <grasp/core/graspdata.h>
#include <grasp/core/graspgeometry.h>

namespace arc {

struct AttitudeControllerParams {
    double maxTilt{0.5};
    double minThrust{0.0};
    double maxThrust{92.0};
    double minForceNorm{0.1};
};

struct AttitudeSetpoint {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    Eigen::Quaterniond orientation{1.0, 0.0, 0.0, 0.0};
    double thrust{0.0};
    bool valid{false};
};

class AttitudeController {
public:
    explicit AttitudeController(const AttitudeControllerParams& params = AttitudeControllerParams())
        : params_(params)
    {}

    const AttitudeControllerParams& params() const {
        return params_;
    }

    AttitudeSetpoint compute(const Vec3d& forceWorld, double yaw) const {
        AttitudeSetpoint setpoint;
        if (!forceWorld.allFinite() || forceWorld.norm() < params_.minForceNorm) {
            return setpoint;
        }

        Vec3d b3 = forceWorld.normalized();
        const double tilt = std::acos(clampValue(b3.z(), -1.0, 1.0));
        if (tilt > params_.maxTilt) {
            Vec3d horizontal(b3.x(), b3.y(), 0.0);
            if (horizontal.norm() < 1e-6) {
                horizontal = Vec3d::UnitX();
            } else {
                horizontal.normalize();
            }
            b3 = horizontal * std::sin(params_.maxTilt)
                + Vec3d(0.0, 0.0, std::cos(params_.maxTilt));
        }

        Vec3d b1(std::cos(yaw), std::sin(yaw), 0.0);
        Vec3d b2 = b3.cross(b1);
        if (b2.norm() < 1e-6) {
            b1 = Vec3d::UnitX();
            b2 = b3.cross(b1);
        }
        b2.normalize();
        b1 = b2.cross(b3).normalized();

        Mat3d rotation;
        rotation.col(0) = b1;
        rotation.col(1) = b2;
        rotation.col(2) = b3;

        setpoint.orientation = Eigen::Quaterniond(rotation);
        setpoint.orientation.normalize();
        setpoint.thrust = clampValue(
            forceWorld.dot(b3), params_.minThrust, params_.maxThrust);
        setpoint.valid = true;
        return setpoint;
    }

private:
    AttitudeControllerParams params_;
};

} // arc
