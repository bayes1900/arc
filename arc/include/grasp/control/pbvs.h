#pragma once

#include <base/iarc.h>
#include <grasp/core/graspdata.h>
#include <grasp/core/graspgeometry.h>

namespace arc {

struct PbvsParams {
    double positionGain{1.5};
    double rotationGain{1.5};
    double maxLinearSpeed{0.25};
    double maxAngularSpeed{0.5};
    double positionDeadband{0.002};
    double rotationDeadband{0.01};
    double preGraspOffset{0.12};
    double positionTolerance{0.015};
    double rotationTolerance{0.035};
};

class PbvsController {
public:
    explicit PbvsController(const PbvsParams& params = PbvsParams())
        : params_(params)
    {}

    const PbvsParams& params() const {
        return params_;
    }

    Eigen::Isometry3d desiredEePose(
        const GraspTarget& target,
        const Eigen::Isometry3d& graspOffset,
        bool preGrasp
    ) const {
        Eigen::Isometry3d desired = target.pose * graspOffset;
        if (preGrasp) {
            desired.translation() += target.pose.linear().col(2) * params_.preGraspOffset;
        }
        return desired;
    }

    MpcReference computeReference(
        const EeState& current,
        const Vec4d& joint,
        const Eigen::Isometry3d& desired,
        double dt,
        double positionHorizon = 0.64
    ) const {
        (void)dt;
        MpcReference reference;
        reference.joint = joint;
        reference.gripper = current.gripper;

        Vec3d positionError = desired.translation() - current.position;
        if (positionError.norm() < params_.positionDeadband) {
            positionError.setZero();
        }
        Vec3d linearVelocity = params_.positionGain * positionError;
        if (linearVelocity.norm() > params_.maxLinearSpeed) {
            linearVelocity = linearVelocity.normalized() * params_.maxLinearSpeed;
        }

        Vec3d rotationErrorValue = rotationError(
            desired.linear(), current.orientation.toRotationMatrix());
        if (rotationErrorValue.norm() < params_.rotationDeadband) {
            rotationErrorValue.setZero();
        }
        Vec3d angularVelocity = params_.rotationGain * rotationErrorValue;
        if (angularVelocity.norm() > params_.maxAngularSpeed) {
            angularVelocity = angularVelocity.normalized() * params_.maxAngularSpeed;
        }

        reference.eePosition = current.position + linearVelocity * positionHorizon;
        if (angularVelocity.norm() > 1e-12) {
            const Eigen::Quaterniond delta(Eigen::AngleAxisd(
                angularVelocity.norm() * positionHorizon, angularVelocity.normalized()));
            reference.eeOrientation = (delta * current.orientation).normalized();
        } else {
            reference.eeOrientation = current.orientation;
        }
        return reference;
    }

    bool converged(const EeState& current, const Eigen::Isometry3d& desired) const {
        const double positionError = (desired.translation() - current.position).norm();
        const double rotationErrorValue = rotationError(
            desired.linear(), current.orientation.toRotationMatrix()).norm();
        return positionError <= params_.positionTolerance
            && rotationErrorValue <= params_.rotationTolerance;
    }

private:
    PbvsParams params_;
};

} // arc
