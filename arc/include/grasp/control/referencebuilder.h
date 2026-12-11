#pragma once

#include <base/iarc.h>
#include <grasp/core/graspdata.h>
#include <grasp/mpc/eemodel.h>

namespace arc {

struct ReferenceBuilderParams {
    Eigen::Isometry3d graspOffset{Eigen::Isometry3d::Identity()};
    double minBaseHeight{0.3};
    double preGraspOffset{0.12};
    bool lockTargetYaw{false};
    double stationSlew{0.2};
    double maxLinearSpeed{0.25};
    double maxAngularSpeed{0.5};
};

class ReferenceBuilder {
public:
    ReferenceBuilder(const ReferenceBuilderParams& params, const GraspParams& grasp)
        : params_(params)
        , grasp_(grasp)
        , kinematics_(grasp)
    {
        computeHomeOffset_();
        reset();
    }

public:
    bool hasStation() const {
        return hasStation_;
    }
    const Vec3d& station() const {
        return station_;
    }
    double stationYaw() const {
        return stationYaw_;
    }
    bool hasEeReference() const {
        return hasEeReference_;
    }
    const Vec3d& eeReference() const {
        return eeReference_;
    }
    const Eigen::Quaterniond& orientationReference() const {
        return orientationReference_;
    }
    const Vec3d& stationVelocity() const {
        return stationVelocity_;
    }
    Vec3d toolReference() const {
        return eeReference_ + orientationReference_ * grasp_.toolOffset;
    }
    Vec3d toolVelocity() const {
        return eeVelocity_;
    }

public:
    void reset() {
        hasStation_ = false;
        station_.setZero();
        stationYaw_ = 0.0;
        stationVelocity_.setZero();
        hasEeReference_ = false;
        eeReference_.setZero();
        eeVelocity_.setZero();
        previousEeReference_.setZero();
        orientationReference_.setIdentity();
    }
    bool updateStation(const GraspTarget& target, bool preGrasp, double baseYaw,
                       const Vec3d& basePosition, double dt, const Vec3d& eeOffset = Vec3d::Zero()) {
        const Eigen::Isometry3d desired = desiredEePose(target, preGrasp, eeOffset, baseYaw);
        const Mat3d yawRotation = misc::rotationFromRpy(0.0, 0.0, baseYaw);
        const Vec3d targetStation = desired.translation() - yawRotation * homeEeOffset_;
        if (targetStation.z() < params_.minBaseHeight) {
            return false;
        }
        if (!hasStation_) {
            station_ = basePosition;
            stationYaw_ = baseYaw;
            hasStation_ = true;
        }
        const Vec3d previousStation = station_;
        const Vec3d error = targetStation - station_;
        const double maxStep = params_.stationSlew * std::max(dt, 0.0);
        if (error.norm() <= maxStep) {
            station_ = targetStation;
        } else if (maxStep > 0.0) {
            station_ += error.normalized() * maxStep;
        }
        if (dt > 0.0) {
            stationVelocity_ = (station_ - previousStation) / dt;
            misc::clampNorm(stationVelocity_, params_.stationSlew);
        } else {
            stationVelocity_.setZero();
        }
        return true;
    }
    Eigen::Isometry3d desiredToolPose(const GraspTarget& target, bool preGrasp, const Vec3d& eeOffset, double baseYaw) const {
        Eigen::Isometry3d desired = target.pose * params_.graspOffset;
        if (preGrasp) {
            desired.translation() += target.pose.linear().col(2) * params_.preGraspOffset;
        }
        desired.translation() += eeOffset;
        if (params_.lockTargetYaw) {
            const double targetYaw = misc::rpyFromQuaternion(Eigen::Quaterniond(target.pose.linear()))[2];
            desired.linear() = misc::rotationFromRpy(0.0, 0.0, baseYaw - targetYaw) * desired.linear();
        }
        return desired;
    }
    Eigen::Isometry3d desiredEePose(const GraspTarget& target, bool preGrasp, const Vec3d& eeOffset, double baseYaw) const {
        Eigen::Isometry3d desired = desiredToolPose(target, preGrasp, eeOffset, baseYaw);
        desired.translation() -= desired.linear() * grasp_.toolOffset;
        return desired;
    }
    MpcReference build(const GraspTarget& target, bool preGrasp, const Vec3d& eeOffset, double dt) {
        const Eigen::Isometry3d desired = desiredEePose(target, preGrasp, eeOffset, stationYaw_);
        const Vec3d targetPosition = desired.translation();
        const Eigen::Quaterniond targetOrientation(desired.linear());
        if (!hasEeReference_) {
            const Mat3d yawRotation = misc::rotationFromRpy(0.0, 0.0, stationYaw_);
            const Vec3d homePosition = station_ + yawRotation * homeEeOffset_;
            eeReference_ = homePosition;
            orientationReference_ = targetOrientation.normalized();
            previousEeReference_ = eeReference_;
            hasEeReference_ = true;
            std::fprintf(stderr,
                "REF_INIT target=(%.3f,%.3f,%.3f) start=(%.3f,%.3f,%.3f) "
                "station=(%.3f,%.3f,%.3f) jump=%.3f targetGap=%.3f\n",
                targetPosition.x(), targetPosition.y(), targetPosition.z(),
                eeReference_.x(), eeReference_.y(), eeReference_.z(),
                station_.x(), station_.y(), station_.z(),
                (eeReference_ - homePosition).norm(),
                (targetPosition - eeReference_).norm());
        } else {
            const double dtSafe = std::max(dt, 0.0);
            const Vec3d positionError = targetPosition - eeReference_;
            const double maxStep = params_.maxLinearSpeed * dtSafe;
            if (positionError.norm() <= maxStep) {
                eeReference_ = targetPosition;
            } else if (maxStep > 0.0) {
                eeReference_ += positionError.normalized() * maxStep;
            }
            Eigen::Quaterniond orientationError = orientationReference_.conjugate() * targetOrientation;
            if (orientationError.w() < 0.0) {
                orientationError.coeffs() *= -1.0;
            }
            const double angle = 2.0 * std::acos(std::min(1.0, std::max(-1.0, orientationError.w())));
            const double maxAngle = params_.maxAngularSpeed * dtSafe;
            if (angle <= maxAngle) {
                orientationReference_ = targetOrientation.normalized();
            } else if (maxAngle > 0.0 && angle > 1e-9) {
                Vec3d axis = orientationError.vec();
                if (axis.norm() < 1e-9) {
                    axis = Vec3d::UnitZ();
                }
                axis.normalize();
                orientationReference_ = (orientationReference_ * Eigen::Quaterniond(Eigen::AngleAxisd(maxAngle, axis))) .normalized();
            }
        }
        const double dtSafe = std::max(dt, 0.0);
        if (dtSafe > 0.0) {
            eeVelocity_ = (eeReference_ - previousEeReference_) / dtSafe;
        } else {
            eeVelocity_.setZero();
        }
        previousEeReference_ = eeReference_;
        MpcReference reference;
        reference.eePosition = eeReference_;
        reference.eeVelocity = eeVelocity_;
        reference.eeOrientation = orientationReference_;
        reference.joint = grasp_.defaultJoint;
        reference.baseVelocity = stationVelocity_;
        reference.baseYaw = stationYaw_;
        return reference;
    }
    MpcReferenceSequence buildSequence(const TaskTrajectory& trajectory, double dt = 0.0) {
        MpcReferenceSequence sequence;
        const int count = std::max(1, std::min(trajectory.count, kMpcHorizon + 1));
        for (int i = 0; i < count; ++ i) {
            const ToolWaypoint& waypoint = trajectory.waypoints[i];
            const Vec3d toolArm = waypoint.toolOrientation * grasp_.toolOffset;
            MpcReference& reference = sequence[i];
            reference.eePosition = waypoint.toolPosition - toolArm;
            reference.eeVelocity = waypoint.toolLinearVelocity
                - waypoint.toolAngularVelocity.cross(toolArm);
            reference.eeOrientation = waypoint.toolOrientation;
            reference.joint = grasp_.defaultJoint;
            reference.baseVelocity = stationVelocity_;
            reference.baseYaw = stationYaw_;
        }
        for (int i = count; i <= kMpcHorizon; ++ i) {
            sequence[i] = sequence[count - 1];
        }

        const ToolWaypoint& first = trajectory.waypoints[0];
        const ToolWaypoint& second = trajectory.waypoints[count > 1 ? 1 : 0];
        const double firstStep = second.time - first.time;
        const double advance = dt > 0.0 ? dt : firstStep;
        int node = 0;
        while (node + 1 < count && trajectory.waypoints[node + 1].time <= advance) {
            ++ node;
        }
        const ToolWaypoint& before = trajectory.waypoints[node];
        const ToolWaypoint& after = trajectory.waypoints[
            std::min(node + 1, count - 1)];
        const double span = after.time - before.time;
        const double alpha = span > 0.0
            ? std::max(0.0, std::min(1.0, (advance - before.time) / span))
            : 1.0;
        const Vec3d toolPosition = before.toolPosition
            + alpha * (after.toolPosition - before.toolPosition);
        const Eigen::Quaterniond toolOrientation = before.toolOrientation.slerp(
            alpha, after.toolOrientation).normalized();
        const Vec3d toolVelocity = before.toolLinearVelocity
            + alpha * (after.toolLinearVelocity - before.toolLinearVelocity);
        const Vec3d toolAngularVelocity = before.toolAngularVelocity
            + alpha * (after.toolAngularVelocity - before.toolAngularVelocity);
        const Vec3d toolArm = toolOrientation * grasp_.toolOffset;
        eeReference_ = toolPosition - toolArm;
        orientationReference_ = toolOrientation;
        eeVelocity_ = toolVelocity - toolAngularVelocity.cross(toolArm);
        previousEeReference_ = sequence[0].eePosition;
        hasEeReference_ = true;
        return sequence;
    }

private:
    void computeHomeOffset_() {
        UamState homeState;
        homeState.position.setZero();
        homeState.orientation.setIdentity();
        homeState.jointPosition = grasp_.defaultJoint;
        homeEeOffset_ = kinematics_.baseToEe(homeState).translation();
    }

private:
    ReferenceBuilderParams params_;
    GraspParams grasp_;
    UamKinematics kinematics_;
    Vec3d homeEeOffset_{Vec3d::Zero()};
    bool hasStation_{false};
    Vec3d station_{Vec3d::Zero()};
    double stationYaw_{0.0};
    bool hasEeReference_{false};
    Vec3d eeReference_{Vec3d::Zero()};
    Vec3d eeVelocity_{Vec3d::Zero()};
    Vec3d previousEeReference_{Vec3d::Zero()};
    Vec3d stationVelocity_{Vec3d::Zero()};
    Eigen::Quaterniond orientationReference_{Eigen::Quaterniond::Identity()};
};

} // arc
