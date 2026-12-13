#pragma once

#include <base/iarc.h>
#include <grasp/core/graspdata.h>
#include <base/misc.h>

namespace arc {

struct TargetTrackerParams {
    double maxMeasurementAge{0.3};
    double maxUpdateGap{1.0};
    double maxPositionJump{0.08};
    double maxOrientationJump{0.6};
    double positionGain{0.9};
    double velocityGain{0.3};
    double measurementVelocityGain{0.0};
    double orientationGain{0.9};
    double angularVelocityGain{0.3};
    double maxPredictionHorizon{0.1};
    double maxLinearVelocity{1.0};
    double maxAngularVelocity{1.0};
    int maxLostFrames{3};
};

class TargetTracker {
public:
    explicit TargetTracker(const TargetTrackerParams& params = TargetTrackerParams())
        : params_(params)
    {}
    bool update(const GraspTarget& measurement, double now) {
        const double measurementAge = std::max(measurement.age, now - measurement.stamp);
        if (!measurement.valid || measurementAge > params_.maxMeasurementAge) {
            return markLost_();
        }
        if (!initialized_) {
            return startTracking_(measurement, measurementAge, false);
        }
        const double dt = measurement.stamp - lastStamp_;
        if (dt <= 1e-4) {
            return false;
        }
        if (dt > params_.maxUpdateGap) {
            return startTracking_(measurement, measurementAge, true);
        }
        if (isOutlier_(measurement, dt)) {
            return markLost_();
        }
        GraspTarget predicted = predictedAt_(measurement.stamp);
        const Vec3d positionOld = predicted.pose.translation();
        const Vec3d positionMeasurement = measurement.pose.translation();
        const Vec3d positionNew = positionOld + params_.positionGain * (positionMeasurement - positionOld);
        const Vec3d velocityRaw = (positionNew - filtered_.pose.translation()) / dt;
        Vec3d velocityNew = filtered_.linearVelocity + params_.velocityGain * (velocityRaw - filtered_.linearVelocity);
        if (params_.measurementVelocityGain > 0.0
            && measurement.linearVelocity.allFinite()
            && measurement.linearVelocity.norm() > 1e-6
            && measurement.linearVelocity.norm() <= params_.maxLinearVelocity) {
            velocityNew += params_.measurementVelocityGain
                * (measurement.linearVelocity - velocityNew);
        }
        if (velocityNew.norm() > params_.maxLinearVelocity) {
            velocityNew = params_.maxLinearVelocity * velocityNew.normalized();
        }
        const Eigen::Quaterniond orientationOld(predicted.pose.linear());
        const Eigen::Quaterniond orientationMeasurement(measurement.pose.linear());
        Eigen::Quaterniond orientationNew = orientationOld.slerp(params_.orientationGain, orientationMeasurement);
        orientationNew.normalize();
        const Vec3d angularVelocityRaw = misc::rotationError(measurement.pose.linear(), orientationOld.toRotationMatrix()) / dt;
        Vec3d angularVelocityNew = filtered_.angularVelocity + params_.angularVelocityGain * (angularVelocityRaw - filtered_.angularVelocity);
        if (params_.measurementVelocityGain > 0.0
            && measurement.angularVelocity.allFinite()
            && measurement.angularVelocity.norm() > 1e-6
            && measurement.angularVelocity.norm() <= params_.maxAngularVelocity) {
            angularVelocityNew += params_.measurementVelocityGain
                * (measurement.angularVelocity - angularVelocityNew);
        }
        if (angularVelocityNew.norm() > params_.maxAngularVelocity) {
            angularVelocityNew = params_.maxAngularVelocity * angularVelocityNew.normalized();
        }
        filtered_.stamp = measurement.stamp;
        filtered_.targetId = measurement.targetId;
        filtered_.pose.translation() = positionNew;
        filtered_.pose.linear() = orientationNew.toRotationMatrix();
        filtered_.linearVelocity = velocityNew;
        filtered_.angularVelocity = angularVelocityNew;
        filtered_.age = measurementAge;
        filtered_.valid = true;

        lastStamp_ = measurement.stamp;
        lostFrames_ = 0;
        tracking_ = true;
        return true;
    }
    bool predicted(double now, GraspTarget& target) const {
        if (!tracking_ || !initialized_ || !filtered_.valid) {
            return false;
        }
        target = predictedAt_(now);
        target.age = std::max(0.0, now - filtered_.stamp);
        return true;
    }
    const GraspTarget& target() const {
        return filtered_;
    }
    bool tracking() const {
        return tracking_ && filtered_.valid;
    }
    void reset() {
        filtered_ = GraspTarget();
        initialized_ = false;
        tracking_ = false;
        lostFrames_ = 0;
        lastStamp_ = 0.0;
    }

private:
    bool markLost_() {
        ++ lostFrames_;
        if (lostFrames_ >= params_.maxLostFrames) {
            tracking_ = false;
            initialized_ = false;
            filtered_ = GraspTarget();
        }
        return false;
    }
    bool startTracking_(const GraspTarget& measurement, double measurementAge, bool resetVelocity) {
        filtered_ = measurement;
        filtered_.age = measurementAge;
        filtered_.valid = true;
        if (resetVelocity) {
            filtered_.linearVelocity.setZero();
            filtered_.angularVelocity.setZero();
        }
        initialized_ = true;
        tracking_ = true;
        lostFrames_ = 0;
        lastStamp_ = measurement.stamp;
        return true;
    }
    GraspTarget predictedAt_(double stamp) const {
        GraspTarget result = filtered_;
        const double dt = std::clamp(stamp - filtered_.stamp, 0.0, params_.maxPredictionHorizon);
        result.pose.translation() += filtered_.linearVelocity * dt;
        const Vec3d rotation = filtered_.angularVelocity * dt;
        if (rotation.norm() > 1e-12) {
            const Eigen::Quaterniond delta(Eigen::AngleAxisd(rotation.norm(), rotation.normalized()));
            result.pose.linear() = (delta * Eigen::Quaterniond(filtered_.pose.linear())).normalized().toRotationMatrix();
        }
        result.stamp = stamp;
        return result;
    }
    bool isOutlier_(const GraspTarget& measurement, double dt) const {
        const GraspTarget predicted = predictedAt_(measurement.stamp);
        const double positionJump = (measurement.pose.translation() - predicted.pose.translation()).norm();
        const double allowedPosition = params_.maxPositionJump + 2.0 * filtered_.linearVelocity.norm() * dt;
        if (positionJump > allowedPosition) {
            return true;
        }
        const Vec3d orientationJump = misc::rotationError(measurement.pose.linear(), predicted.pose.linear());
        return orientationJump.norm() > params_.maxOrientationJump;
    }

private:
    TargetTrackerParams params_;
    GraspTarget filtered_;
    bool initialized_{false};
    bool tracking_{false};
    int lostFrames_{0};
    double lastStamp_{0.0};
};

} // arc
