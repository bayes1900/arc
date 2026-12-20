#pragma once

#include <base/iarc.h>
#include <manipulation/core/data.h>

namespace arc {

class MpcBackend {
public:
    virtual ~MpcBackend() = default;
    virtual bool initialize() = 0;
    virtual const std::array<double, kMpcHorizon + 1>& nodeTimes() const = 0;
    virtual void reset() = 0;
    virtual int lastStatus() const = 0;
    virtual double solveTimeMs() const = 0;
    virtual bool initialized() const = 0;
    virtual void setModelParameters(double mass, const Vec3d& com, const Mat3d& inertia) = 0;
    virtual void setComVelocityBody(const Vec3d& velocityBody) = 0;
    virtual void setComJacobian(const Eigen::Matrix<double, 3, 4>& jacobian) = 0;
    virtual void setMeasuredDt(double dt) = 0;
    virtual void setDisturbanceEstimate(const WrenchEstimate& estimate) = 0;
    virtual void setModelErrorWrench(const Vec3d& forceWorld, const Vec3d& torqueBody) = 0;
    virtual void setArmReactionTorque(const Vec3d& torque) = 0;
    virtual bool samplePredictedComPose(double elapsed, Vec3d& position, Eigen::Quaterniond& orientation) const = 0;
};

class MpcSolver : public MpcBackend {
public:
    virtual bool solve(const UamState& state, const MpcReferenceSequence& sequence, WrenchCommand& command) = 0;
    virtual bool solve(const UamState& state, const MpcReference& reference, WrenchCommand& command) {
        MpcReferenceSequence sequence;
        sequence.fill(reference);
        return solve(state, sequence, command);
    }
    virtual void setAppliedCommand(const WrenchCommand& command) = 0;

    virtual bool warmUp(const UamState& state, const MpcReferenceSequence& sequence, WrenchCommand& command) {
        return false;
    }
    virtual bool warmUp(const UamState& state, const MpcReference& reference, WrenchCommand& command) {
        MpcReferenceSequence sequence;
        sequence.fill(reference);
        return warmUp(state, sequence, command);
    }
};

} // arc
