#pragma once

#include <base/iarc.h>
#include <grasp/core/graspdata.h>

namespace arc {

class MpcBackend {
public:
    virtual ~MpcBackend() = default;

    virtual bool initialize() = 0;

    virtual bool solve(
        const UamState& state,
        const MpcReference& reference,
        const Vec3d& basePositionReference,
        UamCommand& command
    ) = 0;

    virtual bool solve(
        const UamState& state,
        const MpcReferenceSequence& sequence,
        const Vec3d& basePositionReference,
        UamCommand& command
    ) = 0;

    virtual const std::array<double, kMpcHorizon + 1>& nodeTimes() const = 0;

    virtual void reset() = 0;

    virtual int lastStatus() const = 0;

    virtual double solveTimeMs() const = 0;

    virtual bool initialized() const = 0;

    virtual MpcBackendKind kind() const = 0;

    virtual void setModelParameters(
        double mass,
        const Vec3d& tauExt,
        const Vec4d& jointBias
    ) {
        (void)mass;
        (void)tauExt;
        (void)jointBias;
    }

    virtual void setMeasuredDt(double dt) {
        (void)dt;
    }

    virtual void setAppliedCommand(const UamCommand& command) = 0;

    virtual bool warmUp(
        const UamState& state,
        const MpcReference& reference,
        const Vec3d& basePositionReference,
        UamCommand& command
    ) {
        (void)state;
        (void)reference;
        (void)basePositionReference;
        (void)command;
        return false;
    }

    virtual bool hasTrajectory() const {
        return false;
    }

    virtual bool needsWarmUp() const {
        return false;
    }
};

} // arc
