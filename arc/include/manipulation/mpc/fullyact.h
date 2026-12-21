#pragma once

#include <base/iarc.h>
#include <manipulation/core/data.h>
#include <manipulation/core/robotmodel.h>
#include <manipulation/config/manipulation.h>
#include <manipulation/mpc/backend.h>
#include <manipulation/mpc/common.h>
#include <manipulation/mpc/modelparams.h>
#include <acados_solver_ocp_uam_mpc_f9d3dead.h>

namespace arc {

namespace uam_mpc_generated {

using SolverCapsule = ocp_uam_mpc_f9d3dead_solver_capsule;

constexpr int NX = OCP_UAM_MPC_F9D3DEAD_NX;
constexpr int NU = OCP_UAM_MPC_F9D3DEAD_NU;
constexpr int NP = OCP_UAM_MPC_F9D3DEAD_NP;
constexpr int N = OCP_UAM_MPC_F9D3DEAD_N;
static_assert(N == kMpcHorizon, "acados horizon must match kMpcHorizon");
static_assert(NX == mpc_layout::FULLYACT_NX, "unexpected FullyAct NX");
static_assert(NU == mpc_layout::FULLYACT_NU, "unexpected FullyAct NU");
static_assert(NP == mpc_layout::FULLYACT_NP, "unexpected FullyAct NP");

inline SolverCapsule* createCapsule() {
    return ocp_uam_mpc_f9d3dead_acados_create_capsule();
}

inline int createSolver(SolverCapsule* capsule) {
    return ocp_uam_mpc_f9d3dead_acados_create(capsule);
}

inline int freeSolver(SolverCapsule* capsule) {
    return ocp_uam_mpc_f9d3dead_acados_free(capsule);
}

inline int freeCapsule(SolverCapsule* capsule) {
    return ocp_uam_mpc_f9d3dead_acados_free_capsule(capsule);
}

inline int reset(SolverCapsule* capsule) {
    return ocp_uam_mpc_f9d3dead_acados_reset(capsule, 1, 1, 1, 1);
}

inline int updateParams(SolverCapsule* capsule, int stage, double* params) {
    return ocp_uam_mpc_f9d3dead_acados_update_params(capsule, stage, params, NP);
}

inline int solve(SolverCapsule* capsule) {
    return ocp_uam_mpc_f9d3dead_acados_solve(capsule);
}

} // namespace uam_mpc_generated

struct FullyActApi {
    using SolverCapsule = uam_mpc_generated::SolverCapsule;
    static constexpr int NX = uam_mpc_generated::NX;
    static constexpr int NU = uam_mpc_generated::NU;
    static constexpr int NP = uam_mpc_generated::NP;
    static constexpr int N = uam_mpc_generated::N;
    static constexpr const char* URDF_FINGERPRINT = "e1ddb59f46846eda";
    static SolverCapsule* createCapsule() {
        return uam_mpc_generated::createCapsule();
    }
    static int createSolver(SolverCapsule* capsule) {
        return uam_mpc_generated::createSolver(capsule);
    }
    static int freeSolver(SolverCapsule* capsule) {
        return uam_mpc_generated::freeSolver(capsule);
    }
    static int freeCapsule(SolverCapsule* capsule) {
        return uam_mpc_generated::freeCapsule(capsule);
    }
    static int reset(SolverCapsule* capsule) {
        return uam_mpc_generated::reset(capsule);
    }
    static int updateParams(SolverCapsule* capsule, int stage, double* params) {
        return uam_mpc_generated::updateParams(capsule, stage, params);
    }
    static int solve(SolverCapsule* capsule) {
        return uam_mpc_generated::solve(capsule);
    }
};

class FullyAct : public MpcBackendBase<FullyActApi> {
    using Base = MpcBackendBase<FullyActApi>;
public:
    FullyAct(const ManipulationConfig& config)
        : Base(config, nullptr)
        , forceActual_(Vec3d::Zero())
        , torqueActual_(Vec3d::Zero())
        , hasActualState_(false)
    {
        validateRotors_();
    }
    FullyAct(const ManipulationConfig& config, const RobotModel& robotModel)
        : Base(config, &robotModel)
        , forceActual_(Vec3d::Zero())
        , torqueActual_(Vec3d::Zero())
        , hasActualState_(false)
    {
        validateRotors_();
    }
    using MpcSolver::solve;
    using MpcSolver::warmUp;
    bool solve(const UamState& state, const MpcReferenceSequence& sequence, WrenchCommand& command) override {
        return solveFlow_<FullyAct>(state, sequence, command, true);
    }
    bool warmUp(const UamState& state, const MpcReferenceSequence& sequence, WrenchCommand& command) override {
        prediction_.reset();
        return solveFlow_<FullyAct>(state, sequence, command, false);
    }
    void setAppliedCommand(const WrenchCommand& command) override {
        const Vec3d bodyForce = hasSolveOrientation_
            ? lastSolveOrientation_.conjugate() * command.force
            : command.force;
        Vec6d target = Vec6d::Zero();
        target.head<3>() = bodyForce;
        target.tail<3>() = command.torque;
        Vec4d solved = Vec4d::Zero();
        if (!robotModel_.rotorThrusts(target, com_, solved)) {
            return;
        }
        const Vec4d joint = command.joint.cwiseMax(robotModel_.jointMin())
            .cwiseMin(robotModel_.jointMax());
        for (int i = 0; i < 4; ++ i) {
            uPrev_[i] = std::clamp(solved[i], 0.0, rotorMaxThrust_(i));
            uPrev_[4 + i] = joint[i];
        }
        hasLastCommand_ = true;
    }

private:
    friend class MpcBackendBase<FullyActApi>;
    void validateRotors_() const {
        if (robotModel_.rotors().size() != 4U) {
            throw std::runtime_error("fully actuated MPC requires exactly 4 rotors");
        }
    }
    double rotorMaxThrust_(int index) const {
        return robotModel_.rotors()[static_cast<size_t>(index)].maxThrust;
    }
    void ensureActualState_() {
        if (!hasActualState_) {
            forceActual_ = -mass_ * gravity_;
            torqueActual_.setZero();
            hasActualState_ = true;
        }
    }
    void prepareSolve_(const UamState& state) {
        ensureActualState_();
        if (!hasLastCommand_) {
            uPrev_.fill(0.0);
            const double each = mass_ * gravity_.norm() / 4.0;
            for (int i = 0; i < 4; ++ i) {
                uPrev_[i] = std::clamp(each, 0.0, rotorMaxThrust_(i));
                uPrev_[4 + i] = state.jointPosition[i];
            }
        }
    }
    std::array<double, uam_mpc_generated::NX> makeState_(const UamState& state) {
        auto x = makeCommonState_(state);
        for (int i = 0; i < 3; ++ i) {
            x[mpc_layout::STATE_ACTUATOR + i] = forceActual_[i];
            x[mpc_layout::STATE_ACTUATOR + 3 + i] = torqueActual_[i];
        }
        return x;
    }
    void prepareGuess_(
        const UamState&,
        std::array<double, uam_mpc_generated::NX>& x0
    ) {
        if (hasWarmStart_) {
            return;
        }
        for (int stage = 1; stage <= uam_mpc_generated::N; ++ stage) {
            writeStateGuess_(stage, x0.data());
        }
        for (int stage = 0; stage < uam_mpc_generated::N; ++ stage) {
            writeControlGuess_(stage, uPrev_.data());
        }
    }
    void beforeSolve_() {}
    void onSolveFailure_(bool) {}
    void onSolveSuccess_(bool) {
        hasWarmStart_ = true;
    }
    void commitOutput_(
        const UamState& state,
        double dt,
        std::array<double, uam_mpc_generated::NU>& uCommand,
        WrenchCommand& command
    ) {
        const Vec4d armCommand = applyFilteredControl_<4>(uCommand, dt);
        const double actAlpha = actuatorAlpha_(dt);
        Vec4d commandRotor = Vec4d::Zero();
        for (int i = 0; i < 4; ++ i) {
            commandRotor[i] = std::clamp(uCommand[i], 0.0, rotorMaxThrust_(i));
        }
        const Eigen::Quaterniond orientation = MpcCommon::normalizedQuaternion(state.orientation);
        lastSolveOrientation_ = orientation;
        hasSolveOrientation_ = true;
        const Vec6d wrench = robotModel_.rotorWrench(commandRotor, com_);
        const Vec3d forceCommand = orientation * wrench.head<3>();
        const Vec3d torqueCommand = wrench.tail<3>();
        forceActual_ += actAlpha * (forceCommand - forceActual_);
        torqueActual_ += actAlpha * (torqueCommand - torqueActual_);
        command.force = forceCommand;
        command.torque = torqueCommand;
        command.joint = armCommand;
    }
    void resetFields_() override {
        resetCommonFields_();
        hasWarmStart_ = false;
        forceActual_.setZero();
        torqueActual_.setZero();
        hasActualState_ = false;
        lastSolveOrientation_ = Eigen::Quaterniond::Identity();
        hasSolveOrientation_ = false;
    }
    void applyConstraintBounds_() override {
        if (capsule_ == nullptr) {
            return;
        }
        const Vec4d& jointMin = robotModel_.jointMin();
        const Vec4d& jointMax = robotModel_.jointMax();
        std::array<double, uam_mpc_generated::NU> lbu{};
        std::array<double, uam_mpc_generated::NU> ubu{};
        for (int i = 0; i < 4; ++ i) {
            lbu[i] = 0.0;
            ubu[i] = rotorMaxThrust_(i);
            lbu[4 + i] = jointMin[i];
            ubu[4 + i] = jointMax[i];
        }
        applyInputBounds_(lbu, ubu);
        std::array<double, uam_mpc_generated::NX> lbx{};
        std::array<double, uam_mpc_generated::NX> ubx{};
        readStateBounds_(lbx, ubx);
        setCommonStateBounds_(lbx, ubx, jointMin, jointMax);
        applyStateBounds_(lbx, ubx);
    }

    Vec3d forceActual_;
    Vec3d torqueActual_;
    bool hasActualState_;
    bool hasWarmStart_{false};
    Eigen::Quaterniond lastSolveOrientation_{1.0, 0.0, 0.0, 0.0};
    bool hasSolveOrientation_{false};
};

} // arc
