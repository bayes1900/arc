#pragma once

#include <base/iarc.h>
#include <manipulation/core/data.h>
#include <manipulation/core/robotmodel.h>
#include <manipulation/config/manipulation.h>
#include <manipulation/mpc/backend.h>
#include <manipulation/mpc/common.h>
#include <manipulation/mpc/modelparams.h>
#include <acados_solver_ocp_uam_mpc_underactuated_ff13ac1d.h>

namespace arc {

namespace uam_mpc_underactuated_generated {

using SolverCapsule = ocp_uam_mpc_underactuated_ff13ac1d_solver_capsule;

constexpr int NX = OCP_UAM_MPC_UNDERACTUATED_FF13AC1D_NX;
constexpr int NU = OCP_UAM_MPC_UNDERACTUATED_FF13AC1D_NU;
constexpr int NP = OCP_UAM_MPC_UNDERACTUATED_FF13AC1D_NP;
constexpr int N = OCP_UAM_MPC_UNDERACTUATED_FF13AC1D_N;
constexpr int NH = OCP_UAM_MPC_UNDERACTUATED_FF13AC1D_NH;
static_assert(N == kMpcHorizon, "acados horizon must match kMpcHorizon");
static_assert(NX == mpc_layout::UNDERACT_NX, "unexpected UnderAct NX");
static_assert(NU == mpc_layout::UNDERACT_NU, "unexpected UnderAct NU");
static_assert(NP == mpc_layout::UNDERACT_NP, "unexpected UnderAct NP");

inline SolverCapsule* createCapsule() {
    return ocp_uam_mpc_underactuated_ff13ac1d_acados_create_capsule();
}

inline int createSolver(SolverCapsule* capsule) {
    return ocp_uam_mpc_underactuated_ff13ac1d_acados_create(capsule);
}

inline int freeSolver(SolverCapsule* capsule) {
    return ocp_uam_mpc_underactuated_ff13ac1d_acados_free(capsule);
}

inline int freeCapsule(SolverCapsule* capsule) {
    return ocp_uam_mpc_underactuated_ff13ac1d_acados_free_capsule(capsule);
}

inline int reset(SolverCapsule* capsule) {
    return ocp_uam_mpc_underactuated_ff13ac1d_acados_reset(capsule, 1, 1, 1, 1);
}

inline int updateParams(SolverCapsule* capsule, int stage, double* params) {
    return ocp_uam_mpc_underactuated_ff13ac1d_acados_update_params(capsule, stage, params, NP);
}

inline int solve(SolverCapsule* capsule) {
    return ocp_uam_mpc_underactuated_ff13ac1d_acados_solve(capsule);
}

} // namespace uam_mpc_underactuated_generated

struct UnderActApi {
    using SolverCapsule = uam_mpc_underactuated_generated::SolverCapsule;
    static constexpr int NX = uam_mpc_underactuated_generated::NX;
    static constexpr int NU = uam_mpc_underactuated_generated::NU;
    static constexpr int NP = uam_mpc_underactuated_generated::NP;
    static constexpr int N = uam_mpc_underactuated_generated::N;
    static constexpr const char* URDF_FINGERPRINT = "e1ddb59f46846eda";
    static SolverCapsule* createCapsule() {
        return uam_mpc_underactuated_generated::createCapsule();
    }
    static int createSolver(SolverCapsule* capsule) {
        return uam_mpc_underactuated_generated::createSolver(capsule);
    }
    static int freeSolver(SolverCapsule* capsule) {
        return uam_mpc_underactuated_generated::freeSolver(capsule);
    }
    static int freeCapsule(SolverCapsule* capsule) {
        return uam_mpc_underactuated_generated::freeCapsule(capsule);
    }
    static int reset(SolverCapsule* capsule) {
        return uam_mpc_underactuated_generated::reset(capsule);
    }
    static int updateParams(SolverCapsule* capsule, int stage, double* params) {
        return uam_mpc_underactuated_generated::updateParams(capsule, stage, params);
    }
    static int solve(SolverCapsule* capsule) {
        return uam_mpc_underactuated_generated::solve(capsule);
    }
};

class UnderAct : public MpcBackendBase<UnderActApi> {
    using Base = MpcBackendBase<UnderActApi>;
    using Clock = std::chrono::steady_clock;
public:
    UnderAct(const ManipulationConfig& config)
        : Base(config, nullptr)
    {
        validateRotors_();
    }
    UnderAct(const ManipulationConfig& config, const RobotModel& robotModel)
        : Base(config, &robotModel)
    {
        validateRotors_();
    }
    using MpcSolver::solve;
    using MpcSolver::warmUp;
    bool solve(const UamState& state, const MpcReferenceSequence& sequence, WrenchCommand& command) override {
        return solveFlow_<UnderAct>(state, sequence, command, true);
    }
    bool warmUp(const UamState& state, const MpcReferenceSequence& sequence, WrenchCommand& command) override {
        prediction_.reset();
        return solveFlow_<UnderAct>(state, sequence, command, false);
    }
    void setAppliedCommand(const WrenchCommand& command) override {
        if (!command.force.allFinite() || !command.torque.allFinite() || !command.joint.allFinite()) {
            return;
        }
        const auto& rotors = robotModel_.rotors();
        const Vec3d bodyForce = hasSolveOrientation_
            ? lastSolveOrientation_.conjugate() * command.force
            : command.force;
        Eigen::Matrix<double, 6, 4> effectiveness = Eigen::Matrix<double, 6, 4>::Zero();
        for (int i = 0; i < 4; ++ i) {
            const RotorParams& rotor = rotors[static_cast<size_t>(i)];
            const Vec3d axis = rotor.axis.norm() > 1e-9 ? rotor.axis.normalized() : Vec3d::UnitZ();
            effectiveness.block<3, 1>(0, i) = axis;
            effectiveness.block<3, 1>(3, i) = (rotor.position - com_).cross(axis) - rotor.km * axis;
        }
        if (!effectiveness.allFinite()) {
            return;
        }
        const Eigen::Matrix<double, 6, 1> target = (Eigen::Matrix<double, 6, 1>()
            << bodyForce.x(), bodyForce.y(), bodyForce.z(),
            command.torque.x(), command.torque.y(), command.torque.z()).finished();
        const Eigen::Matrix4d normal = effectiveness.transpose() * effectiveness;
        if (!normal.allFinite() || std::abs(normal.determinant()) <= 1e-12) {
            return;
        }
        const Eigen::LDLT<Eigen::Matrix4d> decomposition(normal);
        if (decomposition.info() != Eigen::Success) {
            return;
        }
        const Eigen::Vector4d solved = decomposition.solve(effectiveness.transpose() * target);
        if (!solved.allFinite()) {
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
    bool hasTrajectory() const {
        return hasTrajectory_;
    }
    const std::array<double, uam_mpc_underactuated_generated::N>& timeSteps() const {
        return timeSteps_;
    }

private:
    friend class MpcBackendBase<UnderActApi>;
    void validateRotors_() const {
        if (robotModel_.rotors().size() != 4U) {
            throw std::runtime_error("underactuated MPC requires exactly 4 rotors");
        }
    }
    double rotorMaxThrust_(int index) const {
        return robotModel_.rotors()[static_cast<size_t>(index)].maxThrust;
    }
    void setQpWarmStart_(bool enabled) {
        if (capsule_ == nullptr) {
            return;
        }
        int value = enabled ? 1 : 0;
        ocp_nlp_solver_opts_set(capsule_->nlp_config, capsule_->nlp_opts, "qp_warm_start", &value);
    }
    void onInitialize_() override {
        setQpWarmStart_(true);
    }
    void onReset_() override {
        setQpWarmStart_(true);
    }
    void ensureRotorState_() {
        if (hasRotorState_) {
            return;
        }
        const double each = mass_ * gravity_.norm()
            / static_cast<double>(robotModel_.rotors().size());
        rotorActual_.fill(each);
        hasRotorState_ = true;
    }
    int nearestShiftStage_(double elapsed) const {
        int bestStage = 0;
        double bestError = std::abs(elapsed - nodeTimes_[0]);
        for (int stage = 1; stage <= uam_mpc_underactuated_generated::N; ++ stage) {
            const double error = std::abs(elapsed - nodeTimes_[static_cast<size_t>(stage)]);
            if (error < bestError) {
                bestError = error;
                bestStage = stage;
            }
        }
        return bestStage;
    }
    void prepareSolve_(const UamState& state) {
        ensureRotorState_();
        if (!hasLastCommand_) {
            uPrev_.fill(0.0);
            for (int i = 0; i < 4; ++ i) {
                uPrev_[static_cast<size_t>(i)] = rotorActual_[static_cast<size_t>(i)];
                uPrev_[static_cast<size_t>(4 + i)] = state.jointPosition[i];
            }
        }
    }
    void prepareGuess_(
        const UamState&,
        std::array<double, uam_mpc_underactuated_generated::NX>& x0
    ) {
        lastSolveStart_ = Clock::now();
        double elapsed = 0.0;
        int shiftStages = 0;
        bool useTrajectory = false;
        if (config_.mpc.underact.warmStartTrajectory && hasTrajectory_) {
            elapsed = std::chrono::duration<double>(lastSolveStart_ - lastSuccessTime_).count();
            if (elapsed >= 0.0 && elapsed <= config_.mpc.underact.maxWarmStartAge) {
                shiftStages = nearestShiftStage_(elapsed);
                if (shiftStages <= std::min(config_.mpc.underact.maxShiftStages,
                        uam_mpc_underactuated_generated::N - 1)) {
                    useTrajectory = true;
                }
            }
        }
        if (!useTrajectory) {
            hasTrajectory_ = false;
        }
        for (int stage = 1; stage <= uam_mpc_underactuated_generated::N; ++ stage) {
            const int sourceStage = useTrajectory
                ? std::min(stage + shiftStages, uam_mpc_underactuated_generated::N)
                : 0;
            double* stateGuess = useTrajectory
                ? stateTrajectory_[static_cast<size_t>(sourceStage)].data()
                : x0.data();
            writeStateGuess_(stage, stateGuess);
        }
        for (int stage = 0; stage < uam_mpc_underactuated_generated::N; ++ stage) {
            if (useTrajectory) {
                const int sourceStage = std::min(stage + shiftStages,
                    uam_mpc_underactuated_generated::N - 1);
                writeControlGuess_(stage,
                    uTrajectory_[static_cast<size_t>(sourceStage)].data());
            } else {
                writeControlGuess_(stage, uPrev_.data());
            }
        }
    }
    void beforeSolve_() {
        if (qpWarmStartCold_) {
            setQpWarmStart_(false);
        }
    }
    void onSolveFailure_(bool commit) {
        if (commit) {
            ++ consecutiveFailures_;
            if (consecutiveFailures_ >= config_.mpc.underact.maxConsecutiveFailures) {
                hasTrajectory_ = false;
            }
        }
        if (config_.mpc.underact.coldStartQpAfterFailure) {
            qpWarmStartCold_ = true;
        }
    }
    void onSolveSuccess_(bool) {
        consecutiveFailures_ = 0;
        if (qpWarmStartCold_) {
            setQpWarmStart_(true);
            qpWarmStartCold_ = false;
        }
        const bool cacheTrajectory = config_.mpc.underact.warmStartTrajectory;
        if (cacheTrajectory) {
            for (int stage = 0; stage < uam_mpc_underactuated_generated::N; ++ stage) {
                ocp_nlp_out_get(capsule_->nlp_config, capsule_->nlp_dims,
                    capsule_->nlp_out, stage, "u",
                    uTrajectory_[static_cast<size_t>(stage)].data());
            }
        }
        hasTrajectory_ = cacheTrajectory;
        lastSuccessTime_ = lastSolveStart_;
    }
    void commitOutput_(
        const UamState& state,
        double dt,
        std::array<double, uam_mpc_underactuated_generated::NU>& uCommand,
        WrenchCommand& command
    ) {
        const Vec4d armCommand = applyFilteredControl_<4>(uCommand, dt);
        const double actAlpha = actuatorAlpha_(dt);
        std::array<double, 4> commandRotor{};
        for (int i = 0; i < 4; ++ i) {
            commandRotor[i] = std::clamp(uCommand[i], 0.0, rotorMaxThrust_(i));
            rotorActual_[i] += actAlpha * (commandRotor[i] - rotorActual_[i]);
        }
        Vec3d forceBody = Vec3d::Zero();
        Vec3d torqueBody = Vec3d::Zero();
        const auto& rotors = robotModel_.rotors();
        for (int i = 0; i < 4; ++ i) {
            const RotorParams& rotor = rotors[static_cast<size_t>(i)];
            const Vec3d axis = rotor.axis.norm() > 1e-9 ? rotor.axis.normalized() : Vec3d::UnitZ();
            const double thrust = commandRotor[i];
            const Vec3d rotorForce = axis * thrust;
            forceBody += rotorForce;
            torqueBody += (rotor.position - com_).cross(rotorForce) - rotor.km * thrust * axis;
        }
        const Eigen::Quaterniond orientation = MpcCommon::normalizedQuaternion(state.orientation);
        lastSolveOrientation_ = orientation;
        hasSolveOrientation_ = true;
        command.force = orientation * forceBody;
        command.torque = torqueBody;
        command.joint = armCommand;
    }

private:
    std::array<double, uam_mpc_underactuated_generated::NX> makeState_(const UamState& state) {
        auto x = makeCommonState_(state);
        for (int i = 0; i < 4; ++ i) {
            x[mpc_layout::STATE_ACTUATOR + i] = rotorActual_[i];
        }
        return x;
    }
    void resetFields_() override {
        resetCommonFields_();
        hasTrajectory_ = false;
        lastSuccessTime_ = Clock::now();
        lastSolveStart_ = lastSuccessTime_;
        consecutiveFailures_ = 0;
        qpWarmStartCold_ = false;
        lastSolveOrientation_ = Eigen::Quaterniond::Identity();
        hasSolveOrientation_ = false;
        rotorActual_.fill(0.0);
        hasRotorState_ = false;
    }
    void applyConstraintBounds_() override {
        if (capsule_ == nullptr) {
            return;
        }
        const MpcConstraintConfig& constraints = config_.mpc.constraints;
        const Vec4d& jointMin = robotModel_.jointMin();
        const Vec4d& jointMax = robotModel_.jointMax();
        std::array<double, uam_mpc_underactuated_generated::NU> lbu{};
        std::array<double, uam_mpc_underactuated_generated::NU> ubu{};
        for (int i = 0; i < 4; ++ i) {
            lbu[i] = 0.0;
            ubu[i] = rotorMaxThrust_(i);
            lbu[4 + i] = jointMin[i];
            ubu[4 + i] = jointMax[i];
        }
        applyInputBounds_(lbu, ubu);
        std::array<double, uam_mpc_underactuated_generated::NX> lbx{};
        std::array<double, uam_mpc_underactuated_generated::NX> ubx{};
        readStateBounds_(lbx, ubx);
        setCommonStateBounds_(lbx, ubx, jointMin, jointMax);
        for (int i = 0; i < 4; ++ i) {
            lbx[mpc_layout::STATE_ACTUATOR + i] = 0.0;
            ubx[mpc_layout::STATE_ACTUATOR + i] = rotorMaxThrust_(i);
        }
        applyStateBounds_(lbx, ubx);
        std::array<double, uam_mpc_underactuated_generated::NH> lh{};
        std::array<double, uam_mpc_underactuated_generated::NH> uh{};
        for (int i = 0; i < uam_mpc_underactuated_generated::NH; ++ i) {
            lh[i] = -constraints.maxTorque;
            uh[i] = constraints.maxTorque;
        }
        for (int stage = 0; stage < uam_mpc_underactuated_generated::N; ++ stage) {
            ocp_nlp_constraints_model_set(capsule_->nlp_config, capsule_->nlp_dims,
                capsule_->nlp_in, capsule_->nlp_out, stage, "lh", lh.data());
            ocp_nlp_constraints_model_set(capsule_->nlp_config, capsule_->nlp_dims,
                capsule_->nlp_in, capsule_->nlp_out, stage, "uh", uh.data());
        }
    }

    std::array<double, 4> rotorActual_{{0.0, 0.0, 0.0, 0.0}};
    bool hasRotorState_{false};
    std::array<std::array<double, uam_mpc_underactuated_generated::NU>,
        uam_mpc_underactuated_generated::N> uTrajectory_{};
    Clock::time_point lastSuccessTime_;
    Clock::time_point lastSolveStart_;
    bool hasTrajectory_{false};
    bool qpWarmStartCold_{false};
    int consecutiveFailures_{0};
    Eigen::Quaterniond lastSolveOrientation_{Eigen::Quaterniond::Identity()};
    bool hasSolveOrientation_{false};
};

} // arc
