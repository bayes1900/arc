#pragma once

#include <base/iarc.h>
#include <manipulation/core/data.h>
#include <base/misc.h>
#include <manipulation/mpc/backend.h>
#include <acados_solver_ocp_uam_mpc_bab00cf5.h>

namespace arc {

namespace uam_mpc_generated {

using SolverCapsule = ocp_uam_mpc_bab00cf5_solver_capsule;

constexpr int NX = OCP_UAM_MPC_BAB00CF5_NX;
constexpr int NU = OCP_UAM_MPC_BAB00CF5_NU;
constexpr int NP = OCP_UAM_MPC_BAB00CF5_NP;
constexpr int NY = OCP_UAM_MPC_BAB00CF5_NY;
constexpr int NYE = OCP_UAM_MPC_BAB00CF5_NYN;
constexpr int N = OCP_UAM_MPC_BAB00CF5_N;
static_assert(N == kMpcHorizon, "acados horizon must match kMpcHorizon");

inline SolverCapsule* createCapsule() {
    return ocp_uam_mpc_bab00cf5_acados_create_capsule();
}

inline int createSolver(SolverCapsule* capsule) {
    return ocp_uam_mpc_bab00cf5_acados_create(capsule);
}

inline int freeSolver(SolverCapsule* capsule) {
    return ocp_uam_mpc_bab00cf5_acados_free(capsule);
}

inline int freeCapsule(SolverCapsule* capsule) {
    return ocp_uam_mpc_bab00cf5_acados_free_capsule(capsule);
}

inline int reset(SolverCapsule* capsule) {
    return ocp_uam_mpc_bab00cf5_acados_reset(capsule, 1, 1, 1, 1);
}

inline int updateParams(SolverCapsule* capsule, int stage, double* params) {
    return ocp_uam_mpc_bab00cf5_acados_update_params(capsule, stage, params, NP);
}

inline int solve(SolverCapsule* capsule) {
    return ocp_uam_mpc_bab00cf5_acados_solve(capsule);
}

} // namespace uam_mpc_generated

struct FullyActOptions {
    double outputFilterGain{0.6};
    double mass{4.4069};
    double gravity{9.81};
    Vec3d inertia{0.10, 0.11, 0.18};
    Vec3d com{0.0, 0.0, 0.0};
    Vec3d fExtW{Vec3d::Zero()};
    Vec3d tauExt{Vec3d::Zero()};
    Vec3d armTorque{Vec3d::Zero()};
    Vec4d jointMin{Vec4d(-__pi__, -2.0 * __pi__, -2.0 * __pi__, -2.0 * __pi__)};
    Vec4d jointMax{Vec4d(__pi__, 2.0 * __pi__, 2.0 * __pi__, 2.0 * __pi__)};
};

class FullyAct : public MpcBackend {
public:
    explicit FullyAct(const FullyActOptions& options = FullyActOptions())
        : options_(options)
    {}

    ~FullyAct() {
        free();
    }
    FullyAct(const FullyAct&) = delete;
    FullyAct& operator=(const FullyAct&) = delete;

    bool initialize() override {
        if (capsule_ != nullptr) {
            return true;
        }
        capsule_ = uam_mpc_generated::createCapsule();
        if (capsule_ == nullptr) {
            return false;
        }
        if (uam_mpc_generated::createSolver(capsule_) != 0) {
            uam_mpc_generated::freeCapsule(capsule_);
            capsule_ = nullptr;
            return false;
        }
        uPrev_ = VecXd::Zero(10);
        uPrev_[2] = options_.mass * options_.gravity;
        hasLastCommand_ = false;
        lastStatus_ = 0;
        solveTimeMs_ = 0.0;
        initializeTiming_();
        return true;
    }
    void free() {
        if (capsule_ != nullptr) {
            uam_mpc_generated::freeSolver(capsule_);
            uam_mpc_generated::freeCapsule(capsule_);
            capsule_ = nullptr;
        }
    }
    void setVehicleParameters(double mass, const Vec3d& com) override {
        options_.mass = mass;
        options_.com = com;
    }
    void setDisturbanceEstimate(const WrenchEstimate& estimate) override {
        if (estimate.valid) {
            options_.fExtW = estimate.forceWorld;
            options_.tauExt = estimate.torqueBody;
        } else {
            options_.fExtW.setZero();
            options_.tauExt.setZero();
        }
    }
    void setArmReactionTorque(const Vec3d& torque) override {
        options_.armTorque = torque;
    }
    bool solve(const UamState& state, const MpcReference& reference, UamCommand& command) override {
        MpcReferenceSequence sequence;
        sequence.fill(reference);
        return solve(state, sequence, command);
    }
    bool solve(const UamState& state, const MpcReferenceSequence& sequence, UamCommand& command) override {
        if (capsule_ == nullptr) {
            return false;
        }

        std::array<double, uam_mpc_generated::NX> x0 = makeState_(state);

        ocp_nlp_constraints_model_set(capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in, capsule_->nlp_out, 0, "lbx", x0.data());
        ocp_nlp_constraints_model_set(capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in, capsule_->nlp_out, 0, "ubx", x0.data());
        ocp_nlp_out_set(capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out, capsule_->nlp_in, 0, "x", x0.data());
        for (int stage = 0; stage < uam_mpc_generated::N; ++ stage) {
            const MpcReference& stageReference = sequence[stage];
            auto params = makeParams_(stageReference);
            auto yref = makeStageReference_(stageReference);
            uam_mpc_generated::updateParams(capsule_, stage, params.data());
            ocp_nlp_cost_model_set(capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in, stage, "yref", yref.data());
        }
        const MpcReference& terminalReference = sequence[uam_mpc_generated::N];
        auto terminalParams = makeParams_(terminalReference);
        auto yrefTerminal = makeTerminalReference_(terminalReference);
        uam_mpc_generated::updateParams(capsule_, uam_mpc_generated::N, terminalParams.data());
        ocp_nlp_cost_model_set(capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in, uam_mpc_generated::N, "yref", yrefTerminal.data());

        const auto start = std::chrono::steady_clock::now();
        lastStatus_ = uam_mpc_generated::solve(capsule_);
        const auto end = std::chrono::steady_clock::now();
        solveTimeMs_ = std::chrono::duration<double, std::milli>(end - start).count();

        if (lastStatus_ != 0) {
            return false;
        }

        std::array<double, uam_mpc_generated::NU> uOpt;
        ocp_nlp_out_get(capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out, 0, "u", uOpt.data());

        VecXd uCommand(10);
        for (int i = 0; i < 10; ++ i) {
            uCommand[i] = uOpt[i];
        }
        if (hasLastCommand_) {
            for (int i = 0; i < 10; ++ i) {
                uCommand[i] = options_.outputFilterGain * uCommand[i] + (1.0 - options_.outputFilterGain) * uPrev_[i];
            }
        }

        Vec4d armCommand = uCommand.segment<4>(6);
        armCommand = armCommand.cwiseMax(options_.jointMin).cwiseMin(options_.jointMax);

        uPrev_ = VecXd(10);
        uPrev_.head<6>() = uCommand.head<6>();
        uPrev_.tail<4>() = armCommand;
        hasLastCommand_ = true;

        command.force = uCommand.head<3>();
        command.torque = uCommand.segment<3>(3);
        command.joint = armCommand;
        command.mode = 0;
        return true;
    }
    void setAppliedCommand(const UamCommand& command, double stamp = 0.0) override {
        (void)stamp;
        uPrev_ = VecXd(10);
        uPrev_.head<3>() = command.force;
        uPrev_.segment<3>(3) = command.torque;
        uPrev_.tail<4>() = command.joint;
        hasLastCommand_ = true;
    }
    void reset() override {
        if (capsule_ != nullptr) {
            uam_mpc_generated::reset(capsule_);
        }
        uPrev_ = VecXd::Zero(10);
        uPrev_[2] = options_.mass * options_.gravity;
        hasLastCommand_ = false;
        lastStatus_ = 0;
        solveTimeMs_ = 0.0;
        options_.armTorque.setZero();
        options_.fExtW.setZero();
        options_.tauExt.setZero();
    }
    int lastStatus() const override {
        return lastStatus_;
    }
    double solveTimeMs() const override {
        return solveTimeMs_;
    }
    bool initialized() const override {
        return capsule_ != nullptr;
    }
    MpcBackendKind kind() const override {
        return MpcBackendKind::FullyAct;
    }

    const std::array<double, kMpcHorizon + 1>& nodeTimes() const override {
        return nodeTimes_;
    }

private:
    void initializeTiming_() {
        for (int stage = 0; stage < uam_mpc_generated::N; ++ stage) {
            double ts = 0.0;
            ocp_nlp_in_get(capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in, stage, "Ts", &ts);
            if (!(ts > 0.0)) {
                ts = 0.64 / uam_mpc_generated::N;
            }
            nodeTimes_[stage + 1] = nodeTimes_[stage] + ts;
        }
    }
    std::array<double, uam_mpc_generated::NX> makeState_(const UamState& state) const {
        std::array<double, uam_mpc_generated::NX> x;
        const Vec3d rpy = misc::rpyFromQuaternion(state.orientation);
        for (int i = 0; i < 3; ++ i) {
            x[i] = state.position[i];
            x[3 + i] = state.velocity[i];
            x[6 + i] = rpy[i];
            x[9 + i] = state.angularVelocity[i];
            x[12 + i] = state.jointPosition[i];
        }
        x[15] = state.jointPosition[3];
        return x;
    }
    std::array<double, uam_mpc_generated::NP> makeParams_(const MpcReference& reference) const {
        std::array<double, uam_mpc_generated::NP> params;
        const Eigen::Quaterniond orientation = reference.eeOrientation.normalized();
        params[0] = reference.eePosition[0];
        params[1] = reference.eePosition[1];
        params[2] = reference.eePosition[2];
        params[3] = orientation.w();
        params[4] = orientation.x();
        params[5] = orientation.y();
        params[6] = orientation.z();
        for (int i = 0; i < 4; ++ i) {
            params[7 + i] = reference.joint[i];
            params[11 + i] = uPrev_[i];
        }
        params[15] = uPrev_[4];
        params[16] = uPrev_[5];
        params[17] = uPrev_[6];
        params[18] = uPrev_[7];
        params[19] = uPrev_[8];
        params[20] = uPrev_[9];
        params[21] = reference.basePosition[0];
        params[22] = reference.basePosition[1];
        params[23] = reference.basePosition[2];
        params[24] = options_.mass;
        for (int i = 0; i < 3; ++ i) {
            params[25 + i] = options_.inertia[i];
            params[28 + i] = options_.com[i];
            params[31 + i] = options_.fExtW[i];
            params[34 + i] = options_.tauExt[i] + options_.armTorque[i];
        }
        return params;
    }
    std::array<double, uam_mpc_generated::NY> makeStageReference_(const MpcReference& reference) const {
        std::array<double, uam_mpc_generated::NY> yref{};
        for (int i = 0; i < 3; ++ i) {
            yref[6 + i] = reference.baseVelocity[i];
        }
        yref[11] = reference.baseYaw;
        for (int i = 0; i < 4; ++ i) {
            yref[15 + i] = reference.joint[i];
            yref[28 + i] = reference.joint[i];
        }
        yref[24] = options_.mass * options_.gravity;
        return yref;
    }
    std::array<double, uam_mpc_generated::NYE> makeTerminalReference_(const MpcReference& reference) const {
        std::array<double, uam_mpc_generated::NYE> yref{};
        for (int i = 0; i < 3; ++ i) {
            yref[6 + i] = reference.baseVelocity[i];
        }
        yref[11] = reference.baseYaw;
        for (int i = 0; i < 4; ++ i) {
            yref[15 + i] = reference.joint[i];
        }
        return yref;
    }

    FullyActOptions options_;
    uam_mpc_generated::SolverCapsule* capsule_{nullptr};
    VecXd uPrev_{VecXd::Zero(10)};
    std::array<double, kMpcHorizon + 1> nodeTimes_{};
    bool hasLastCommand_{false};
    int lastStatus_{0};
    double solveTimeMs_{0.0};
};

} // arc
