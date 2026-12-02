#pragma once

#include <base/iarc.h>
#include <grasp/core/graspdata.h>
#include <grasp/core/graspgeometry.h>
#include <grasp/mpc/mpcbackend.h>
#include <acados_solver_ocp_uam_mpc_0f50ae4d.h>

namespace arc {

namespace uam_mpc_generated {

using SolverCapsule = ocp_uam_mpc_0f50ae4d_solver_capsule;

constexpr int NX = OCP_UAM_MPC_0F50AE4D_NX;
constexpr int NU = OCP_UAM_MPC_0F50AE4D_NU;
constexpr int NP = OCP_UAM_MPC_0F50AE4D_NP;
constexpr int NY = OCP_UAM_MPC_0F50AE4D_NY;
constexpr int NYE = OCP_UAM_MPC_0F50AE4D_NYN;
constexpr int N = OCP_UAM_MPC_0F50AE4D_N;

inline SolverCapsule* createCapsule() {
    return ocp_uam_mpc_0f50ae4d_acados_create_capsule();
}

inline int createSolver(SolverCapsule* capsule) {
    return ocp_uam_mpc_0f50ae4d_acados_create(capsule);
}

inline int freeSolver(SolverCapsule* capsule) {
    return ocp_uam_mpc_0f50ae4d_acados_free(capsule);
}

inline int freeCapsule(SolverCapsule* capsule) {
    return ocp_uam_mpc_0f50ae4d_acados_free_capsule(capsule);
}

inline int reset(SolverCapsule* capsule) {
    return ocp_uam_mpc_0f50ae4d_acados_reset(capsule, 1, 1, 1, 1);
}

inline int updateParams(SolverCapsule* capsule, int stage, double* params) {
    return ocp_uam_mpc_0f50ae4d_acados_update_params(capsule, stage, params, NP);
}

inline int solve(SolverCapsule* capsule) {
    return ocp_uam_mpc_0f50ae4d_acados_solve(capsule);
}

} // namespace uam_mpc_generated

struct FullyActOptions {
    double outputFilterGain{0.6};
    double armVelocityLimit{0.5236};
    double controlDt{0.02};
    double mass{4.4069};
    double gravity{9.81};
    Vec4d jointMin{Vec4d(-GRASP_PI, -2.0 * GRASP_PI, -2.0 * GRASP_PI, -2.0 * GRASP_PI)};
    Vec4d jointMax{Vec4d(GRASP_PI, 2.0 * GRASP_PI, 2.0 * GRASP_PI, 2.0 * GRASP_PI)};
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
        return true;
    }

    void free() {
        if (capsule_ != nullptr) {
            uam_mpc_generated::freeSolver(capsule_);
            uam_mpc_generated::freeCapsule(capsule_);
            capsule_ = nullptr;
        }
    }

    bool solve(
        const UamState& state,
        const MpcReference& reference,
        const Vec3d& basePositionReference,
        UamCommand& command
    ) override {
        if (capsule_ == nullptr) {
            return false;
        }

        std::array<double, uam_mpc_generated::NX> x0 = makeState_(state);
        std::array<double, uam_mpc_generated::NP> params = makeParams_(reference, basePositionReference);
        std::array<double, uam_mpc_generated::NY> yref = makeStageReference_(reference);
        std::array<double, uam_mpc_generated::NYE> yrefTerminal = makeTerminalReference_(reference);

        ocp_nlp_constraints_model_set(
            capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in, capsule_->nlp_out,
            0, "lbx", x0.data());
        ocp_nlp_constraints_model_set(
            capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in, capsule_->nlp_out,
            0, "ubx", x0.data());
        ocp_nlp_out_set(
            capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out, capsule_->nlp_in,
            0, "x", x0.data());
        for (int stage = 0; stage < uam_mpc_generated::N; ++ stage) {
            uam_mpc_generated::updateParams(capsule_, stage, params.data());
            ocp_nlp_cost_model_set(
                capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in,
                stage, "yref", yref.data());
        }
        uam_mpc_generated::updateParams(capsule_, uam_mpc_generated::N, params.data());
        ocp_nlp_cost_model_set(
            capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in,
            uam_mpc_generated::N, "yref", yrefTerminal.data());

        const auto start = std::chrono::steady_clock::now();
        lastStatus_ = uam_mpc_generated::solve(capsule_);
        const auto end = std::chrono::steady_clock::now();
        solveTimeMs_ = std::chrono::duration<double, std::milli>(end - start).count();

        if (lastStatus_ != 0) {
            return false;
        }

        std::array<double, uam_mpc_generated::NU> uOpt;
        ocp_nlp_out_get(
            capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out,
            0, "u", uOpt.data());

        VecXd uCommand(10);
        for (int i = 0; i < 10; ++ i) {
            uCommand[i] = uOpt[i];
        }
        if (hasLastCommand_) {
            for (int i = 0; i < 10; ++ i) {
                uCommand[i] = options_.outputFilterGain * uCommand[i]
                    + (1.0 - options_.outputFilterGain) * uPrev_[i];
            }
        }

        Vec4d armCommand = uCommand.segment<4>(6);
        armCommand = armCommand.cwiseMax(options_.jointMin).cwiseMin(options_.jointMax);
        armCommand = state.jointPosition + (armCommand - state.jointPosition).cwiseMax(
            Vec4d::Constant(-options_.armVelocityLimit * options_.controlDt)).cwiseMin(
            Vec4d::Constant(options_.armVelocityLimit * options_.controlDt));

        uPrev_ = VecXd(10);
        uPrev_.head<6>() = uCommand.head<6>();
        uPrev_.tail<4>() = armCommand;
        hasLastCommand_ = true;

        command.force = uCommand.head<3>();
        command.torque = uCommand.segment<3>(3);
        command.joint = armCommand;
        command.gripper = reference.gripper;
        command.mode = 0;
        return true;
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

private:
    std::array<double, uam_mpc_generated::NX> makeState_(const UamState& state) const {
        std::array<double, uam_mpc_generated::NX> x;
        const Vec3d rpy = rpyFromQuaternion(state.orientation);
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

    std::array<double, uam_mpc_generated::NP> makeParams_(
        const MpcReference& reference,
        const Vec3d& basePositionReference
    ) const {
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
        params[21] = basePositionReference[0];
        params[22] = basePositionReference[1];
        params[23] = basePositionReference[2];
        return params;
    }

    std::array<double, uam_mpc_generated::NY> makeStageReference_(
        const MpcReference& reference
    ) const {
        std::array<double, uam_mpc_generated::NY> yref{};
        yref[11] = reference.baseYaw;
        for (int i = 0; i < 4; ++ i) {
            yref[15 + i] = reference.joint[i];
            yref[28 + i] = reference.joint[i];
        }
        yref[24] = options_.mass * options_.gravity;
        return yref;
    }

    std::array<double, uam_mpc_generated::NYE> makeTerminalReference_(
        const MpcReference& reference
    ) const {
        std::array<double, uam_mpc_generated::NYE> yref{};
        yref[11] = reference.baseYaw;
        for (int i = 0; i < 4; ++ i) {
            yref[15 + i] = reference.joint[i];
        }
        return yref;
    }

    FullyActOptions options_;
    uam_mpc_generated::SolverCapsule* capsule_{nullptr};
    VecXd uPrev_{VecXd::Zero(10)};
    bool hasLastCommand_{false};
    int lastStatus_{0};
    double solveTimeMs_{0.0};
};

} // arc
