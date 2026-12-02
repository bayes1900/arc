#pragma once

#include <base/iarc.h>
#include <grasp/core/graspdata.h>
#include <grasp/core/graspgeometry.h>
#include <grasp/mpc/mpcbackend.h>
#include <acados_solver_ocp_uam_mpc_underactuated_23271346.h>

namespace arc {

namespace uam_mpc_underactuated_generated {

using SolverCapsule = ocp_uam_mpc_underactuated_23271346_solver_capsule;

constexpr int NX = OCP_UAM_MPC_UNDERACTUATED_23271346_NX;
constexpr int NU = OCP_UAM_MPC_UNDERACTUATED_23271346_NU;
constexpr int NP = OCP_UAM_MPC_UNDERACTUATED_23271346_NP;
constexpr int NY = OCP_UAM_MPC_UNDERACTUATED_23271346_NY;
constexpr int NYE = OCP_UAM_MPC_UNDERACTUATED_23271346_NYN;
constexpr int N = OCP_UAM_MPC_UNDERACTUATED_23271346_N;

inline SolverCapsule* createCapsule() {
    return ocp_uam_mpc_underactuated_23271346_acados_create_capsule();
}

inline int createSolver(SolverCapsule* capsule) {
    return ocp_uam_mpc_underactuated_23271346_acados_create(capsule);
}

inline int freeSolver(SolverCapsule* capsule) {
    return ocp_uam_mpc_underactuated_23271346_acados_free(capsule);
}

inline int freeCapsule(SolverCapsule* capsule) {
    return ocp_uam_mpc_underactuated_23271346_acados_free_capsule(capsule);
}

inline int reset(SolverCapsule* capsule) {
    return ocp_uam_mpc_underactuated_23271346_acados_reset(capsule, 1, 1, 1, 1);
}

inline int updateParams(SolverCapsule* capsule, int stage, double* params) {
    return ocp_uam_mpc_underactuated_23271346_acados_update_params(capsule, stage, params, NP);
}

inline int solve(SolverCapsule* capsule) {
    return ocp_uam_mpc_underactuated_23271346_acados_solve(capsule);
}

} // namespace uam_mpc_underactuated_generated

struct UnderactOptions {
    double outputFilterGain{0.6};
    double armVelocityLimit{0.5236};
    double controlDt{0.01};
    double mass{4.4069};
    double gravity{9.81};
    double maxThrust{92.0};
    double maxTorque{10.0};
    Vec3d tauExt{Vec3d::Zero()};
    Vec4d jointBias{Vec4d::Zero()};
    Vec4d jointMin{Vec4d(-0.5 * GRASP_PI, -2.6, -2.6, -2.6)};
    Vec4d jointMax{Vec4d(0.5 * GRASP_PI, 2.6, 2.6, 2.6)};
    double maxWarmStartAge{0.1};
    int maxShiftStages{uam_mpc_underactuated_generated::N / 2};
    int maxConsecutiveFailures{2};
    bool coldStartQpAfterFailure{true};
};

class Underact : public MpcBackend {
public:
    explicit Underact(
        const UnderactOptions& options = UnderactOptions())
        : options_(options)
    {}

    ~Underact() override {
        free();
    }

    Underact(const Underact&) = delete;
    Underact& operator=(const Underact&) = delete;

    bool initialize() override {
        if (capsule_ != nullptr) {
            return true;
        }
        capsule_ = uam_mpc_underactuated_generated::createCapsule();
        if (capsule_ == nullptr) {
            return false;
        }
        if (uam_mpc_underactuated_generated::createSolver(capsule_) != 0) {
            uam_mpc_underactuated_generated::freeCapsule(capsule_);
            capsule_ = nullptr;
            return false;
        }
        uPrev_ = VecXd::Zero(8);
        uPrev_[0] = options_.mass * options_.gravity;
        hasLastCommand_ = false;
        hasTrajectory_ = false;
        hasSuccessTime_ = false;
        consecutiveFailures_ = 0;
        needsWarmUp_ = true;
        qpWarmStartCold_ = false;
        warmUpCount_ = 0;
        hasLoggedFirstCommit_ = false;
        measuredDt_ = 0.0;
        lastStatus_ = 0;
        solveTimeMs_ = 0.0;
        initializeTiming_();
        setQpWarmStart_(true);
        return true;
    }

    void free() {
        if (capsule_ != nullptr) {
            uam_mpc_underactuated_generated::freeSolver(capsule_);
            uam_mpc_underactuated_generated::freeCapsule(capsule_);
            capsule_ = nullptr;
        }
    }

    void setModelParameters(
        double mass,
        const Vec3d& tauExt,
        const Vec4d& jointBias
    ) {
        options_.mass = mass;
        options_.tauExt = tauExt;
        options_.jointBias = jointBias;
    }

    void setMeasuredDt(double dt) override {
        measuredDt_ = std::max(0.0, dt);
    }

    bool solve(
        const UamState& state,
        const MpcReference& reference,
        const Vec3d& basePositionReference,
        UamCommand& command
    ) override {
        return solveInternal_(state, reference, basePositionReference, command, true);
    }

    bool warmUp(
        const UamState& state,
        const MpcReference& reference,
        const Vec3d& basePositionReference,
        UamCommand& command
    ) override {
        return solveInternal_(state, reference, basePositionReference, command, false);
    }

private:
    bool solveInternal_(
        const UamState& state,
        const MpcReference& reference,
        const Vec3d& basePositionReference,
        UamCommand& command,
        bool commit
    ) {
        if (capsule_ == nullptr) {
            return false;
        }

        if (!hasLastCommand_) {
            uPrev_.tail<4>() = state.jointPosition;
        }
        const double controlDt = measuredDt_ > 0.0 ? measuredDt_ : options_.controlDt;

        std::array<double, uam_mpc_underactuated_generated::NX> x0 = makeState_(state);
        std::array<double, uam_mpc_underactuated_generated::NP> params =
            makeParams_(reference, basePositionReference);
        std::array<double, uam_mpc_underactuated_generated::NY> yref =
            makeStageReference_(reference);
        std::array<double, uam_mpc_underactuated_generated::NYE> yrefTerminal =
            makeTerminalReference_(reference);

        const auto solveStart = std::chrono::steady_clock::now();
        double elapsed = 0.0;
        int shiftStages = 0;
        bool useTrajectory = false;
        if (hasTrajectory_ && hasSuccessTime_) {
            elapsed = std::chrono::duration<double>(solveStart - lastSuccessTime_).count();
            if (elapsed >= 0.0 && elapsed <= options_.maxWarmStartAge) {
                shiftStages = nearestShiftStage_(elapsed);
                if (shiftStages <= std::min(options_.maxShiftStages, uam_mpc_underactuated_generated::N - 1)) {
                    useTrajectory = true;
                }
            }
        }
        if (!useTrajectory) {
            hasTrajectory_ = false;
            needsWarmUp_ = true;
        }

        ocp_nlp_constraints_model_set(
            capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in, capsule_->nlp_out,
            0, "lbx", x0.data());
        ocp_nlp_constraints_model_set(
            capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in, capsule_->nlp_out,
            0, "ubx", x0.data());
        const bool usedTrajectoryGuess = useTrajectory;
        ocp_nlp_out_set(
            capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out, capsule_->nlp_in,
            0, "x", x0.data());
        for (int stage = 1; stage <= uam_mpc_underactuated_generated::N; ++ stage) {
            const int sourceStage = usedTrajectoryGuess
                ? std::min(stage + shiftStages, uam_mpc_underactuated_generated::N) : 0;
            double* stateGuess = usedTrajectoryGuess
                ? xTrajectory_[sourceStage].data() : x0.data();
            ocp_nlp_out_set(
                capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out, capsule_->nlp_in,
                stage, "x", stateGuess);
        }
        for (int stage = 0; stage < uam_mpc_underactuated_generated::N; ++ stage) {
            double* controlGuess = uPrev_.data();
            if (usedTrajectoryGuess) {
                const int sourceStage = std::min(
                    stage + shiftStages, uam_mpc_underactuated_generated::N - 1);
                controlGuess = uTrajectory_[sourceStage].data();
            }
            ocp_nlp_out_set(
                capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out, capsule_->nlp_in,
                stage, "u", controlGuess);
        }

        for (int stage = 0; stage < uam_mpc_underactuated_generated::N; ++ stage) {
            ocp_nlp_cost_model_set(
                capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in,
                stage, "yref", yref.data());
            uam_mpc_underactuated_generated::updateParams(capsule_, stage, params.data());
        }
        ocp_nlp_cost_model_set(
            capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in,
            uam_mpc_underactuated_generated::N, "yref", yrefTerminal.data());
        uam_mpc_underactuated_generated::updateParams(
            capsule_, uam_mpc_underactuated_generated::N, params.data());

        if (qpWarmStartCold_) {
            setQpWarmStart_(false);
        }
        const auto start = std::chrono::steady_clock::now();
        const int solveStatus = uam_mpc_underactuated_generated::solve(capsule_);
        const auto end = std::chrono::steady_clock::now();
        const double solveMs =
            std::chrono::duration<double, std::milli>(end - start).count();
        if (commit || solveStatus == 0) {
            lastStatus_ = solveStatus;
            solveTimeMs_ = commit ? solveMs : 0.0;
        }

        if (solveStatus != 0) {
            if (commit) {
                ++ consecutiveFailures_;
                if (consecutiveFailures_ >= options_.maxConsecutiveFailures) {
                    hasTrajectory_ = false;
                    needsWarmUp_ = true;
                }
            } else {
                std::fprintf(stderr,
                    "WARMFAIL status=%d age=%.3f shift=%d\n",
                    solveStatus, elapsed, shiftStages);
            }
            if (options_.coldStartQpAfterFailure) {
                qpWarmStartCold_ = true;
            }
            return false;
        }
        consecutiveFailures_ = 0;
        needsWarmUp_ = false;
        if (qpWarmStartCold_) {
            setQpWarmStart_(true);
            qpWarmStartCold_ = false;
        }
        if (!commit) {
            ++ warmUpCount_;
            if (warmUpCount_ % 100 == 0) {
                std::fprintf(stderr,
                    "WARMDBG count=%d shift=%d stages=%d age=%.3f fail=%d\n",
                    warmUpCount_, usedTrajectoryGuess ? 1 : 0, shiftStages,
                    elapsed, consecutiveFailures_);
            }
        } else if (!hasLoggedFirstCommit_) {
            hasLoggedFirstCommit_ = true;
            std::fprintf(stderr,
                "MPCFIRST warm=0 shift=%d stages=%d age=%.3f fail=%d\n",
                usedTrajectoryGuess ? 1 : 0, shiftStages, elapsed,
                consecutiveFailures_);
        }
        for (int stage = 0; stage <= uam_mpc_underactuated_generated::N; ++ stage) {
            ocp_nlp_out_get(
                capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out,
                stage, "x", xTrajectory_[stage].data());
        }
        for (int stage = 0; stage < uam_mpc_underactuated_generated::N; ++ stage) {
            ocp_nlp_out_get(
                capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out,
                stage, "u", uTrajectory_[stage].data());
        }
        hasTrajectory_ = true;
        hasSuccessTime_ = true;
        lastSuccessTime_ = solveStart;
        std::array<double, uam_mpc_underactuated_generated::NU> uOpt;
        ocp_nlp_out_get(
            capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out,
            0, "u", uOpt.data());
        std::array<double, uam_mpc_underactuated_generated::NX> xNext;
        ocp_nlp_out_get(
            capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out,
            1, "x", xNext.data());
        if (++ debugCount_ % 100 == 0) {
            std::fprintf(stderr,
                "MPCDBG warm=%d shift=%d stages=%d age=%.3f fail=%d "
                "x0=(%.3f,%.3f,%.3f) x1=(%.3f,%.3f,%.3f) ref=(%.3f,%.3f,%.3f) "
                "eeRef=(%.3f,%.3f,%.3f) uJ=(%.3f,%.3f,%.3f,%.3f) "
                "x1J=(%.3f,%.3f,%.3f,%.3f) q=(%.3f,%.3f,%.3f,%.3f)\n",
                commit ? 0 : 1, usedTrajectoryGuess ? 1 : 0, shiftStages,
                elapsed, consecutiveFailures_,
                state.position.x(), state.position.y(), state.position.z(),
                xNext[0], xNext[1], xNext[2],
                basePositionReference.x(), basePositionReference.y(), basePositionReference.z(),
                reference.eePosition.x(), reference.eePosition.y(), reference.eePosition.z(),
                uOpt[4], uOpt[5], uOpt[6], uOpt[7],
                xNext[13], xNext[14], xNext[15], xNext[16],
                state.jointPosition[0], state.jointPosition[1],
                state.jointPosition[2], state.jointPosition[3]);
        }
        Eigen::Quaterniond predicted(
            xNext[6], xNext[7], xNext[8], xNext[9]);
        if (predicted.squaredNorm() > 1e-6) {
            predicted.normalize();
        } else {
            predicted = state.orientation.normalized();
        }

        VecXd uCommand(8);
        for (int i = 0; i < 8; ++ i) {
            uCommand[i] = uOpt[i];
        }
        if (hasLastCommand_) {
            const double alpha = filterAlpha_(controlDt);
            for (int i = 0; i < 8; ++ i) {
                uCommand[i] = alpha * uCommand[i] + (1.0 - alpha) * uPrev_[i];
            }
        }

        Vec4d armCommand = uCommand.segment<4>(4);
        armCommand = armCommand.cwiseMax(options_.jointMin).cwiseMin(options_.jointMax);

        if (commit) {
            uPrev_ = VecXd(8);
            uPrev_.head<4>() = uCommand.head<4>();
            uPrev_.tail<4>() = armCommand;
            hasLastCommand_ = true;
        }
        command.thrust = uCommand[0];
        command.torque = uCommand.segment<3>(1);
        command.joint = armCommand;
        command.gripper = reference.gripper;
        command.mode = 0;
        command.orientation = predicted;
        command.force = command.orientation.toRotationMatrix().col(2) * command.thrust;
        command.backend = MpcBackendKind::Underact;
        return true;
    }

public:
    void reset() override {
        if (capsule_ != nullptr) {
            uam_mpc_underactuated_generated::reset(capsule_);
        }
        uPrev_ = VecXd::Zero(8);
        uPrev_[0] = options_.mass * options_.gravity;
        hasLastCommand_ = false;
        hasTrajectory_ = false;
        hasSuccessTime_ = false;
        consecutiveFailures_ = 0;
        needsWarmUp_ = true;
        qpWarmStartCold_ = false;
        warmUpCount_ = 0;
        hasLoggedFirstCommit_ = false;
        measuredDt_ = 0.0;
        lastStatus_ = 0;
        solveTimeMs_ = 0.0;
        setQpWarmStart_(true);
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
        return MpcBackendKind::Underact;
    }

    bool hasTrajectory() const override {
        return hasTrajectory_;
    }

    bool needsWarmUp() const override {
        return needsWarmUp_;
    }

    const std::array<double, uam_mpc_underactuated_generated::N>& timeSteps() const {
        return timeSteps_;
    }

private:
    void initializeTiming_() {
        for (int stage = 0; stage < uam_mpc_underactuated_generated::N; ++ stage) {
            double ts = 0.0;
            ocp_nlp_in_get(
                capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in,
                stage, "Ts", &ts);
            if (!(ts > 0.0)) {
                ts = stage == 0 ? options_.controlDt
                    : (0.64 - options_.controlDt) / (uam_mpc_underactuated_generated::N - 1);
            }
            timeSteps_[stage] = ts;
        }
        nodeTimes_[0] = 0.0;
        for (int stage = 0; stage < uam_mpc_underactuated_generated::N; ++ stage) {
            nodeTimes_[stage + 1] = nodeTimes_[stage] + timeSteps_[stage];
        }
    }

    int nearestShiftStage_(double elapsed) const {
        int bestStage = 0;
        double bestError = std::abs(elapsed - nodeTimes_[0]);
        for (int stage = 1; stage <= uam_mpc_underactuated_generated::N; ++ stage) {
            const double error = std::abs(elapsed - nodeTimes_[stage]);
            if (error < bestError) {
                bestError = error;
                bestStage = stage;
            }
        }
        return bestStage;
    }

    void setQpWarmStart_(bool enabled) {
        if (capsule_ == nullptr) {
            return;
        }
        int value = enabled ? 1 : 0;
        ocp_nlp_solver_opts_set(
            capsule_->nlp_config, capsule_->nlp_opts, "qp_warm_start", &value);
    }

    double filterAlpha_(double dt) const {
        const double gain = options_.outputFilterGain;
        if (gain <= 0.0 || options_.controlDt <= 0.0) {
            return gain;
        }
        if (gain >= 1.0) {
            return 1.0;
        }
        const double timeConstant = -options_.controlDt / std::log(1.0 - gain);
        return 1.0 - std::exp(-dt / timeConstant);
    }

    std::array<double, uam_mpc_underactuated_generated::NX> makeState_(
        const UamState& state) const {
        std::array<double, uam_mpc_underactuated_generated::NX> x;
        const Eigen::Quaterniond q = state.orientation.normalized();
        for (int i = 0; i < 3; ++ i) {
            x[i] = state.position[i];
            x[3 + i] = state.velocity[i];
            x[10 + i] = state.angularVelocity[i];
        }
        x[6] = q.w();
        x[7] = q.x();
        x[8] = q.y();
        x[9] = q.z();
        for (int i = 0; i < 4; ++ i) {
            x[13 + i] = state.jointPosition[i];
        }
        return x;
    }

    std::array<double, uam_mpc_underactuated_generated::NP> makeParams_(
        const MpcReference& reference,
        const Vec3d& basePositionReference
    ) const {
        std::array<double, uam_mpc_underactuated_generated::NP> params{};
        Eigen::Quaterniond orientation = reference.eeOrientation.normalized();
        if (orientation.w() < 0.0) {
            orientation = Eigen::Quaterniond(
                -orientation.w(), -orientation.x(), -orientation.y(), -orientation.z());
        }
        params[0] = reference.eePosition[0];
        params[1] = reference.eePosition[1];
        params[2] = reference.eePosition[2];
        params[3] = orientation.w();
        params[4] = orientation.x();
        params[5] = orientation.y();
        params[6] = orientation.z();
        for (int i = 0; i < 4; ++ i) {
            params[7 + i] = reference.joint[i];
        }
        for (int i = 0; i < 8; ++ i) {
            params[11 + i] = uPrev_[i];
        }
        params[19] = basePositionReference[0];
        params[20] = basePositionReference[1];
        params[21] = basePositionReference[2];
        params[22] = reference.baseYaw;
        for (int i = 0; i < 3; ++ i) {
            params[23 + i] = options_.tauExt[i];
        }
        for (int i = 0; i < 4; ++ i) {
            params[26 + i] = options_.jointBias[i];
        }
        return params;
    }

    std::array<double, uam_mpc_underactuated_generated::NY> makeStageReference_(
        const MpcReference& reference
    ) const {
        std::array<double, uam_mpc_underactuated_generated::NY> yref{};
        for (int i = 0; i < 4; ++ i) {
            yref[13 + i] = reference.joint[i];
        }
        yref[22] = options_.mass * options_.gravity;
        return yref;
    }

    std::array<double, uam_mpc_underactuated_generated::NYE> makeTerminalReference_(
        const MpcReference& reference
    ) const {
        std::array<double, uam_mpc_underactuated_generated::NYE> yref{};
        for (int i = 0; i < 4; ++ i) {
            yref[13 + i] = reference.joint[i];
        }
        return yref;
    }

    using StateTrajectory = std::array<
        std::array<double, uam_mpc_underactuated_generated::NX>,
        uam_mpc_underactuated_generated::N + 1>;
    using ControlTrajectory = std::array<
        std::array<double, uam_mpc_underactuated_generated::NU>,
        uam_mpc_underactuated_generated::N>;

    UnderactOptions options_;
    uam_mpc_underactuated_generated::SolverCapsule* capsule_{nullptr};
    VecXd uPrev_{VecXd::Zero(8)};
    StateTrajectory xTrajectory_{};
    ControlTrajectory uTrajectory_{};
    std::array<double, uam_mpc_underactuated_generated::N> timeSteps_{};
    std::array<double, uam_mpc_underactuated_generated::N + 1> nodeTimes_{};
    std::chrono::steady_clock::time_point lastSuccessTime_{};
    bool hasLastCommand_{false};
    bool hasTrajectory_{false};
    bool hasSuccessTime_{false};
    bool needsWarmUp_{true};
    bool qpWarmStartCold_{false};
    bool hasLoggedFirstCommit_{false};
    int consecutiveFailures_{0};
    int warmUpCount_{0};
    double measuredDt_{0.0};
    int debugCount_{0};
    int lastStatus_{0};
    double solveTimeMs_{0.0};
};

} // arc
