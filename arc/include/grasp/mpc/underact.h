#pragma once

#include <base/iarc.h>
#include <grasp/core/graspdata.h>
#include <base/misc.h>
#include <grasp/mpc/mpcbackend.h>
#include <acados_solver_ocp_uam_mpc_underactuated_a41cb1ba.h>

namespace arc {

namespace uam_mpc_underactuated_generated {

using SolverCapsule = ocp_uam_mpc_underactuated_a41cb1ba_solver_capsule;

constexpr int NX = OCP_UAM_MPC_UNDERACTUATED_A41CB1BA_NX;
constexpr int NU = OCP_UAM_MPC_UNDERACTUATED_A41CB1BA_NU;
constexpr int NP = OCP_UAM_MPC_UNDERACTUATED_A41CB1BA_NP;
constexpr int NY = OCP_UAM_MPC_UNDERACTUATED_A41CB1BA_NY;
constexpr int NYE = OCP_UAM_MPC_UNDERACTUATED_A41CB1BA_NYN;
constexpr int N = OCP_UAM_MPC_UNDERACTUATED_A41CB1BA_N;
static_assert(N == kMpcHorizon, "acados horizon must match kMpcHorizon");

inline SolverCapsule* createCapsule() {
    return ocp_uam_mpc_underactuated_a41cb1ba_acados_create_capsule();
}

inline int createSolver(SolverCapsule* capsule) {
    return ocp_uam_mpc_underactuated_a41cb1ba_acados_create(capsule);
}

inline int freeSolver(SolverCapsule* capsule) {
    return ocp_uam_mpc_underactuated_a41cb1ba_acados_free(capsule);
}

inline int freeCapsule(SolverCapsule* capsule) {
    return ocp_uam_mpc_underactuated_a41cb1ba_acados_free_capsule(capsule);
}

inline int reset(SolverCapsule* capsule) {
    return ocp_uam_mpc_underactuated_a41cb1ba_acados_reset(capsule, 1, 1, 1, 1);
}

inline int updateParams(SolverCapsule* capsule, int stage, double* params) {
    return ocp_uam_mpc_underactuated_a41cb1ba_acados_update_params(capsule, stage, params, NP);
}

inline int solve(SolverCapsule* capsule) {
    return ocp_uam_mpc_underactuated_a41cb1ba_acados_solve(capsule);
}

} // namespace uam_mpc_underactuated_generated

struct UnderactOptions {
    double outputFilterGain{0.6};
    double controlDt{0.01};
    double mass{4.4069};
    double gravity{9.81};
    double maxThrust{92.0};
    double maxTorque{10.0};
    double maxTilt{0.45};
    double maxAngularVelocity{2.0};
    Vec3d tauExt{Vec3d::Zero()};
    Vec3d com{-0.0144, 0.0, -0.0438};
    Vec3d fExtW{Vec3d::Zero()};
    Vec4d jointBias{Vec4d::Zero()};
    Vec4d jointMin{Vec4d(-0.5 * __pi__, -2.6, -2.6, -2.6)};
    Vec4d jointMax{Vec4d(0.5 * __pi__, 2.6, 2.6, 2.6)};
    double maxWarmStartAge{0.1};
    bool warmStartTrajectory{true};
    int maxShiftStages{uam_mpc_underactuated_generated::N / 2};
    int maxConsecutiveFailures{2};
    bool coldStartQpAfterFailure{true};
};

class UnderAct : public MpcBackend {
public:
    explicit UnderAct(
        const UnderactOptions& options = UnderactOptions())
        : options_(options)
    {}

    ~UnderAct() override {
        free();
    }

    UnderAct(const UnderAct&) = delete;
    UnderAct& operator=(const UnderAct&) = delete;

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
        lastSuccessTime_ = 0.0;
        consecutiveFailures_ = 0;
        needsWarmUp_ = true;
        qpWarmStartCold_ = false;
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
        torqueBias_ = tauExt;
        options_.jointBias = jointBias;
    }

    void setVehicleParameters(double mass, const Vec3d& com) override {
        options_.mass = mass;
        options_.com = com;
    }

    void setDisturbanceEstimate(const WrenchEstimate& estimate) override {
        if (estimate.valid) {
            options_.fExtW = estimate.forceWorld;
            options_.tauExt = torqueBias_ + estimate.torqueBody;
        } else {
            options_.fExtW.setZero();
            options_.tauExt = torqueBias_;
        }
    }

    void setMeasuredDt(double dt) override {
        measuredDt_ = std::max(0.0, dt);
    }

    void setAppliedCommand(const UamCommand& command) override {
        uPrev_ = VecXd(8);
        uPrev_[0] = command.thrust;
        uPrev_.segment<3>(1) = command.torque;
        uPrev_.tail<4>() = command.joint;
        hasLastCommand_ = true;
    }

    bool solve(
        const UamState& state,
        const MpcReference& reference,
        UamCommand& command
    ) override {
        MpcReferenceSequence sequence;
        sequence.fill(reference);
        return solveInternal_(state, sequence, command, true);
    }

    bool solve(
        const UamState& state,
        const MpcReferenceSequence& sequence,
        UamCommand& command
    ) override {
        return solveInternal_(state, sequence, command, true);
    }

    bool warmUp(
        const UamState& state,
        const MpcReference& reference,
        UamCommand& command
    ) override {
        MpcReferenceSequence sequence;
        sequence.fill(reference);
        return solveInternal_(state, sequence, command, false);
    }

private:
    bool solveInternal_(
        const UamState& state,
        const MpcReferenceSequence& sequence,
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

        const double solveStart = state.stamp;
        double elapsed = 0.0;
        int shiftStages = 0;
        bool useTrajectory = false;
        if (options_.warmStartTrajectory && hasTrajectory_ && hasSuccessTime_) {
            elapsed = solveStart - lastSuccessTime_;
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
            const MpcReference& stageReference = sequence[stage];
            auto params = makeParams_(stageReference);
            auto yref = makeStageReference_(stageReference);
            ocp_nlp_cost_model_set(
                capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in,
                stage, "yref", yref.data());
            uam_mpc_underactuated_generated::updateParams(capsule_, stage, params.data());
        }
        const MpcReference& terminalReference =
            sequence[uam_mpc_underactuated_generated::N];
        auto terminalParams = makeParams_(terminalReference);
        auto yrefTerminal = makeTerminalReference_(terminalReference);
        ocp_nlp_cost_model_set(
            capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in,
            uam_mpc_underactuated_generated::N, "yref", yrefTerminal.data());
        uam_mpc_underactuated_generated::updateParams(
            capsule_, uam_mpc_underactuated_generated::N, terminalParams.data());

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
                if (consecutiveFailures_ == 1
                    || consecutiveFailures_ % 25 == 0) {
                    std::fprintf(stderr,
                        "MPCFAIL status=%d fail=%d solve=%.1fms elapsed=%.3f "
                        "shift=%d warm=%d cold=%d\n",
                        solveStatus, consecutiveFailures_, solveMs, elapsed,
                        shiftStages, usedTrajectoryGuess ? 1 : 0,
                        qpWarmStartCold_ ? 1 : 0);
                }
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
        if (commit && !hasLoggedFirstCommit_) {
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
        if (commit && (++ debugCount_ % 500) == 0) {
            std::fprintf(stderr,
                "BASEDBG x0=(%.3f,%.3f,%.3f) ref=(%.3f,%.3f,%.3f) xN=(%.3f,%.3f,%.3f) u0=(%.3f,%.3f,%.3f,%.3f)\n",
                state.position.x(), state.position.y(), state.position.z(),
                sequence[0].basePosition.x(), sequence[0].basePosition.y(),
                sequence[0].basePosition.z(),
                xTrajectory_[uam_mpc_underactuated_generated::N][0],
                xTrajectory_[uam_mpc_underactuated_generated::N][1],
                xTrajectory_[uam_mpc_underactuated_generated::N][2],
                uTrajectory_[0][0], uTrajectory_[0][1],
                uTrajectory_[0][2], uTrajectory_[0][3]);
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
        command.mode = 0;
        command.orientation = predicted;
        command.force = command.orientation.toRotationMatrix().col(2) * command.thrust;
        command.backend = MpcBackendKind::UnderAct;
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
        lastSuccessTime_ = 0.0;
        consecutiveFailures_ = 0;
        needsWarmUp_ = true;
        qpWarmStartCold_ = false;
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
        return MpcBackendKind::UnderAct;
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

    const std::array<double, kMpcHorizon + 1>& nodeTimes() const override {
        return nodeTimes_;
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
            x[17 + i] = state.jointVelocity[i];
        }
        return x;
    }

    std::array<double, uam_mpc_underactuated_generated::NP> makeParams_(
        const MpcReference& reference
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
        params[7] = reference.eeVelocity[0];
        params[8] = reference.eeVelocity[1];
        params[9] = reference.eeVelocity[2];
        for (int i = 0; i < 4; ++ i) {
            params[10 + i] = reference.joint[i];
        }
        for (int i = 0; i < 8; ++ i) {
            params[14 + i] = uPrev_[i];
        }
        params[22] = reference.basePosition[0];
        params[23] = reference.basePosition[1];
        params[24] = reference.basePosition[2];
        params[25] = reference.baseYaw;
        for (int i = 0; i < 3; ++ i) {
            params[26 + i] = options_.tauExt[i];
            params[34 + i] = options_.com[i];
            params[37 + i] = options_.fExtW[i];
        }
        for (int i = 0; i < 4; ++ i) {
            params[29 + i] = options_.jointBias[i];
        }
        params[33] = options_.mass;
        for (int i = 0; i < 4; ++ i) {
            params[40 + i] = reference.baseEsdf[i];
            params[44 + i] = reference.eeEsdf[i];
        }
        params[48] = reference.avoidanceClearance;
        return params;
    }

    std::array<double, uam_mpc_underactuated_generated::NY> makeStageReference_(
        const MpcReference& reference
    ) const {
        std::array<double, uam_mpc_underactuated_generated::NY> yref{};
        for (int i = 0; i < 3; ++ i) {
            yref[9 + i] = reference.baseVelocity[i];
        }
        yref[15] = reference.baseYawRate;
        yref[29] = options_.mass * options_.gravity;
        return yref;
    }

    std::array<double, uam_mpc_underactuated_generated::NYE> makeTerminalReference_(
        const MpcReference& reference
    ) const {
        std::array<double, uam_mpc_underactuated_generated::NYE> yref{};
        for (int i = 0; i < 3; ++ i) {
            yref[9 + i] = reference.baseVelocity[i];
        }
        yref[15] = reference.baseYawRate;
        return yref;
    }

    using StateTrajectory = std::array<
        std::array<double, uam_mpc_underactuated_generated::NX>,
        uam_mpc_underactuated_generated::N + 1>;
    using ControlTrajectory = std::array<
        std::array<double, uam_mpc_underactuated_generated::NU>,
        uam_mpc_underactuated_generated::N>;

    UnderactOptions options_;
    Vec3d torqueBias_{Vec3d::Zero()};
    uam_mpc_underactuated_generated::SolverCapsule* capsule_{nullptr};
    VecXd uPrev_{VecXd::Zero(8)};
    StateTrajectory xTrajectory_{};
    ControlTrajectory uTrajectory_{};
    std::array<double, uam_mpc_underactuated_generated::N> timeSteps_{};
    std::array<double, uam_mpc_underactuated_generated::N + 1> nodeTimes_{};
    double lastSuccessTime_{0.0};
    bool hasLastCommand_{false};
    bool hasTrajectory_{false};
    bool hasSuccessTime_{false};
    bool needsWarmUp_{true};
    bool qpWarmStartCold_{false};
    bool hasLoggedFirstCommit_{false};
    int consecutiveFailures_{0};
    double measuredDt_{0.0};
    int debugCount_{0};
    int lastStatus_{0};
    double solveTimeMs_{0.0};
};

} // arc
