#pragma once

#include <base/iarc.h>
#include <manipulation/core/data.h>
#include <base/misc.h>
#include <manipulation/mpc/backend.h>
#include <acados_solver_ocp_uam_mpc_underactuated_a41cb1ba.h>

#include <deque>
#include <vector>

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
    Vec3d armTorque{Vec3d::Zero()};
    Vec4d jointBias{Vec4d::Zero()};
    Vec4d jointMin{Vec4d(-0.5 * __pi__, -2.6, -2.6, -2.6)};
    Vec4d jointMax{Vec4d(0.5 * __pi__, 2.6, 2.6, 2.6)};
    Vec3d inertia{0.07511, 0.09237, 0.12653};
    double jointKp{100.0};
    double jointKd{20.0};
    double actuationLatency{0.0};
    double maxWarmStartAge{0.1};
    bool warmStartTrajectory{true};
    int maxShiftStages{uam_mpc_underactuated_generated::N / 2};
    int maxConsecutiveFailures{2};
    bool coldStartQpAfterFailure{true};
};

class UnderAct : public MpcBackend {
public:
    explicit UnderAct(const UnderactOptions& options = UnderactOptions())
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
        measuredDt_ = 0.0;
        lastStatus_ = 0;
        solveTimeMs_ = 0.0;
        commandHistory_.clear();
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
    void setModelParameters(double mass, const Vec3d& tauExt, const Vec4d& jointBias) {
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
    void setArmReactionTorque(const Vec3d& torque) override {
        options_.armTorque = torque;
    }
    void setMeasuredDt(double dt) override {
        measuredDt_ = std::max(0.0, dt);
    }
    void setAppliedCommand(const UamCommand& command, double stamp = 0.0) override {
        VecXd u(8);
        u[0] = command.thrust;
        u.segment<3>(1) = command.torque;
        u.tail<4>() = command.joint;
        uPrev_ = u;
        hasLastCommand_ = true;
        if (options_.actuationLatency > 0.0 && std::isfinite(stamp)) {
            commandHistory_.push_back({stamp, u});
            while (commandHistory_.size() > 64) {
                commandHistory_.pop_front();
            }
        }
    }
    bool solve(const UamState& state, const MpcReference& reference, UamCommand& command) override {
        MpcReferenceSequence sequence;
        sequence.fill(reference);
        return solveInternal_(state, sequence, command, true);
    }
    bool solve(const UamState& state, const MpcReferenceSequence& sequence, UamCommand& command) override {
        return solveInternal_(state, sequence, command, true);
    }
    bool warmUp(const UamState& state, const MpcReference& reference, UamCommand& command) override {
        MpcReferenceSequence sequence;
        sequence.fill(reference);
        return solveInternal_(state, sequence, command, false);
    }

private:
    bool solveInternal_(const UamState& state, const MpcReferenceSequence& sequence, UamCommand& command, bool commit) {
        if (capsule_ == nullptr) {
            return false;
        }

        if (!hasLastCommand_) {
            uPrev_.tail<4>() = state.jointPosition;
        }
        const double controlDt = measuredDt_ > 0.0 ? measuredDt_ : options_.controlDt;

        UamState solveState = state;
        bool predictedActive = false;
        if (options_.actuationLatency > 0.0) {
            UamState predicted;
            if (predictState_(state, predicted)) {
                solveState = predicted;
                predictedActive = true;
            }
        }
        std::array<double, uam_mpc_underactuated_generated::NX> x0 = makeState_(solveState);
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

        ocp_nlp_constraints_model_set(capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in, capsule_->nlp_out, 0, "lbx", x0.data());
        ocp_nlp_constraints_model_set(capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in, capsule_->nlp_out, 0, "ubx", x0.data());
        const bool usedTrajectoryGuess = useTrajectory;
        ocp_nlp_out_set(capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out, capsule_->nlp_in, 0, "x", x0.data());
        for (int stage = 1; stage <= uam_mpc_underactuated_generated::N; ++ stage) {
            const int sourceStage = usedTrajectoryGuess ? std::min(stage + shiftStages, uam_mpc_underactuated_generated::N) : 0;
            double* stateGuess = usedTrajectoryGuess ? xTrajectory_[sourceStage].data() : x0.data();
            ocp_nlp_out_set(capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out, capsule_->nlp_in, stage, "x", stateGuess);
        }
        for (int stage = 0; stage < uam_mpc_underactuated_generated::N; ++ stage) {
            double* controlGuess = uPrev_.data();
            if (usedTrajectoryGuess) {
                const int sourceStage = std::min(stage + shiftStages, uam_mpc_underactuated_generated::N - 1);
                controlGuess = uTrajectory_[sourceStage].data();
            }
            ocp_nlp_out_set(capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out, capsule_->nlp_in, stage, "u", controlGuess);
        }

        for (int stage = 0; stage < uam_mpc_underactuated_generated::N; ++ stage) {
            const MpcReference& stageReference = sequence[stage];
            auto params = makeParams_(stageReference);
            auto yref = makeStageReference_(stageReference);
            ocp_nlp_cost_model_set(capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in, stage, "yref", yref.data());
            uam_mpc_underactuated_generated::updateParams(capsule_, stage, params.data());
        }
        const MpcReference& terminalReference = sequence[uam_mpc_underactuated_generated::N];
        auto terminalParams = makeParams_(terminalReference);
        auto yrefTerminal = makeTerminalReference_(terminalReference);
        ocp_nlp_cost_model_set(
            capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in,
            uam_mpc_underactuated_generated::N, "yref", yrefTerminal.data());
        uam_mpc_underactuated_generated::updateParams(capsule_, uam_mpc_underactuated_generated::N, terminalParams.data());

        if (qpWarmStartCold_) {
            setQpWarmStart_(false);
        }
        const auto start = std::chrono::steady_clock::now();
        const int solveStatus = uam_mpc_underactuated_generated::solve(capsule_);
        const auto end = std::chrono::steady_clock::now();
        const double solveMs = std::chrono::duration<double, std::milli>(end - start).count();
        if (commit || solveStatus == 0) {
            lastStatus_ = solveStatus;
            solveTimeMs_ = commit ? solveMs : 0.0;
        }

        if (solveStatus != 0) {
            if (commit) { ++ consecutiveFailures_;
                if (consecutiveFailures_ >= options_.maxConsecutiveFailures) {
                    hasTrajectory_ = false;
                    needsWarmUp_ = true;
                }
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
        for (int stage = 0; stage <= uam_mpc_underactuated_generated::N; ++ stage) {
            ocp_nlp_out_get(capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out, stage, "x", xTrajectory_[stage].data());
        }
        for (int stage = 0; stage < uam_mpc_underactuated_generated::N; ++ stage) {
            ocp_nlp_out_get(capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out, stage, "u", uTrajectory_[stage].data());
        }
        hasTrajectory_ = true;
        hasSuccessTime_ = true;
        lastSuccessTime_ = solveStart;
        std::array<double, uam_mpc_underactuated_generated::NU> uOpt;
        ocp_nlp_out_get(capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out, 0, "u", uOpt.data());
        std::array<double, uam_mpc_underactuated_generated::NX> xNext;
        ocp_nlp_out_get(capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out, 1, "x", xNext.data());
        Eigen::Quaterniond predicted(xNext[6], xNext[7], xNext[8], xNext[9]);
        if (predicted.squaredNorm() > 1e-6) {
            predicted.normalize();
        } else {
            predicted = solveState.orientation.normalized();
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
        measuredDt_ = 0.0;
        lastStatus_ = 0;
        solveTimeMs_ = 0.0;
        options_.armTorque.setZero();
        options_.fExtW.setZero();
        commandHistory_.clear();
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
            ocp_nlp_in_get(capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in, stage, "Ts", &ts);
            if (!(ts > 0.0)) {
                ts = stage == 0 ? options_.controlDt : (0.64 - options_.controlDt) / (uam_mpc_underactuated_generated::N - 1);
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
        ocp_nlp_solver_opts_set(capsule_->nlp_config, capsule_->nlp_opts, "qp_warm_start", &value);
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
    struct CommandSample {
        double stamp{0.0};
        VecXd u;
    };
    bool predictState_(const UamState& state, UamState& out) const {
        const double latency = options_.actuationLatency;
        if (latency <= 0.0 || commandHistory_.empty() || !(state.stamp > 0.0)) {
            return false;
        }
        if (commandHistory_.front().stamp > state.stamp - latency + 1e-6) {
            return false;
        }
        size_t activeIndex = 0;
        for (size_t i = 0; i < commandHistory_.size(); ++ i) {
            if (commandHistory_[i].stamp + latency <= state.stamp + 1e-9) {
                activeIndex = i;
            } else {
                break;
            }
        }
        std::vector<std::pair<double, const VecXd*>> segments;
        segments.push_back({0.0, &commandHistory_[activeIndex].u});
        for (size_t i = activeIndex + 1; i < commandHistory_.size(); ++ i) {
            const double offset = commandHistory_[i].stamp + latency - state.stamp;
            if (offset <= 0.0) {
                continue;
            }
            if (offset >= latency) {
                break;
            }
            segments.push_back({offset, &commandHistory_[i].u});
        }
        std::array<double, uam_mpc_underactuated_generated::NX> x = makeState_(state);
        for (size_t s = 0; s < segments.size(); ++ s) {
            const double t0 = segments[s].first;
            const double t1 = s + 1 < segments.size() ? segments[s + 1].first : latency;
            const double span = t1 - t0;
            if (span <= 0.0) {
                continue;
            }
            const int substeps = std::max(1, static_cast<int>(std::ceil(span / 0.002)));
            const double h = span / static_cast<double>(substeps);
            for (int k = 0; k < substeps; ++ k) {
                x = rk4Step_(x, *segments[s].second, h);
            }
        }
        out = state;
        out.position = Vec3d(x[0], x[1], x[2]);
        out.velocity = Vec3d(x[3], x[4], x[5]);
        Eigen::Quaterniond orientation(x[6], x[7], x[8], x[9]);
        if (orientation.squaredNorm() > 1e-9) {
            out.orientation = orientation.normalized();
        }
        out.angularVelocity = Vec3d(x[10], x[11], x[12]);
        out.jointPosition = Vec4d(x[13], x[14], x[15], x[16]);
        out.jointVelocity = Vec4d(x[17], x[18], x[19], x[20]);
        return true;
    }
    std::array<double, uam_mpc_underactuated_generated::NX> rk4Step_(
        const std::array<double, uam_mpc_underactuated_generated::NX>& x,
        const VecXd& u, double h) const {
        const auto k1 = derivative_(x, u);
        std::array<double, uam_mpc_underactuated_generated::NX> x2;
        for (int i = 0; i < uam_mpc_underactuated_generated::NX; ++ i) {
            x2[i] = x[i] + 0.5 * h * k1[i];
        }
        const auto k2 = derivative_(x2, u);
        std::array<double, uam_mpc_underactuated_generated::NX> x3;
        for (int i = 0; i < uam_mpc_underactuated_generated::NX; ++ i) {
            x3[i] = x[i] + 0.5 * h * k2[i];
        }
        const auto k3 = derivative_(x3, u);
        std::array<double, uam_mpc_underactuated_generated::NX> x4;
        for (int i = 0; i < uam_mpc_underactuated_generated::NX; ++ i) {
            x4[i] = x[i] + h * k3[i];
        }
        const auto k4 = derivative_(x4, u);
        std::array<double, uam_mpc_underactuated_generated::NX> next;
        for (int i = 0; i < uam_mpc_underactuated_generated::NX; ++ i) {
            next[i] = x[i] + h * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]) / 6.0;
        }
        const double qNorm = std::sqrt(next[6] * next[6] + next[7] * next[7]
            + next[8] * next[8] + next[9] * next[9]);
        if (qNorm > 1e-9) {
            for (int i = 6; i < 10; ++ i) {
                next[i] /= qNorm;
            }
        }
        return next;
    }
    std::array<double, uam_mpc_underactuated_generated::NX> derivative_(
        const std::array<double, uam_mpc_underactuated_generated::NX>& x, const VecXd& u) const {
        std::array<double, uam_mpc_underactuated_generated::NX> dx{};
        const double qw = x[6], qx = x[7], qy = x[8], qz = x[9];
        Mat3d rotation;
        rotation << 1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qw * qz), 2 * (qx * qz + qw * qy),
            2 * (qx * qy + qw * qz), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qw * qx),
            2 * (qx * qz - qw * qy), 2 * (qy * qz + qw * qx), 1 - 2 * (qx * qx + qy * qy);
        const double thrust = u[0];
        const Vec3d torque(u[1], u[2], u[3]);
        const Vec4d jointCommand = u.tail<4>();
        const Vec3d forceWorld = rotation * Vec3d(0.0, 0.0, thrust) + options_.fExtW;
        dx[0] = x[3]; dx[1] = x[4]; dx[2] = x[5];
        const Vec3d acceleration = forceWorld / options_.mass + Vec3d(0.0, 0.0, -options_.gravity);
        dx[3] = acceleration[0]; dx[4] = acceleration[1]; dx[5] = acceleration[2];
        const double wx = x[10], wy = x[11], wz = x[12];
        dx[6] = 0.5 * (-qx * wx - qy * wy - qz * wz);
        dx[7] = 0.5 * (qw * wx + qy * wz - qz * wy);
        dx[8] = 0.5 * (qw * wy - qx * wz + qz * wx);
        dx[9] = 0.5 * (qw * wz + qx * wy - qy * wx);
        const Vec3d inertia = options_.inertia;
        const Vec3d inertiaTorque(
            wy * inertia[2] * wz - wz * inertia[1] * wy,
            wz * inertia[0] * wx - wx * inertia[2] * wz,
            wx * inertia[1] * wy - wy * inertia[0] * wx);
        const Vec3d gravityBody = rotation.transpose() * Vec3d(0.0, 0.0, -options_.gravity);
        const Vec3d gravityTorque = options_.com.cross(options_.mass * gravityBody);
        const Vec3d angularAcceleration = (torque + options_.tauExt + options_.armTorque
            + gravityTorque - inertiaTorque).cwiseQuotient(inertia);
        dx[10] = angularAcceleration[0];
        dx[11] = angularAcceleration[1];
        dx[12] = angularAcceleration[2];
        for (int i = 0; i < 4; ++ i) {
            dx[13 + i] = x[17 + i];
            dx[17 + i] = options_.jointKp * (jointCommand[i] - x[13 + i] - options_.jointBias[i])
                - options_.jointKd * x[17 + i];
        }
        return dx;
    }
    std::array<double, uam_mpc_underactuated_generated::NX> makeState_(const UamState& state) const {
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
    std::array<double, uam_mpc_underactuated_generated::NP> makeParams_(const MpcReference& reference) const {
        std::array<double, uam_mpc_underactuated_generated::NP> params{};
        Eigen::Quaterniond orientation = reference.eeOrientation.normalized();
        if (orientation.w() < 0.0) {
            orientation = Eigen::Quaterniond(-orientation.w(), -orientation.x(), -orientation.y(), -orientation.z());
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
            params[26 + i] = options_.tauExt[i] + options_.armTorque[i];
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
    std::array<double, uam_mpc_underactuated_generated::NY> makeStageReference_(const MpcReference& reference) const {
        std::array<double, uam_mpc_underactuated_generated::NY> yref{};
        for (int i = 0; i < 3; ++ i) {
            yref[9 + i] = reference.baseVelocity[i];
        }
        yref[15] = reference.baseYawRate;
        yref[29] = options_.mass * options_.gravity;
        return yref;
    }
    std::array<double, uam_mpc_underactuated_generated::NYE> makeTerminalReference_(const MpcReference& reference) const {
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
    std::deque<CommandSample> commandHistory_;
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
    int consecutiveFailures_{0};
    double measuredDt_{0.0};
    int lastStatus_{0};
    double solveTimeMs_{0.0};
};

} // arc
