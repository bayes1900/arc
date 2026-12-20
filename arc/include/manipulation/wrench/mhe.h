#pragma once

#include <base/iarc.h>
#include <manipulation/config/wrench.h>
#include <manipulation/core/data.h>
#include <manipulation/core/dynamics.h>

#include <acados_solver_ocp_wrench_mhe_156715a1.h>

namespace arc {

namespace wrench_mhe_generated {

using SolverCapsule = ocp_wrench_mhe_156715a1_solver_capsule;

constexpr int NX = OCP_WRENCH_MHE_156715A1_NX;
constexpr int NU = OCP_WRENCH_MHE_156715A1_NU;
constexpr int NP = OCP_WRENCH_MHE_156715A1_NP;
constexpr int NY0 = OCP_WRENCH_MHE_156715A1_NY0;
constexpr int NY = OCP_WRENCH_MHE_156715A1_NY;
constexpr int NYN = OCP_WRENCH_MHE_156715A1_NYN;
constexpr int N = OCP_WRENCH_MHE_156715A1_N;

inline SolverCapsule* createCapsule() {
    return ocp_wrench_mhe_156715a1_acados_create_capsule();
}

inline int createSolver(SolverCapsule* capsule) {
    return ocp_wrench_mhe_156715a1_acados_create(capsule);
}

inline int freeSolver(SolverCapsule* capsule) {
    return ocp_wrench_mhe_156715a1_acados_free(capsule);
}

inline int freeCapsule(SolverCapsule* capsule) {
    return ocp_wrench_mhe_156715a1_acados_free_capsule(capsule);
}

inline int reset(SolverCapsule* capsule) {
    return ocp_wrench_mhe_156715a1_acados_reset(capsule, 1, 1, 1, 1);
}

inline int updateParams(SolverCapsule* capsule, int stage, double* params) {
    return ocp_wrench_mhe_156715a1_acados_update_params(capsule, stage, params, NP);
}

inline int updateTimeSteps(SolverCapsule* capsule, int stages, double* steps) {
    return ocp_wrench_mhe_156715a1_acados_update_time_steps(capsule, stages, steps);
}

inline int solve(SolverCapsule* capsule) {
    return ocp_wrench_mhe_156715a1_acados_solve(capsule);
}

} // namespace wrench_mhe_generated

struct WrenchMeasurement {
    Vec3d forceWorld{Vec3d::Zero()};
    Vec3d angularVelocity{Vec3d::Zero()};
    Vec4d jointPosition{Vec4d::Zero()};
    Vec4d jointVelocity{Vec4d::Zero()};
    bool valid{false};
};

class MheWrenchEstimator {
private:
    static constexpr int MeasurementSize = 14;
    static constexpr int ParameterSize = 19;
    static constexpr int ArrivalStateOffset = 20;
    static_assert(MeasurementSize + 6 == ArrivalStateOffset, "unexpected MHE stage layout");
    static_assert(ArrivalStateOffset + wrench_mhe_generated::NX == wrench_mhe_generated::NY0,
        "unexpected MHE arrival layout");
    static_assert(ParameterSize == wrench_mhe_generated::NP, "unexpected MHE parameter layout");
    static_assert(MeasurementSize == wrench_mhe_generated::NYN, "unexpected MHE terminal layout");
    static_assert(wrench_mhe_generated::NY == MeasurementSize + wrench_mhe_generated::NU,
        "unexpected MHE stage layout");
public:
    MheWrenchEstimator(const WrenchConfig& wrench, const RobotModel& model)
        : mhe_(wrench.mhe)
        , com_(Vec3d::Zero())
        , inertia_(Mat3d::Identity())
        , armDynamics_(model)
    {
        const WholeBodyParameters body = model.wholeBodyParameters(Vec4d::Zero(), 0.0);
        com_ = body.com;
        inertia_ = body.inertia;
    }
    ~MheWrenchEstimator() {
        free();
    }
    MheWrenchEstimator(const MheWrenchEstimator&) = delete;
    MheWrenchEstimator& operator=(const MheWrenchEstimator&) = delete;
    bool initialize() {
        if (capsule_ != nullptr) {
            return true;
        }
        capsule_ = wrench_mhe_generated::createCapsule();
        if (capsule_ == nullptr) {
            return false;
        }
        if (wrench_mhe_generated::createSolver(capsule_) != 0) {
            wrench_mhe_generated::freeSolver(capsule_);
            wrench_mhe_generated::freeCapsule(capsule_);
            capsule_ = nullptr;
            return false;
        }
        std::array<double, wrench_mhe_generated::NY0 * wrench_mhe_generated::NY0> weight{};
        if (ocp_nlp_cost_model_get(
                capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in,
                0, "W", weight.data()) != 0) {
            free();
            return false;
        }
        for (int i = 0; i < wrench_mhe_generated::NY0; ++ i) {
            for (int j = 0; j < wrench_mhe_generated::NY0; ++ j) {
                arrivalWeight_(i, j) = weight[i + j * wrench_mhe_generated::NY0];
            }
        }
        initializeTiming_();
        resetState_();
        return true;
    }
    void free() {
        if (capsule_ != nullptr) {
            wrench_mhe_generated::freeSolver(capsule_);
            wrench_mhe_generated::freeCapsule(capsule_);
            capsule_ = nullptr;
        }
    }
    void reset() {
        if (capsule_ != nullptr) {
            wrench_mhe_generated::reset(capsule_);
        }
        resetState_();
        timeStep_ = 0.0;
    }
    WrenchEstimate update(
        const WrenchMeasurement& measurement,
        const Vec3d& actuatorTorque,
        const Vec4d& jointAcceleration,
        const Vec3d& gravityBase,
        double dt
    ) {
        WrenchEstimate estimate;
        if (!validInput_(measurement, actuatorTorque, jointAcceleration, gravityBase, dt)
            || !syncTimeStep_(dt)) {
            ++ consecutiveFailures_;
            return estimate;
        }
        const Eigen::Matrix<double, 6, 1> reaction = armDynamics_.reactionWrench(
            measurement.jointPosition, measurement.jointVelocity, jointAcceleration, gravityBase);
        const Eigen::Matrix<double, 6, 1> staticReaction = armDynamics_.reactionWrench(
            measurement.jointPosition, Vec4d::Zero(), Vec4d::Zero(), gravityBase);
        if (!reaction.allFinite() || !staticReaction.allFinite()) {
            ++ consecutiveFailures_;
            return estimate;
        }
        const Vec3d dynamicForce = reaction.head<3>() - staticReaction.head<3>();
        const Vec3d dynamicTorque = reaction.tail<3>() - staticReaction.tail<3>();
        const Vec3d armTorque = dynamicTorque - com_.cross(dynamicForce);
        const std::array<double, ParameterSize> control =
            makeParameter_(actuatorTorque, armTorque, jointAcceleration, inertia_);
        const WindowSnapshot backup = captureWindow_();
        // Covariance follows the shifted arrival state at window stage 0.
        advanceWindow_(measurement, control, dt);
        if (!solveWindow_()) {
            restoreWindow_(backup);
            ++ consecutiveFailures_;
            return estimate;
        }
        consecutiveFailures_ = 0;
        estimate.forceWorld = Vec3d(
            terminalState_[3], terminalState_[4], terminalState_[5]);
        estimate.torqueBody = Vec3d(
            terminalState_[6], terminalState_[7], terminalState_[8]);
        estimate.valid = estimate.forceWorld.allFinite() && estimate.torqueBody.allFinite();
        x0Bar_ = nextState_;
        return estimate;
    }
    bool initialized() const {
        return capsule_ != nullptr;
    }
    bool healthy() const {
        return capsule_ != nullptr && consecutiveFailures_ < mhe_.maxConsecutiveFailures;
    }
    int consecutiveFailures() const {
        return consecutiveFailures_;
    }
    int lastStatus() const {
        return lastStatus_;
    }
    double solveTimeMs() const {
        return solveTimeMs_;
    }
    const Eigen::Matrix<double, wrench_mhe_generated::NX, wrench_mhe_generated::NX>& covariance() const {
        return covariance_;
    }
    void setModelParameters(const Vec3d& com, const Mat3d& inertia, double payloadMass) {
        if (!com.allFinite() || !misc::isSymmetricPositiveDefinite(inertia)
            || !std::isfinite(payloadMass)) {
            return;
        }
        const double mass = std::max(0.0, payloadMass);
        const bool payloadChanged = hasModelParameters_
            && std::abs(mass - payloadMass_) > 1e-12;
        com_ = com;
        inertia_ = inertia;
        payloadMass_ = mass;
        armDynamics_.setPayload(mass);
        hasModelParameters_ = true;
        if (payloadChanged) {
            if (capsule_ != nullptr) {
                reset();
            } else {
                resetState_();
            }
        }
    }

private:
    struct WindowSnapshot {
        std::array<std::array<double, MeasurementSize>, wrench_mhe_generated::N + 1> measurement{};
        std::array<std::array<double, ParameterSize>, wrench_mhe_generated::N + 1> parameter{};
        Eigen::Matrix<double, wrench_mhe_generated::NX, wrench_mhe_generated::NX> covariance{};
        bool hasWindow{false};
        bool covarianceInitialized{false};
    };
    static bool validInput_(
        const WrenchMeasurement& measurement,
        const Vec3d& actuatorTorque,
        const Vec4d& jointAcceleration,
        const Vec3d& gravityBase,
        double dt
    ) {
        return std::isfinite(dt) && dt > 0.0
            && measurement.valid
            && measurement.forceWorld.allFinite()
            && measurement.angularVelocity.allFinite()
            && measurement.jointPosition.allFinite()
            && measurement.jointVelocity.allFinite()
            && actuatorTorque.allFinite()
            && jointAcceleration.allFinite() && gravityBase.allFinite();
    }
    WindowSnapshot captureWindow_() const {
        return WindowSnapshot{
            measurementWindow_, parameterWindow_, covariance_, hasWindow_, covarianceInitialized_};
    }
    void restoreWindow_(const WindowSnapshot& snapshot) {
        measurementWindow_ = snapshot.measurement;
        parameterWindow_ = snapshot.parameter;
        covariance_ = snapshot.covariance;
        hasWindow_ = snapshot.hasWindow;
        covarianceInitialized_ = snapshot.covarianceInitialized;
        arrivalWeightDirty_ = true;
    }
    void advanceWindow_(
        const WrenchMeasurement& measurement,
        const std::array<double, ParameterSize>& control,
        double dt
    ) {
        if (!hasWindow_) {
            initializeWindow_(measurement, control);
            return;
        }
        pushMeasurement_(measurement, control);
        predictCovariance_(dt);
        updateCovariance_();
    }
    bool solveWindow_() {
        if (!setStageReferences_()) {
            return false;
        }
        const auto start = std::chrono::steady_clock::now();
        lastStatus_ = wrench_mhe_generated::solve(capsule_);
        const auto end = std::chrono::steady_clock::now();
        solveTimeMs_ = std::chrono::duration<double, std::milli>(end - start).count();
        return lastStatus_ == 0 && readTrajectory_();
    }
    bool syncTimeStep_(double dt) {
        if (timeStep_ > 0.0 && std::abs(dt - timeStep_) <= 1e-12) {
            return true;
        }
        std::array<double, wrench_mhe_generated::N> steps{};
        steps.fill(dt);
        if (wrench_mhe_generated::updateTimeSteps(capsule_, static_cast<int>(steps.size()), steps.data()) != 0) {
            return false;
        }
        timeStep_ = dt;
        return true;
    }
    void initializeTiming_() {
        double ts = 0.0;
        ocp_nlp_in_get(capsule_->nlp_config, capsule_->nlp_dims,
            capsule_->nlp_in, 0, "Ts", &ts);
        timeStep_ = std::isfinite(ts) && ts > 0.0 ? ts : 0.01;
    }
    void resetState_() {
        for (auto& value : measurementWindow_) {
            value.fill(0.0);
        }
        for (auto& value : parameterWindow_) {
            value.fill(0.0);
        }
        nextState_.fill(0.0);
        terminalState_.fill(0.0);
        x0Bar_.fill(0.0);
        covariance_.setZero();
        covarianceInitialized_ = false;
        arrivalWeightDirty_ = true;
        hasWindow_ = false;
        consecutiveFailures_ = 0;
        lastStatus_ = 0;
        solveTimeMs_ = 0.0;
    }
    void initializeWindow_(
        const WrenchMeasurement& measurement,
        const std::array<double, ParameterSize>& control
    ) {
        for (auto& value : measurementWindow_) {
            value = makeMeasurement_(measurement);
        }
        for (auto& value : parameterWindow_) {
            value = control;
        }
        x0Bar_.fill(0.0);
        x0Bar_[0] = measurement.angularVelocity.x();
        x0Bar_[1] = measurement.angularVelocity.y();
        x0Bar_[2] = measurement.angularVelocity.z();
        x0Bar_[3] = measurement.forceWorld.x();
        x0Bar_[4] = measurement.forceWorld.y();
        x0Bar_[5] = measurement.forceWorld.z();
        for (int i = 0; i < 4; ++ i) {
            x0Bar_[9 + i] = measurement.jointPosition[i];
            x0Bar_[13 + i] = measurement.jointVelocity[i];
        }
        initializeCovariance_();
        hasWindow_ = true;
    }
    void initializeCovariance_() {
        covariance_.setZero();
        for (int i = 0; i < 3; ++ i) {
            covariance_(i, i) = mhe_.initialOmegaVariance;
            covariance_(3 + i, 3 + i) = mhe_.initialForceVariance;
            covariance_(6 + i, 6 + i) = mhe_.initialTorqueVariance;
        }
        for (int i = 0; i < 4; ++ i) {
            covariance_(9 + i, 9 + i) = mhe_.initialJointVariance;
            covariance_(13 + i, 13 + i) = mhe_.initialJointVelocityVariance;
        }
        covarianceInitialized_ = true;
        arrivalWeightDirty_ = true;
    }
    void predictCovariance_(double dt) {
        if (!mhe_.covarianceAdaptive || !covarianceInitialized_) {
            return;
        }
        Eigen::Matrix<double, wrench_mhe_generated::NX, wrench_mhe_generated::NX> transition =
            Eigen::Matrix<double, wrench_mhe_generated::NX, wrench_mhe_generated::NX>::Identity();
        for (int i = 0; i < 4; ++ i) {
            transition(9 + i, 13 + i) = dt;
        }
        Eigen::Matrix<double, wrench_mhe_generated::NX, wrench_mhe_generated::NX> process =
            Eigen::Matrix<double, wrench_mhe_generated::NX, wrench_mhe_generated::NX>::Zero();
        const double omegaVariance = mhe_.processOmegaStd * mhe_.processOmegaStd * dt;
        const double forceVariance = mhe_.processForceStd * mhe_.processForceStd * dt;
        const double torqueVariance = mhe_.processTorqueStd * mhe_.processTorqueStd * dt;
        const double jointVariance = mhe_.processJointStd * mhe_.processJointStd * dt;
        const double jointVelocityVariance =
            mhe_.processJointVelocityStd * mhe_.processJointVelocityStd * dt;
        for (int i = 0; i < 3; ++ i) {
            process(i, i) = omegaVariance;
            process(3 + i, 3 + i) = forceVariance;
            process(6 + i, 6 + i) = torqueVariance;
            process(9 + i, 9 + i) = jointVariance;
            process(13 + i, 13 + i) = jointVelocityVariance;
        }
        covariance_ = transition * covariance_ * transition.transpose() + process;
        if (!covariance_.allFinite()) {
            initializeCovariance_();
        }
        arrivalWeightDirty_ = true;
    }
    void updateCovariance_() {
        if (!mhe_.covarianceAdaptive || !covarianceInitialized_) {
            return;
        }
        using ObservationMatrix = Eigen::Matrix<double, MeasurementSize, wrench_mhe_generated::NX>;
        using NoiseMatrix = Eigen::Matrix<double, MeasurementSize, MeasurementSize>;
        ObservationMatrix observation = ObservationMatrix::Zero();
        NoiseMatrix noise = NoiseMatrix::Zero();
        for (int i = 0; i < 3; ++ i) {
            observation(i, 3 + i) = 1.0;
            observation(3 + i, i) = 1.0;
            noise(i, i) = mhe_.measurementForceStd * mhe_.measurementForceStd;
            noise(3 + i, 3 + i) = mhe_.measurementOmegaStd * mhe_.measurementOmegaStd;
        }
        for (int i = 0; i < 4; ++ i) {
            observation(6 + i, 9 + i) = 1.0;
            observation(10 + i, 13 + i) = 1.0;
            noise(6 + i, 6 + i) = mhe_.measurementJointStd * mhe_.measurementJointStd;
            noise(10 + i, 10 + i) =
                mhe_.measurementJointVelocityStd * mhe_.measurementJointVelocityStd;
        }
        const NoiseMatrix innovation =
            observation * covariance_ * observation.transpose() + noise;
        if (!innovation.allFinite()) {
            initializeCovariance_();
            return;
        }
        const Eigen::LDLT<NoiseMatrix> decomposition(innovation);
        if (decomposition.info() != Eigen::Success) {
            initializeCovariance_();
            return;
        }
        const Eigen::Matrix<double, MeasurementSize, wrench_mhe_generated::NX> rhs =
            observation * covariance_;
        const Eigen::Matrix<double, MeasurementSize, wrench_mhe_generated::NX> gainTranspose =
            decomposition.solve(rhs);
        if (!gainTranspose.allFinite()) {
            initializeCovariance_();
            return;
        }
        const Eigen::Matrix<double, wrench_mhe_generated::NX, MeasurementSize> gain =
            gainTranspose.transpose();
        const Eigen::Matrix<double, wrench_mhe_generated::NX, wrench_mhe_generated::NX> identity =
            Eigen::Matrix<double, wrench_mhe_generated::NX, wrench_mhe_generated::NX>::Identity();
        const Eigen::Matrix<double, wrench_mhe_generated::NX, wrench_mhe_generated::NX> correction =
            identity - gain * observation;
        covariance_ = correction * covariance_ * correction.transpose()
            + gain * noise * gain.transpose();
        if (!covariance_.allFinite()) {
            initializeCovariance_();
        }
        arrivalWeightDirty_ = true;
    }
    bool updateArrivalWeight_() {
        if (!mhe_.covarianceAdaptive || !covarianceInitialized_ || !arrivalWeightDirty_) {
            return true;
        }
        constexpr int NX = wrench_mhe_generated::NX;
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, NX, NX>> solver(covariance_);
        if (solver.info() != Eigen::Success) {
            initializeCovariance_();
            solver.compute(covariance_);
            if (solver.info() != Eigen::Success) {
                return false;
            }
        }
        Eigen::Matrix<double, NX, 1> variance = solver.eigenvalues();
        for (int i = 0; i < NX; ++ i) {
            variance[i] = std::clamp(variance[i], mhe_.arrivalVarianceMin, mhe_.arrivalVarianceMax);
        }
        Eigen::Matrix<double, NX, NX> weight =
            solver.eigenvectors() * variance.cwiseInverse().asDiagonal() * solver.eigenvectors().transpose();
        weight = 0.5 * (weight + weight.transpose());
        for (int i = 0; i < NX; ++ i) {
            for (int j = 0; j < NX; ++ j) {
                arrivalWeight_(ArrivalStateOffset + i, ArrivalStateOffset + j) = weight(i, j);
            }
        }
        if (ocp_nlp_cost_model_set(
                capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in,
                0, "W", arrivalWeight_.data()) != 0) {
            return false;
        }
        arrivalWeightDirty_ = false;
        return true;
    }
    static std::array<double, MeasurementSize> makeMeasurement_(const WrenchMeasurement& measurement) {
        std::array<double, MeasurementSize> value;
        value[0] = measurement.forceWorld.x();
        value[1] = measurement.forceWorld.y();
        value[2] = measurement.forceWorld.z();
        value[3] = measurement.angularVelocity.x();
        value[4] = measurement.angularVelocity.y();
        value[5] = measurement.angularVelocity.z();
        for (int i = 0; i < 4; ++ i) {
            value[6 + i] = measurement.jointPosition[i];
            value[10 + i] = measurement.jointVelocity[i];
        }
        return value;
    }
    static std::array<double, ParameterSize> makeParameter_(
        const Vec3d& actuatorTorque,
        const Vec3d& armTorque,
        const Vec4d& jointAcceleration,
        const Mat3d& inertia
    ) {
        std::array<double, ParameterSize> value;
        value.fill(0.0);
        for (int i = 0; i < 3; ++ i) {
            value[i] = actuatorTorque[i];
            value[3 + i] = armTorque[i];
        }
        for (int i = 0; i < 4; ++ i) {
            value[6 + i] = jointAcceleration[i];
        }
        for (int row = 0; row < 3; ++ row) {
            for (int col = 0; col < 3; ++ col) {
                value[10 + row * 3 + col] = inertia(row, col);
            }
        }
        return value;
    }
    void pushMeasurement_(
        const WrenchMeasurement& measurement,
        const std::array<double, ParameterSize>& control
    ) {
        for (int i = 0; i < wrench_mhe_generated::N; ++ i) {
            measurementWindow_[static_cast<size_t>(i)] =
                measurementWindow_[static_cast<size_t>(i + 1)];
            parameterWindow_[static_cast<size_t>(i)] =
                parameterWindow_[static_cast<size_t>(i + 1)];
        }
        measurementWindow_[wrench_mhe_generated::N] = makeMeasurement_(measurement);
        parameterWindow_[wrench_mhe_generated::N] = control;
    }
    bool setStageReferences_() {
        std::array<double, wrench_mhe_generated::NY0> first{};
        for (int i = 0; i < MeasurementSize; ++ i) {
            first[i] = measurementWindow_[0][static_cast<size_t>(i)];
        }
        for (int i = 0; i < wrench_mhe_generated::NX; ++ i) {
            first[ArrivalStateOffset + i] = x0Bar_[static_cast<size_t>(i)];
        }
        if (ocp_nlp_cost_model_set(
                capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in,
                0, "yref", first.data()) != 0
            || !updateArrivalWeight_()
            || wrench_mhe_generated::updateParams(capsule_, 0, parameterWindow_[0].data()) != 0) {
            return false;
        }
        std::array<double, wrench_mhe_generated::NY> stage{};
        for (int i = 1; i < wrench_mhe_generated::N; ++ i) {
            for (int j = 0; j < MeasurementSize; ++ j) {
                stage[static_cast<size_t>(j)] =
                    measurementWindow_[static_cast<size_t>(i)][static_cast<size_t>(j)];
            }
            if (ocp_nlp_cost_model_set(
                    capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in,
                    i, "yref", stage.data()) != 0
                || wrench_mhe_generated::updateParams(
                    capsule_, i, parameterWindow_[static_cast<size_t>(i)].data()) != 0) {
                return false;
            }
        }
        std::array<double, wrench_mhe_generated::NYN> terminal{};
        for (int i = 0; i < MeasurementSize; ++ i) {
            terminal[i] =
                measurementWindow_[wrench_mhe_generated::N][static_cast<size_t>(i)];
        }
        if (ocp_nlp_cost_model_set(
                capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in,
                wrench_mhe_generated::N, "yref", terminal.data()) != 0
            || wrench_mhe_generated::updateParams(
                capsule_, wrench_mhe_generated::N,
                parameterWindow_[wrench_mhe_generated::N].data()) != 0) {
            return false;
        }
        return true;
    }
    bool readTrajectory_() {
        ocp_nlp_out_get(
            capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out,
            1, "x", nextState_.data());
        ocp_nlp_out_get(
            capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out,
            wrench_mhe_generated::N, "x", terminalState_.data());
        const auto finite = [](const auto& state) {
            return std::all_of(state.begin(), state.end(),
                [](double value) { return std::isfinite(value); });
        };
        return finite(nextState_) && finite(terminalState_);
    }

    WrenchMheConfig mhe_;
    Vec3d com_;
    Mat3d inertia_;
    double payloadMass_{0.0};
    bool hasModelParameters_{false};
    ArmDynamics armDynamics_;
    wrench_mhe_generated::SolverCapsule* capsule_{nullptr};
    std::array<std::array<double, MeasurementSize>, wrench_mhe_generated::N + 1> measurementWindow_{};
    std::array<std::array<double, ParameterSize>, wrench_mhe_generated::N + 1> parameterWindow_{};
    std::array<double, wrench_mhe_generated::NX> nextState_{};
    std::array<double, wrench_mhe_generated::NX> terminalState_{};
    std::array<double, wrench_mhe_generated::NX> x0Bar_{};
    Eigen::Matrix<double, wrench_mhe_generated::NX, wrench_mhe_generated::NX> covariance_{};
    Eigen::Matrix<double, wrench_mhe_generated::NY0, wrench_mhe_generated::NY0> arrivalWeight_{};
    double timeStep_{0.01};
    bool covarianceInitialized_{false};
    bool arrivalWeightDirty_{true};
    bool hasWindow_{false};
    int consecutiveFailures_{0};
    int lastStatus_{0};
    double solveTimeMs_{0.0};
};

} // arc
