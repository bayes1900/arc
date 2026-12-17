#pragma once

#include <base/iarc.h>
#include <manipulation/core/data.h>
#include <manipulation/wrench/dynamics.h>

#include <acados_solver_ocp_wrench_mhe_88e66494.h>

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>

namespace arc {

namespace wrench_mhe_generated {

using SolverCapsule = ocp_wrench_mhe_88e66494_solver_capsule;

constexpr int NX = OCP_WRENCH_MHE_88E66494_NX;
constexpr int NU = OCP_WRENCH_MHE_88E66494_NU;
constexpr int NP = OCP_WRENCH_MHE_88E66494_NP;
constexpr int NY0 = OCP_WRENCH_MHE_88E66494_NY0;
constexpr int NY = OCP_WRENCH_MHE_88E66494_NY;
constexpr int NYN = OCP_WRENCH_MHE_88E66494_NYN;
constexpr int N = OCP_WRENCH_MHE_88E66494_N;

inline SolverCapsule* createCapsule() {
    return ocp_wrench_mhe_88e66494_acados_create_capsule();
}

inline int createSolver(SolverCapsule* capsule) {
    return ocp_wrench_mhe_88e66494_acados_create(capsule);
}

inline int freeSolver(SolverCapsule* capsule) {
    return ocp_wrench_mhe_88e66494_acados_free(capsule);
}

inline int freeCapsule(SolverCapsule* capsule) {
    return ocp_wrench_mhe_88e66494_acados_free_capsule(capsule);
}

inline int reset(SolverCapsule* capsule) {
    return ocp_wrench_mhe_88e66494_acados_reset(capsule, 1, 1, 1, 1);
}

inline int updateParams(SolverCapsule* capsule, int stage, double* params) {
    return ocp_wrench_mhe_88e66494_acados_update_params(capsule, stage, params, NP);
}

inline int solve(SolverCapsule* capsule) {
    return ocp_wrench_mhe_88e66494_acados_solve(capsule);
}

} // namespace wrench_mhe_generated

struct WrenchMeasurement {
    Vec3d forceWorld{Vec3d::Zero()};
    Vec3d angularVelocity{Vec3d::Zero()};
    Vec4d jointPosition{Vec4d::Zero()};
    Vec4d jointVelocity{Vec4d::Zero()};
    double stamp{0.0};
    bool valid{false};
};

struct WrenchMheParams {
    double maxSolveTimeMs{20.0};
    int maxConsecutiveFailures{5};
    bool covarianceAdaptive{true};
    double initialOmegaVariance{10.0};
    double initialForceVariance{0.02};
    double initialTorqueVariance{10.0};
    double initialJointVariance{1.0};
    double initialJointVelocityVariance{1.0};
    double processOmegaStd{1.0};
    double processForceStd{1.0};
    double processTorqueStd{0.1};
    double processJointStd{0.0};
    double processJointVelocityStd{0.1};
    double measurementForceStd{0.316};
    double measurementOmegaStd{0.316};
    double measurementJointStd{0.1};
    double measurementJointVelocityStd{0.1};
    double arrivalVarianceMin{1e-6};
    double arrivalVarianceMax{1e6};
    Vec3d comOffset{-0.0144, 0.0, -0.0438};
    ArmDynamicsParams armDynamics;
};

class MheWrenchEstimator {
public:
    explicit MheWrenchEstimator(const WrenchMheParams& params = WrenchMheParams())
        : params_(params)
        , armDynamics_(params.armDynamics)
    {}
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
            wrench_mhe_generated::freeCapsule(capsule_);
            capsule_ = nullptr;
            return false;
        }
        std::array<double, wrench_mhe_generated::NY0 * wrench_mhe_generated::NY0> weight{};
        ocp_nlp_cost_model_get(
            capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in,
            0, "W", weight.data());
        for (int i = 0; i < wrench_mhe_generated::NY0; ++ i) {
            for (int j = 0; j < wrench_mhe_generated::NY0; ++ j) {
                arrivalWeight_(i, j) = weight[i + j * wrench_mhe_generated::NY0];
            }
        }
        resetState_();
        hasWindow_ = false;
        consecutiveFailures_ = 0;
        lastStatus_ = 0;
        solveTimeMs_ = 0.0;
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
        hasWindow_ = false;
        consecutiveFailures_ = 0;
        lastStatus_ = 0;
        solveTimeMs_ = 0.0;
    }
    WrenchEstimate update(
        const WrenchMeasurement& measurement,
        const Vec3d& actuatorTorque,
        const Vec4d& jointTorque,
        const Vec3d& gravityBase,
        double dt,
        bool allowCalibration
    ) {
        WrenchEstimate estimate;
        estimate.stamp = measurement.stamp;
        if (capsule_ == nullptr || !measurement.valid || !(dt > 0.0)
            || !measurement.forceWorld.allFinite()
            || !measurement.angularVelocity.allFinite()
            || !measurement.jointPosition.allFinite()
            || !measurement.jointVelocity.allFinite()
            || !actuatorTorque.allFinite()
            || !jointTorque.allFinite() || !gravityBase.allFinite()) {
            ++ consecutiveFailures_;
            return estimate;
        }
        const Vec4d jointAcceleration = armDynamics_.jointAcceleration(
            measurement.jointPosition, measurement.jointVelocity, jointTorque, gravityBase);
        const Eigen::Matrix<double, 6, 1> reaction = armDynamics_.reactionWrench(
            measurement.jointPosition, measurement.jointVelocity, jointAcceleration, gravityBase);
        if (!jointAcceleration.allFinite() || !reaction.allFinite()) {
            ++ consecutiveFailures_;
            return estimate;
        }
        const Vec3d armTorque = reaction.tail<3>() - params_.comOffset.cross(reaction.head<3>());
        const std::array<double, 10> control =
            makeControl_(actuatorTorque, armTorque, jointAcceleration);
        if (!hasWindow_) {
            initializeWindow_(measurement, control);
        }
        pushMeasurement_(measurement, control);
        predictCovariance_(dt);
        setStageReferences_();
        const auto start = std::chrono::steady_clock::now();
        lastStatus_ = wrench_mhe_generated::solve(capsule_);
        const auto end = std::chrono::steady_clock::now();
        solveTimeMs_ = std::chrono::duration<double, std::milli>(end - start).count();
        updateCovariance_(measurement);
        if (lastStatus_ != 0) {
            ++ consecutiveFailures_;
            return estimate;
        }
        consecutiveFailures_ = 0;
        readTrajectory_();
        const std::array<double, wrench_mhe_generated::NX>& terminal =
            xTrajectory_[wrench_mhe_generated::N];
        estimate.forceWorld = Vec3d(terminal[3], terminal[4], terminal[5]);
        estimate.torqueBody = Vec3d(terminal[6], terminal[7], terminal[8]);
        estimate.valid = true;
        x0Bar_ = xTrajectory_[1];
        return estimate;
    }
    bool initialized() const {
        return capsule_ != nullptr;
    }
    bool healthy() const {
        return consecutiveFailures_ < params_.maxConsecutiveFailures;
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
    const WrenchMheParams& params() const {
        return params_;
    }
    const Eigen::Matrix<double, wrench_mhe_generated::NX, wrench_mhe_generated::NX>& covariance() const {
        return covariance_;
    }
    void setParams(const WrenchMheParams& params) {
        params_ = params;
        armDynamics_.setParams(params.armDynamics);
    }
private:
    void resetState_() {
        for (auto& value : measurementWindow_) {
            value.fill(0.0);
        }
        for (auto& value : controlWindow_) {
            value.fill(0.0);
        }
        for (auto& value : xTrajectory_) {
            value.fill(0.0);
        }
        x0Bar_.fill(0.0);
        covariance_.setZero();
        covarianceInitialized_ = false;
    }
    void initializeWindow_(
        const WrenchMeasurement& measurement,
        const std::array<double, 10>& control
    ) {
        for (auto& value : measurementWindow_) {
            value = makeMeasurement_(measurement);
        }
        for (auto& value : controlWindow_) {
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
            covariance_(i, i) = params_.initialOmegaVariance;
            covariance_(3 + i, 3 + i) = params_.initialForceVariance;
            covariance_(6 + i, 6 + i) = params_.initialTorqueVariance;
        }
        for (int i = 0; i < 4; ++ i) {
            covariance_(9 + i, 9 + i) = params_.initialJointVariance;
            covariance_(13 + i, 13 + i) = params_.initialJointVelocityVariance;
        }
        covarianceInitialized_ = true;
    }
    void predictCovariance_(double dt) {
        if (!params_.covarianceAdaptive || !covarianceInitialized_) {
            return;
        }
        Eigen::Matrix<double, wrench_mhe_generated::NX, wrench_mhe_generated::NX> transition =
            Eigen::Matrix<double, wrench_mhe_generated::NX, wrench_mhe_generated::NX>::Identity();
        for (int i = 0; i < 4; ++ i) {
            transition(9 + i, 13 + i) = dt;
        }
        Eigen::Matrix<double, wrench_mhe_generated::NX, wrench_mhe_generated::NX> process =
            Eigen::Matrix<double, wrench_mhe_generated::NX, wrench_mhe_generated::NX>::Zero();
        const double omegaVariance = params_.processOmegaStd * params_.processOmegaStd * dt;
        const double forceVariance = params_.processForceStd * params_.processForceStd * dt;
        const double torqueVariance = params_.processTorqueStd * params_.processTorqueStd * dt;
        const double jointVariance = params_.processJointStd * params_.processJointStd * dt;
        const double jointVelocityVariance = params_.processJointVelocityStd * params_.processJointVelocityStd * dt;
        for (int i = 0; i < 3; ++ i) {
            process(i, i) = omegaVariance;
            process(3 + i, 3 + i) = forceVariance;
            process(6 + i, 6 + i) = torqueVariance;
            process(9 + i, 9 + i) = jointVariance;
            process(13 + i, 13 + i) = jointVelocityVariance;
        }
        covariance_ = transition * covariance_ * transition.transpose() + process;
    }
    void updateCovariance_(const WrenchMeasurement& measurement) {
        if (!params_.covarianceAdaptive || !covarianceInitialized_) {
            return;
        }
        constexpr int NY = 14;
        Eigen::Matrix<double, NY, wrench_mhe_generated::NX> observation =
            Eigen::Matrix<double, NY, wrench_mhe_generated::NX>::Zero();
        Eigen::Matrix<double, NY, NY> noise = Eigen::Matrix<double, NY, NY>::Zero();
        for (int i = 0; i < 3; ++ i) {
            observation(i, 3 + i) = 1.0;
            observation(3 + i, i) = 1.0;
            noise(i, i) = params_.measurementForceStd * params_.measurementForceStd;
            noise(3 + i, 3 + i) = params_.measurementOmegaStd * params_.measurementOmegaStd;
        }
        for (int i = 0; i < 4; ++ i) {
            observation(6 + i, 9 + i) = 1.0;
            observation(10 + i, 13 + i) = 1.0;
            noise(6 + i, 6 + i) = params_.measurementJointStd * params_.measurementJointStd;
            noise(10 + i, 10 + i) = params_.measurementJointVelocityStd * params_.measurementJointVelocityStd;
        }
        const Eigen::Matrix<double, NY, NY> innovation =
            observation * covariance_ * observation.transpose() + noise;
        const Eigen::Matrix<double, wrench_mhe_generated::NX, NY> gain =
            covariance_ * observation.transpose() * innovation.inverse();
        const Eigen::Matrix<double, wrench_mhe_generated::NX, wrench_mhe_generated::NX> identity =
            Eigen::Matrix<double, wrench_mhe_generated::NX, wrench_mhe_generated::NX>::Identity();
        const Eigen::Matrix<double, wrench_mhe_generated::NX, wrench_mhe_generated::NX> correction =
            identity - gain * observation;
        covariance_ = correction * covariance_ * correction.transpose()
            + gain * noise * gain.transpose();
    }
    void updateArrivalWeight_() {
        if (!params_.covarianceAdaptive || !covarianceInitialized_) {
            return;
        }
        constexpr int NX = wrench_mhe_generated::NX;
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, NX, NX>> solver(covariance_);
        if (solver.info() != Eigen::Success) {
            return;
        }
        Eigen::Matrix<double, NX, 1> variance = solver.eigenvalues();
        for (int i = 0; i < NX; ++ i) {
            variance[i] = std::clamp(variance[i], params_.arrivalVarianceMin, params_.arrivalVarianceMax);
        }
        Eigen::Matrix<double, NX, NX> weight =
            solver.eigenvectors() * variance.cwiseInverse().asDiagonal() * solver.eigenvectors().transpose();
        weight = 0.5 * (weight + weight.transpose());
        for (int i = 0; i < NX; ++ i) {
            for (int j = 0; j < NX; ++ j) {
                arrivalWeight_(20 + i, 20 + j) = weight(i, j);
            }
        }
        ocp_nlp_cost_model_set(
            capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in,
            0, "W", arrivalWeight_.data());
    }
    static std::array<double, 14> makeMeasurement_(const WrenchMeasurement& measurement) {
        std::array<double, 14> value;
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
    static std::array<double, 10> makeControl_(
        const Vec3d& actuatorTorque,
        const Vec3d& armTorque,
        const Vec4d& jointAcceleration
    ) {
        std::array<double, 10> value;
        value.fill(0.0);
        for (int i = 0; i < 3; ++ i) {
            value[i] = actuatorTorque[i];
            value[3 + i] = armTorque[i];
        }
        for (int i = 0; i < 4; ++ i) {
            value[6 + i] = jointAcceleration[i];
        }
        return value;
    }
    void pushMeasurement_(
        const WrenchMeasurement& measurement,
        const std::array<double, 10>& control
    ) {
        for (int i = 0; i < wrench_mhe_generated::N; ++ i) {
            measurementWindow_[i] = measurementWindow_[i + 1];
            controlWindow_[i] = controlWindow_[i + 1];
        }
        measurementWindow_[wrench_mhe_generated::N] = makeMeasurement_(measurement);
        controlWindow_[wrench_mhe_generated::N] = control;
    }
    void setStageReferences_() {
        std::array<double, wrench_mhe_generated::NY0> first{};
        for (int i = 0; i < 14; ++ i) {
            first[i] = measurementWindow_[0][i];
        }
        for (int i = 0; i < wrench_mhe_generated::NX; ++ i) {
            first[20 + i] = x0Bar_[i];
        }
        ocp_nlp_cost_model_set(
            capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in,
            0, "yref", first.data());
        updateArrivalWeight_();
        wrench_mhe_generated::updateParams(capsule_, 0, controlWindow_[0].data());
        std::array<double, wrench_mhe_generated::NY> stage{};
        for (int i = 1; i < wrench_mhe_generated::N; ++ i) {
            for (int j = 0; j < 14; ++ j) {
                stage[j] = measurementWindow_[i][j];
            }
            ocp_nlp_cost_model_set(
                capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in,
                i, "yref", stage.data());
            wrench_mhe_generated::updateParams(capsule_, i, controlWindow_[i].data());
        }
        std::array<double, wrench_mhe_generated::NYN> terminal{};
        for (int i = 0; i < 14; ++ i) {
            terminal[i] = measurementWindow_[wrench_mhe_generated::N][i];
        }
        ocp_nlp_cost_model_set(
            capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_in,
            wrench_mhe_generated::N, "yref", terminal.data());
        wrench_mhe_generated::updateParams(
            capsule_, wrench_mhe_generated::N,
            controlWindow_[wrench_mhe_generated::N].data());
    }
    void readTrajectory_() {
        for (int stage = 0; stage <= wrench_mhe_generated::N; ++ stage) {
            ocp_nlp_out_get(
                capsule_->nlp_config, capsule_->nlp_dims, capsule_->nlp_out,
                stage, "x", xTrajectory_[stage].data());
        }
    }
    WrenchMheParams params_;
    ArmDynamics armDynamics_;
    wrench_mhe_generated::SolverCapsule* capsule_{nullptr};
    std::array<std::array<double, 14>, wrench_mhe_generated::N + 1> measurementWindow_{};
    std::array<std::array<double, 10>, wrench_mhe_generated::N + 1> controlWindow_{};
    std::array<std::array<double, wrench_mhe_generated::NX>, wrench_mhe_generated::N + 1> xTrajectory_{};
    std::array<double, wrench_mhe_generated::NX> x0Bar_{};
    Eigen::Matrix<double, wrench_mhe_generated::NX, wrench_mhe_generated::NX> covariance_{};
    Eigen::Matrix<double, wrench_mhe_generated::NY0, wrench_mhe_generated::NY0> arrivalWeight_{};
    bool covarianceInitialized_{false};
    bool hasWindow_{false};
    int consecutiveFailures_{0};
    int lastStatus_{0};
    double solveTimeMs_{0.0};
};

} // namespace arc