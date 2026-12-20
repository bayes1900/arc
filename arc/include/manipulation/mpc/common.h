#pragma once

#include <base/iarc.h>
#include <manipulation/config/manipulation.h>
#include <manipulation/core/data.h>
#include <manipulation/core/robotmodel.h>
#include <manipulation/mpc/backend.h>
#include <manipulation/mpc/modelparams.h>

namespace arc {

class MpcCommon {
public:
    static constexpr double DISTURBANCE_FORCE_LIMIT = 100.0;
    static constexpr double DISTURBANCE_TORQUE_LIMIT = 20.0;

    static double filterAlpha(double gain, double controlDt, double dt) {
        if (!std::isfinite(controlDt) || !(controlDt > 0.0)) {
            return 1.0;
        }
        if (!std::isfinite(dt) || !(dt > 0.0)) {
            dt = controlDt;
        }
        if (gain <= 0.0 || gain >= 1.0) {
            return 1.0;
        }
        const double timeConstant = -controlDt / std::log(1.0 - gain);
        const double alpha = 1.0 - std::exp(-dt / timeConstant);
        return std::isfinite(alpha) ? std::clamp(alpha, 0.0, 1.0) : 1.0;
    }
    static Eigen::Quaterniond normalizedQuaternion(const Eigen::Quaterniond& input) {
        Eigen::Quaterniond result = input;
        if (!result.coeffs().allFinite()) {
            return Eigen::Quaterniond::Identity();
        }
        const double norm = result.norm();
        if (!std::isfinite(norm) || norm < 1e-4) {
            return Eigen::Quaterniond::Identity();
        }
        result.coeffs() /= norm;
        if (result.w() < 0.0) {
            result.coeffs() *= -1.0;
        }
        return result;
    }
    template <typename ReadStep>
    static void fillTiming(
        int stages,
        double fallbackDt,
        ReadStep readStep,
        std::array<double, kMpcHorizon + 1>& nodeTimes,
        double* timeSteps=nullptr
    ) {
        nodeTimes.fill(0.0);
        for (int stage = 0; stage < stages; ++ stage) {
            double timeStep = 0.0;
            readStep(stage, timeStep);
            if (!std::isfinite(timeStep) || !(timeStep > 0.0)) {
                timeStep = fallbackDt;
            }
            if (timeSteps != nullptr) {
                timeSteps[stage] = timeStep;
            }
            nodeTimes[stage + 1] = nodeTimes[stage] + timeStep;
        }
    }
};

class BasePosePredictionCache {
public:
    BasePosePredictionCache() {
        reset();
    }
    void reset() {
        valid_ = false;
    }
    template <typename StateTrajectory>
    void capture(const StateTrajectory& trajectory) {
        for (int stage = 0; stage <= kMpcHorizon; ++ stage) {
            const auto& state = trajectory[stage];
            positions_[stage] = Vec3d(
                state[mpc_layout::STATE_POS],
                state[mpc_layout::STATE_POS + 1],
                state[mpc_layout::STATE_POS + 2]
            );
            orientations_[stage] = MpcCommon::normalizedQuaternion(Eigen::Quaterniond(
                state[mpc_layout::STATE_QUAT],
                state[mpc_layout::STATE_QUAT + 1],
                state[mpc_layout::STATE_QUAT + 2],
                state[mpc_layout::STATE_QUAT + 3]
            ));
        }
        valid_ = true;
    }
    bool sample(
        double elapsed,
        const std::array<double, kMpcHorizon + 1>& nodeTimes,
        Vec3d& position,
        Eigen::Quaterniond& orientation
    ) const {
        if (!valid_ || !(elapsed >= 0.0) || !std::isfinite(elapsed) || !(elapsed <= nodeTimes[kMpcHorizon])) {
            return false;
        }
        int stage = 0;
        while (stage < kMpcHorizon && elapsed > nodeTimes[stage + 1]) {
            ++ stage;
        }
        const double span = nodeTimes[stage + 1] - nodeTimes[stage];
        const double fraction = span > 1e-9 ? std::clamp((elapsed - nodeTimes[stage]) / span, 0.0, 1.0) : 0.0;
        position = (1.0 - fraction) * positions_[stage] + fraction * positions_[stage + 1];
        orientation = orientations_[stage].slerp(fraction, orientations_[stage + 1]);
        return true;
    }

private:
    bool valid_{false};
    std::array<Vec3d, kMpcHorizon + 1> positions_{};
    std::array<Eigen::Quaterniond, kMpcHorizon + 1> orientations_{};
};


template <typename Api>
class MpcBackendBase : public MpcSolver {
public:
    MpcBackendBase(const ManipulationConfig& config, const RobotModel* sharedModel=nullptr)
        : config_(config)
        , ownedRobotModel_(sharedModel == nullptr
            ? std::make_unique<RobotModel>(config.robot.descriptionFile)
            : nullptr)
        , robotModel_(sharedModel == nullptr ? *ownedRobotModel_ : *sharedModel)
        , controlDt_(1.0 / config.run.controlRate)
        , measuredDt_(controlDt_)
        , gravity_(config.robot.gravity)
        , mass_(robotModel_.totalMass())
        , inertia_(Mat3d::Identity())
        , com_(Vec3d::Zero())
        , comVelocityBody_(Vec3d::Zero())
        , comJacobian_(Eigen::Matrix<double, 3, 4>::Zero())
        , previousOrientation_(Eigen::Quaterniond::Identity())
        , hasPreviousOrientation_(false)
        , fExtW_(Vec3d::Zero())
        , tauExt_(Vec3d::Zero())
        , modelErrorForce_(Vec3d::Zero())
        , modelErrorTorque_(Vec3d::Zero())
        , armTorque_(Vec3d::Zero())
        , capsule_(nullptr)
        , uPrev_{}
        , lastStatus_(0)
        , solveTimeMs_(0.0)
        , hasLastCommand_(false)
    {
        if (urdfFingerprint_(config.robot.descriptionFile) != Api::URDF_FINGERPRINT) {
            throw std::runtime_error("MPC generated model does not match robot.description_file");
        }
        const WholeBodyParameters home = robotModel_.wholeBodyParameters(
            config.robot.arm.homeJoint, 0.0);
        com_ = home.com;
        inertia_ = home.inertia;
        uPrev_.fill(0.0);
        nodeTimes_.fill(0.0);
        timeSteps_.fill(0.0);
    }
    ~MpcBackendBase() override {
        free();
    }
    MpcBackendBase(const MpcBackendBase&) = delete;
    MpcBackendBase& operator=(const MpcBackendBase&) = delete;

    bool initialize() override {
        if (capsule_ != nullptr) {
            return true;
        }
        capsule_ = Api::createCapsule();
        if (capsule_ == nullptr) {
            return false;
        }
        if (Api::createSolver(capsule_) != 0) {
            Api::freeSolver(capsule_);
            Api::freeCapsule(capsule_);
            capsule_ = nullptr;
            return false;
        }
        resetFields_();
        initializeTiming_();
        onInitialize_();
        applyConstraintBounds_();
        return true;
    }
    void free() {
        if (capsule_ != nullptr) {
            Api::freeSolver(capsule_);
            Api::freeCapsule(capsule_);
            capsule_ = nullptr;
        }
    }
    void reset() override {
        if (capsule_ != nullptr) {
            Api::reset(capsule_);
        }
        resetFields_();
        onReset_();
        applyConstraintBounds_();
    }
    void setModelParameters(double mass, const Vec3d& com, const Mat3d& inertia) override {
        if (!std::isfinite(mass) || !(mass > 0.0) || !com.allFinite()
            || !misc::isSymmetricPositiveDefinite(inertia)) {
            return;
        }
        mass_ = mass;
        com_ = com;
        inertia_ = inertia;
    }
    void setComVelocityBody(const Vec3d& velocityBody) override {
        if (velocityBody.allFinite()) {
            comVelocityBody_ = velocityBody;
        }
    }
    void setComJacobian(const Eigen::Matrix<double, 3, 4>& jacobian) override {
        if (jacobian.allFinite()) {
            comJacobian_ = jacobian;
        }
    }
    void setMeasuredDt(double dt) override {
        measuredDt_ = std::isfinite(dt) && dt > 0.0 ? dt : controlDt_;
    }
    void setDisturbanceEstimate(const WrenchEstimate& estimate) override {
        if (estimate.valid && estimate.forceWorld.allFinite() && estimate.torqueBody.allFinite()) {
            fExtW_ = estimate.forceWorld.cwiseMax(Vec3d::Constant(-MpcCommon::DISTURBANCE_FORCE_LIMIT))
                .cwiseMin(Vec3d::Constant(MpcCommon::DISTURBANCE_FORCE_LIMIT));
            tauExt_ = estimate.torqueBody.cwiseMax(Vec3d::Constant(-MpcCommon::DISTURBANCE_TORQUE_LIMIT))
                .cwiseMin(Vec3d::Constant(MpcCommon::DISTURBANCE_TORQUE_LIMIT));
        } else {
            fExtW_.setZero();
            tauExt_.setZero();
        }
    }
    void setModelErrorWrench(const Vec3d& forceWorld, const Vec3d& torqueBody) override {
        modelErrorForce_ = forceWorld.allFinite() ? forceWorld : Vec3d::Zero();
        modelErrorTorque_ = torqueBody.allFinite() ? torqueBody : Vec3d::Zero();
    }
    void setArmReactionTorque(const Vec3d& torque) override {
        armTorque_ = torque.allFinite() ? torque : Vec3d::Zero();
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
    const std::array<double, kMpcHorizon + 1>& nodeTimes() const override {
        return nodeTimes_;
    }
    bool samplePredictedComPose(
        double elapsed,
        Vec3d& position,
        Eigen::Quaterniond& orientation
    ) const override {
        return prediction_.sample(elapsed, nodeTimes_, position, orientation);
    }

protected:
    static std::string urdfFingerprint_(const std::string& path) {
        std::ifstream stream(path, std::ios::binary);
        if (!stream.is_open()) {
            throw std::runtime_error("unable to read robot.description_file: " + path);
        }
        uint64_t hash = 14695981039346656037ULL;
        char byte = 0;
        while (stream.get(byte)) {
            hash ^= static_cast<uint8_t>(byte);
            hash *= 1099511628211ULL;
        }
        std::ostringstream out;
        out << std::hex << std::setw(16) << std::setfill('0') << hash;
        return out.str();
    }
    void resetCommonFields_() {
        measuredDt_ = controlDt_;
        uPrev_.fill(0.0);
        hasLastCommand_ = false;
        lastStatus_ = 0;
        solveTimeMs_ = 0.0;
        prediction_.reset();
        comVelocityBody_.setZero();
        comJacobian_.setZero();
        hasPreviousOrientation_ = false;
        previousOrientation_ = Eigen::Quaterniond::Identity();
        armTorque_.setZero();
        fExtW_.setZero();
        tauExt_.setZero();
        modelErrorForce_.setZero();
        modelErrorTorque_.setZero();
    }
    void initializeTiming_() {
        double* steps = timeSteps_.data();
        MpcCommon::fillTiming(
            Api::N,
            controlDt_,
            [this](int stage, double& ts) {
                ocp_nlp_in_get(capsule_->nlp_config, capsule_->nlp_dims,
                    capsule_->nlp_in, stage, "Ts", &ts);
            },
            nodeTimes_,
            steps);
    }
    double actuatorAlpha_(double dt) const {
        const double tau = std::max(1e-4,
            config_.mpc.actuatorTimeConstant + config_.mpc.actuationLatency);
        const double step = std::isfinite(dt) && dt > 0.0 ? dt : controlDt_;
        return 1.0 - std::exp(-step / tau);
    }
    std::array<double, Api::NX> makeCommonState_(const UamState& state) {
        std::array<double, Api::NX> x{};
        Eigen::Quaterniond orientation = MpcCommon::normalizedQuaternion(state.orientation);
        if (hasPreviousOrientation_ && orientation.dot(previousOrientation_) < 0.0) {
            orientation.coeffs() *= -1.0;
        }
        previousOrientation_ = orientation;
        hasPreviousOrientation_ = true;
        const Vec3d comWorld = state.position + orientation * com_;
        const Vec3d comVelocityWorld = state.velocity
            + orientation * (state.angularVelocity.cross(com_) + comVelocityBody_);
        for (int i = 0; i < 3; ++ i) {
            x[mpc_layout::STATE_POS + i] = comWorld[i];
            x[mpc_layout::STATE_VEL + i] = comVelocityWorld[i];
            x[mpc_layout::STATE_OMEGA + i] = state.angularVelocity[i];
            x[mpc_layout::STATE_FDS + i] = fExtW_[i];
            x[mpc_layout::STATE_TDS + i] = tauExt_[i];
        }
        x[mpc_layout::STATE_QUAT + 0] = orientation.w();
        x[mpc_layout::STATE_QUAT + 1] = orientation.x();
        x[mpc_layout::STATE_QUAT + 2] = orientation.y();
        x[mpc_layout::STATE_QUAT + 3] = orientation.z();
        for (int i = 0; i < 4; ++ i) {
            x[mpc_layout::STATE_JOINT + i] = state.jointPosition[i];
            x[mpc_layout::STATE_JOINT_VEL + i] = state.jointVelocity[i];
        }
        return x;
    }
    std::array<double, Api::NP> makeParams_(const MpcReference& reference) const {
        std::array<double, Api::NP> params{};
        const Eigen::Quaterniond eeOrientation = MpcCommon::normalizedQuaternion(reference.eePose.orientation);
        const Eigen::Quaterniond baseOrientation = MpcCommon::normalizedQuaternion(reference.baseOrientation);
        const Vec3d basePosRef = reference.basePosition + baseOrientation * com_;
        const Vec3d baseVelRef = reference.baseVelocity
            + baseOrientation * reference.baseAngularVelocity.cross(com_);
        for (int i = 0; i < 3; ++ i) {
            params[mpc_layout::EE_POS_REF + i] = reference.eePose.position[i];
            params[mpc_layout::EE_VEL_REF + i] = reference.eeVelocity[i];
            params[mpc_layout::BASE_POS_REF + i] = basePosRef[i];
            params[mpc_layout::BASE_VEL_REF + i] = baseVelRef[i];
            params[mpc_layout::BASE_OMEGA_REF + i] = reference.baseAngularVelocity[i];
            params[mpc_layout::COM + i] = com_[i];
            params[mpc_layout::GRAVITY + i] = gravity_[i];
            params[mpc_layout::FDP_W + i] = modelErrorForce_[i];
            params[mpc_layout::TAU_DP_B + i] = modelErrorTorque_[i];
            params[mpc_layout::ARM_TORQUE_EXT + i] = armTorque_[i];
        }
        for (int col = 0; col < 4; ++ col) {
            for (int row = 0; row < 3; ++ row) {
                params[mpc_layout::COM_JACOBIAN + col * 3 + row] = comJacobian_(row, col);
            }
        }
        params[mpc_layout::EE_QUAT_REF + 0] = eeOrientation.w();
        params[mpc_layout::EE_QUAT_REF + 1] = eeOrientation.x();
        params[mpc_layout::EE_QUAT_REF + 2] = eeOrientation.y();
        params[mpc_layout::EE_QUAT_REF + 3] = eeOrientation.z();
        params[mpc_layout::BASE_QUAT_REF + 0] = baseOrientation.w();
        params[mpc_layout::BASE_QUAT_REF + 1] = baseOrientation.x();
        params[mpc_layout::BASE_QUAT_REF + 2] = baseOrientation.y();
        params[mpc_layout::BASE_QUAT_REF + 3] = baseOrientation.z();
        for (int i = 0; i < 4; ++ i) {
            params[mpc_layout::JOINT_REF + i] = reference.joint[i];
            params[mpc_layout::JOINT_KP + i] = config_.robot.arm.jointKp[i];
            params[mpc_layout::JOINT_KD + i] = config_.robot.arm.jointKd[i];
        }
        params[mpc_layout::MASS] = mass_;
        for (int row = 0; row < 3; ++ row) {
            for (int col = 0; col < 3; ++ col) {
                params[mpc_layout::INERTIA + row * 3 + col] = inertia_(row, col);
            }
        }
        params[mpc_layout::ACTUATOR_TIME_CONSTANT] =
            std::max(1e-4, config_.mpc.actuatorTimeConstant + config_.mpc.actuationLatency);
        for (int i = 0; i < Api::NU; ++ i) {
            params[mpc_layout::U_PREV + i] = uPrev_[i];
        }
        return params;
    }
    void updateStageParameters_(const MpcReferenceSequence& sequence) {
        for (int stage = 0; stage <= Api::N; ++ stage) {
            auto params = makeParams_(sequence[static_cast<size_t>(stage)]);
            Api::updateParams(capsule_, stage, params.data());
        }
    }
    int solveCapsule_() {
        return Api::solve(capsule_);
    }
    template <std::size_t Count>
    void filterControl_(std::array<double, Count>& control, double dt) const {
        if (!hasLastCommand_) {
            return;
        }
        const double alpha = MpcCommon::filterAlpha(
            config_.mpc.outputFilterGain, controlDt_, dt);
        for (size_t i = 0; i < Count; ++ i) {
            control[i] = alpha * control[i] + (1.0 - alpha) * uPrev_[i];
        }
    }
    Vec4d clampArmCommand_(const Vec4d& command) const {
        return command.cwiseMax(robotModel_.jointMin()).cwiseMin(robotModel_.jointMax());
    }
    template <typename Backend>
    bool solveFlow_(
        const UamState& state,
        const MpcReferenceSequence& sequence,
        WrenchCommand& command,
        bool commit
    ) {
        if (capsule_ == nullptr) {
            return false;
        }
        Backend& backend = static_cast<Backend&>(*this);
        backend.prepareSolve_(state);
        auto x0 = backend.makeState_(state);
        ocp_nlp_constraints_model_set(capsule_->nlp_config, capsule_->nlp_dims,
            capsule_->nlp_in, capsule_->nlp_out, 0, "lbx", x0.data());
        ocp_nlp_constraints_model_set(capsule_->nlp_config, capsule_->nlp_dims,
            capsule_->nlp_in, capsule_->nlp_out, 0, "ubx", x0.data());
        ocp_nlp_out_set(capsule_->nlp_config, capsule_->nlp_dims,
            capsule_->nlp_out, capsule_->nlp_in, 0, "x", x0.data());
        backend.prepareGuess_(state, x0);
        backend.beforeSolve_();
        updateStageParameters_(sequence);
        const auto start = std::chrono::steady_clock::now();
        const int solveStatus = solveCapsule_();
        const auto end = std::chrono::steady_clock::now();
        const double solveMs = std::chrono::duration<double, std::milli>(end - start).count();
        lastStatus_ = solveStatus;
        solveTimeMs_ = commit ? solveMs : 0.0;
        if (solveStatus != 0) {
            backend.onSolveFailure_(commit);
            return false;
        }
        backend.onSolveSuccess_(commit);
        for (int stage = 0; stage <= Api::N; ++ stage) {
            ocp_nlp_out_get(capsule_->nlp_config, capsule_->nlp_dims,
                capsule_->nlp_out, stage, "x",
                stateTrajectory_[static_cast<size_t>(stage)].data());
        }
        if (!commit) {
            return true;
        }
        prediction_.capture(stateTrajectory_);
        std::array<double, Api::NU> uCommand{};
        ocp_nlp_out_get(capsule_->nlp_config, capsule_->nlp_dims,
            capsule_->nlp_out, 0, "u", uCommand.data());
        backend.commitOutput_(state, measuredDt_, uCommand, command);
        return true;
    }
    void writeStateGuess_(int stage, double* state) {
        ocp_nlp_out_set(capsule_->nlp_config, capsule_->nlp_dims,
            capsule_->nlp_out, capsule_->nlp_in, stage, "x", state);
    }
    void writeControlGuess_(int stage, double* control) {
        ocp_nlp_out_set(capsule_->nlp_config, capsule_->nlp_dims,
            capsule_->nlp_out, capsule_->nlp_in, stage, "u", control);
    }
    template <int ArmOffset>
    Vec4d applyFilteredControl_(
        std::array<double, Api::NU>& uCommand,
        double dt
    ) {
        filterControl_(uCommand, dt);
        Vec4d armCommand;
        for (int i = 0; i < 4; ++ i) {
            armCommand[i] = uCommand[ArmOffset + i];
        }
        armCommand = clampArmCommand_(armCommand);
        for (int i = 0; i < ArmOffset; ++ i) {
            uPrev_[static_cast<size_t>(i)] = uCommand[static_cast<size_t>(i)];
        }
        for (int i = 0; i < 4; ++ i) {
            uPrev_[static_cast<size_t>(ArmOffset + i)] = armCommand[i];
        }
        hasLastCommand_ = true;
        return armCommand;
    }
    void applyInputBounds_(
        std::array<double, Api::NU>& lbu,
        std::array<double, Api::NU>& ubu
    ) {
        for (int stage = 0; stage < Api::N; ++ stage) {
            ocp_nlp_constraints_model_set(capsule_->nlp_config, capsule_->nlp_dims,
                capsule_->nlp_in, capsule_->nlp_out, stage, "lbu", lbu.data());
            ocp_nlp_constraints_model_set(capsule_->nlp_config, capsule_->nlp_dims,
                capsule_->nlp_in, capsule_->nlp_out, stage, "ubu", ubu.data());
        }
    }
    void readStateBounds_(
        std::array<double, Api::NX>& lbx,
        std::array<double, Api::NX>& ubx
    ) {
        ocp_nlp_constraints_model_get(capsule_->nlp_config, capsule_->nlp_dims,
            capsule_->nlp_in, 1, "lbx", lbx.data());
        ocp_nlp_constraints_model_get(capsule_->nlp_config, capsule_->nlp_dims,
            capsule_->nlp_in, 1, "ubx", ubx.data());
    }
    void setCommonStateBounds_(
        std::array<double, Api::NX>& lbx,
        std::array<double, Api::NX>& ubx,
        const Vec4d& jointMin,
        const Vec4d& jointMax
    ) const {
        const MpcConstraintConfig& constraints = config_.mpc.constraints;
        for (int i = 0; i < 3; ++ i) {
            lbx[mpc_layout::STATE_VEL + i] = -constraints.maxLinearVelocity;
            ubx[mpc_layout::STATE_VEL + i] = constraints.maxLinearVelocity;
            lbx[mpc_layout::STATE_OMEGA + i] = -constraints.maxAngularVelocity;
            ubx[mpc_layout::STATE_OMEGA + i] = constraints.maxAngularVelocity;
        }
        for (int i = 0; i < 4; ++ i) {
            lbx[mpc_layout::STATE_JOINT + i] = jointMin[i];
            ubx[mpc_layout::STATE_JOINT + i] = jointMax[i];
            lbx[mpc_layout::STATE_JOINT_VEL + i] = -constraints.maxJointVelocity;
            ubx[mpc_layout::STATE_JOINT_VEL + i] = constraints.maxJointVelocity;
        }
    }
    void applyStateBounds_(
        std::array<double, Api::NX>& lbx,
        std::array<double, Api::NX>& ubx
    ) {
        for (int stage = 1; stage < Api::N; ++ stage) {
            ocp_nlp_constraints_model_set(capsule_->nlp_config, capsule_->nlp_dims,
                capsule_->nlp_in, capsule_->nlp_out, stage, "lbx", lbx.data());
            ocp_nlp_constraints_model_set(capsule_->nlp_config, capsule_->nlp_dims,
                capsule_->nlp_in, capsule_->nlp_out, stage, "ubx", ubx.data());
        }
    }
    virtual void resetFields_() = 0;
    virtual void applyConstraintBounds_() = 0;
    virtual void onInitialize_() {}
    virtual void onReset_() {}

protected:
    ManipulationConfig config_;
    std::unique_ptr<RobotModel> ownedRobotModel_;
    const RobotModel& robotModel_;
    double controlDt_;
    double measuredDt_;
    Vec3d gravity_;
    double mass_;
    Mat3d inertia_;
    Vec3d com_;
    Vec3d comVelocityBody_;
    Eigen::Matrix<double, 3, 4> comJacobian_;
    Eigen::Quaterniond previousOrientation_;
    bool hasPreviousOrientation_;
    Vec3d fExtW_;
    Vec3d tauExt_;
    Vec3d modelErrorForce_;
    Vec3d modelErrorTorque_;
    Vec3d armTorque_;
    typename Api::SolverCapsule* capsule_;
    std::array<double, Api::NU> uPrev_;
    BasePosePredictionCache prediction_;
    std::array<std::array<double, Api::NX>, Api::N + 1> stateTrajectory_{};
    std::array<double, Api::N> timeSteps_;
    std::array<double, kMpcHorizon + 1> nodeTimes_;
    int lastStatus_;
    double solveTimeMs_;
    bool hasLastCommand_;
};

} // arc
