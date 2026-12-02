#pragma once

#include <base/iarc.h>
#include <grasp/control/attitudecontroller.h>
#include <grasp/control/disturbanceobserver.h>
#include <grasp/mpc/eemodel.h>
#include <grasp/mpc/fullyact.h>
#include <grasp/mpc/underact.h>
#include <grasp/mpc/mpcbackend.h>
#include <grasp/control/pbvs.h>
#include <grasp/perception/targettracker.h>

namespace arc {

struct GraspControllerConfig {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    GraspParams grasp;
    PbvsParams pbvs;
    TargetTrackerParams tracker;
    FullyActOptions fullyAct;
    double mass{4.3};
    Vec3d gravity{0.0, 0.0, -9.81};
    Vec3d baseOffset{0.0, 0.0, 0.0};
    Vec3d hoverHome{0.0, 0.0, 0.0};
    bool hoverHomeEnabled{false};
    double minBaseHeight{0.3};
    Eigen::Isometry3d graspOffset{Eigen::Isometry3d::Identity()};
    bool preGrasp{true};
    MpcBackendKind mpcBackend{MpcBackendKind::FullyAct};
    UnderactOptions underact;
    double hoverPositionGain{4.0};
    double hoverVelocityGain{2.0};
    double hoverMaxAcceleration{6.0};
    double hoverThrustScale{1.0};
    Vec3d torqueBias{0.0, 0.0, 0.0};
    Vec4d jointBias{Vec4d::Zero()};
    double approachPositionTolerance{0.06};
    double approachRotationTolerance{0.2};
    double jointSpeedScale{1.0};
    double tipFeedbackGain{0.0};
    double tipFeedbackLimit{0.02};
    double tipFeedbackSlew{0.02};
    double tipFeedbackIntegralGain{0.0};
    double tipMeasurementTimeout{0.15};
    double basePositionGain{0.0};
    double basePositionLimit{0.06};
    double basePositionSlew{0.05};
    Vec3d inertia{0.0557, 0.0653, 0.1177};
    bool enableDisturbanceObserver{false};
};

class GraspController {
public:
    explicit GraspController(const GraspControllerConfig& config = GraspControllerConfig())
        : config_(config)
        , kinematics_(config.grasp)
        , pbvs_(config.pbvs)
        , tracker_(config.tracker)
    {
        if (config_.mpcBackend == MpcBackendKind::Underact) {
            mpc_ = std::make_unique<Underact>(config_.underact);
        } else {
            mpc_ = std::make_unique<FullyAct>(config_.fullyAct);
        }
        if (config_.enableDisturbanceObserver) {
            torqueObserver_ = std::make_unique<DroneTorqueObserver>(
                config_.inertia, config_.underact.controlDt);
        }
    }

    bool initialize() {
        return mpc_ != nullptr && mpc_->initialize();
    }

    void reset() {
        tracker_.reset();
        hasCommittedTarget_ = false;
        hasCommittedYaw_ = false;
        baseCorrection_.setZero();
        tipCorrection_.setZero();
        tipIntegral_.setZero();
        holdActive_ = false;
        hasHoverReference_ = false;
        hasLastGood_ = false;
        hasLastAppliedTorque_ = false;
        lastAppliedTorque_.setZero();
        if (torqueObserver_) {
            torqueObserver_->reset();
        }
        if (mpc_) {
            mpc_->reset();
        }
    }

    bool setTarget(const GraspTarget& target, double now) {
        return tracker_.update(target, now);
    }

    void setTipMeasurement(const Vec3d& tip, double stamp) {
        measuredTip_ = tip;
        measuredTipStamp_ = stamp;
    }

    void setHoldTip(bool hold) {
        holdTip_ = hold;
    }

    bool warmUp(const UamState& state, double dt) {
        if (mpc_ == nullptr || !stateValid(state)) {
            return false;
        }
        const EeState ee = kinematics_.forwardKinematics(state, false);
        MpcReference reference;
        reference.eePosition = ee.position;
        reference.eeOrientation = ee.orientation;
        reference.joint = state.jointPosition;
        reference.baseYaw = rpyFromQuaternion(state.orientation)[2];
        reference.gripper = std::isfinite(state.gripper) ? state.gripper : 1.0;
        mpc_->setMeasuredDt(dt);
        mpc_->setModelParameters(config_.mass, config_.torqueBias, config_.jointBias);
        UamCommand command;
        return mpc_->warmUp(state, reference, state.position, command);
    }

    void setPayload(double mass, const Vec3d& comBody) {
        payloadMass_ = std::max(0.0, mass);
        payloadComBody_ = comBody;
        payloadAttached_ = true;
    }

    void clearPayload() {
        payloadMass_ = 0.0;
        payloadComBody_ = Vec3d::Zero();
        payloadAttached_ = false;
    }

    bool update(
        const UamState& state,
        double now,
        double dt,
        double gripperCommand,
        bool preGrasp,
        const Vec3d& eeOffset,
        UamCommand& command
    ) {
        lastUpdateNow_ = now;
        if (!stateValid(state)) {
            std::fprintf(stderr,
                "STATE_INVALID update pos=(%.3f,%.3f,%.3f) vel=%.3f w=%.3f\n",
                state.position.x(), state.position.y(), state.position.z(),
                state.velocity.norm(), state.angularVelocity.norm());
            command = hoverCommand(state);
            command.gripper = gripperCommand;
            return false;
        }

        GraspTarget target;
        if (!tracker_.predicted(now, target)) {
            command = hoverCommand(state);
            command.gripper = gripperCommand;
            return false;
        }

        if (preGrasp) {
            hasCommittedTarget_ = false;
        } else if (!hasCommittedTarget_) {
            committedTarget_ = target;
            hasCommittedTarget_ = true;
        }
        const GraspTarget& activeTarget = hasCommittedTarget_ ? committedTarget_ : target;
        if (!hasCommittedYaw_) {
            committedYaw_ = rpyFromQuaternion(state.orientation)[2];
            hasCommittedYaw_ = true;
        }
        const auto updateStart = std::chrono::steady_clock::now();

        const EeState ee = kinematics_.forwardKinematics(state, false);
        Eigen::Isometry3d desired = desiredEePose_(activeTarget, preGrasp);
        if (preGrasp) {
            tipCorrection_.setZero();
            tipIntegral_.setZero();
        } else if (eeOffset.isZero() && !holdTip_) {
            Vec3d tipNow = ee.position
                + ee.orientation.toRotationMatrix() * config_.grasp.toolOffset;
            if (tipMeasurementValid_(now)) {
                tipNow.x() = measuredTip_.x();
                tipNow.y() = measuredTip_.y();
            }
            const Vec3d tipError = activeTarget.pose.translation() - tipNow;
            Vec3d targetCorrection = config_.tipFeedbackGain * tipError;
            if (config_.tipFeedbackIntegralGain > 0.0) {
                tipIntegral_ += config_.tipFeedbackIntegralGain
                    * tipError * std::max(dt, 0.0);
                const double integralNorm = tipIntegral_.norm();
                if (integralNorm > config_.tipFeedbackLimit) {
                    tipIntegral_ *= config_.tipFeedbackLimit / integralNorm;
                }
                targetCorrection += tipIntegral_;
            }
            const double tipCorrectionNorm = targetCorrection.norm();
            if (tipCorrectionNorm > config_.tipFeedbackLimit) {
                targetCorrection *= config_.tipFeedbackLimit / tipCorrectionNorm;
            }
            const double tipStep = config_.tipFeedbackSlew * std::max(dt, 0.0);
            const Vec3d tipCorrectionError = targetCorrection - tipCorrection_;
            tipCorrection_ += tipCorrectionError.cwiseMax(
                Vec3d::Constant(-tipStep)).cwiseMin(Vec3d::Constant(tipStep));
            desired.translation() += tipCorrection_;
        }
        desired.translation() += eeOffset;
        const double targetYaw = rpyFromQuaternion(
            Eigen::Quaterniond(activeTarget.pose.linear()))[2];
        desired.linear() = rotationFromRpy(
            0.0, 0.0, committedYaw_ - targetYaw) * desired.linear();
        MpcReference reference = pbvs_.computeReference(
            ee, state.jointPosition, desired, std::max(dt, 0.1));
        reference.baseYaw = committedYaw_;

        UamState homeState;
        homeState.position.setZero();
        homeState.orientation.setIdentity();
        homeState.jointPosition = config_.grasp.defaultJoint;
        const Vec3d homeEeOffset = kinematics_.baseToEe(homeState).translation();
        const Mat3d baseYawRotation = rotationFromRpy(0.0, 0.0, committedYaw_);
        Vec3d basePositionReference = desired.translation()
            - baseYawRotation * homeEeOffset
            + baseYawRotation * config_.baseOffset;
        const Vec3d basePositionNominal = basePositionReference;
        if (config_.basePositionGain > 0.0) {
            Vec3d targetCorrection = config_.basePositionGain
                * (basePositionNominal - state.position);
            targetCorrection.z() = 0.0;
            const double correctionNorm = targetCorrection.norm();
            if (correctionNorm > config_.basePositionLimit) {
                targetCorrection *= config_.basePositionLimit / correctionNorm;
            }
            const double maxStep = config_.basePositionSlew * std::max(dt, 0.0);
            const Vec3d correctionError = targetCorrection - baseCorrection_;
            baseCorrection_ += correctionError.cwiseMax(
                Vec3d::Constant(-maxStep)).cwiseMin(Vec3d::Constant(maxStep));
            basePositionReference += baseCorrection_;
        }
        basePositionReference.z() = std::max(
            basePositionReference.z(), config_.minBaseHeight);

        if (now - lastDebugTime_ > 0.5) {
            lastDebugTime_ = now;
            const Vec3d zAxis = desired.linear().col(2);
            const double posError = (desired.translation() - ee.position).norm();
            const double baseYaw = rpyFromQuaternion(state.orientation)[2];
            const double eeYaw = rpyFromQuaternion(ee.orientation)[2];
            const double desiredYaw = rpyFromQuaternion(Eigen::Quaterniond(desired.linear()))[2];
            const double tipErr = tipMeasurementValid_(now)
                ? std::hypot(activeTarget.pose.translation().x() - measuredTip_.x(),
                             activeTarget.pose.translation().y() - measuredTip_.y())
                : -1.0;
            std::fprintf(stderr,
                "DESIRED ee=(%.3f,%.3f,%.3f) z=(%.2f,%.2f,%.2f) actual=(%.3f,%.3f,%.3f) err=%.3f baseRef=(%.3f,%.3f,%.3f) baseNom=(%.3f,%.3f,%.3f) yaw=(%.2f,%.2f,%.2f) jointRef=(%.2f,%.2f,%.2f,%.2f)\n",
                desired.translation().x(), desired.translation().y(), desired.translation().z(),
                zAxis.x(), zAxis.y(), zAxis.z(),
                ee.position.x(), ee.position.y(), ee.position.z(),
                posError,
                basePositionReference.x(), basePositionReference.y(), basePositionReference.z(),
                basePositionNominal.x(), basePositionNominal.y(), basePositionNominal.z(),
                baseYaw, eeYaw, desiredYaw,
                reference.joint[0], reference.joint[1], reference.joint[2], reference.joint[3]);
            if (tipErr >= 0.0) {
                std::fprintf(stderr, "TIPERR %.3f\n", tipErr);
            }
        }

        double modelMass = config_.mass;
        Vec3d modelTauExt = config_.torqueBias;
        modelParameters_(state, modelMass, modelTauExt);
        Vec3d observedTorque = Vec3d::Zero();
        if (torqueObserver_ != nullptr) {
            if (hasLastAppliedTorque_) {
                observedTorque = torqueObserver_->update(
                    state.angularVelocity, lastAppliedTorque_);
                observedTorque.x() = 0.0;
                observedTorque.y() = 0.0;
            } else {
                torqueObserver_->update(state.angularVelocity, Vec3d::Zero());
            }
        }
        if (mpc_ != nullptr) {
            mpc_->setMeasuredDt(dt);
            mpc_->setModelParameters(
                modelMass, modelTauExt, config_.jointBias);
        }

        preSolveMs_ = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - updateStart).count();
        if (mpc_ == nullptr || !mpc_->solve(state, reference, basePositionReference, command)) {
            std::fprintf(stderr,
                "MPC_FAIL status=%d time=%.2f eeRef=(%.3f,%.3f,%.3f) "
                "eeQuat=(%.3f,%.3f,%.3f,%.3f) jointRef=(%.3f,%.3f,%.3f,%.3f) "
                "base=(%.3f,%.3f,%.3f) vel=(%.3f,%.3f,%.3f) w=(%.3f,%.3f,%.3f) "
                "baseRef=(%.3f,%.3f,%.3f) joint=(%.3f,%.3f,%.3f,%.3f)\n",
                mpc_ ? mpc_->lastStatus() : -1, mpc_ ? mpc_->solveTimeMs() : 0.0,
                reference.eePosition.x(), reference.eePosition.y(), reference.eePosition.z(),
                reference.eeOrientation.w(), reference.eeOrientation.x(),
                reference.eeOrientation.y(), reference.eeOrientation.z(),
                reference.joint[0], reference.joint[1], reference.joint[2], reference.joint[3],
                state.position.x(), state.position.y(), state.position.z(),
                state.velocity.x(), state.velocity.y(), state.velocity.z(),
                state.angularVelocity.x(), state.angularVelocity.y(), state.angularVelocity.z(),
                basePositionReference.x(), basePositionReference.y(), basePositionReference.z(),
                state.jointPosition[0], state.jointPosition[1],
                state.jointPosition[2], state.jointPosition[3]);
            command = hoverCommand(state);
            command.gripper = gripperCommand;
            return false;
        }
        lastGoodPosition_ = state.position;
        hasLastGood_ = true;
        hasHoverReference_ = false;
        holdActive_ = false;
        if (config_.mpcBackend != MpcBackendKind::Underact) {
            command.torque += config_.torqueBias;
        }
        command.torque += observedTorque;
        const double torqueLimit = std::max(
            0.0, config_.underact.maxTorque);
        command.torque = command.torque.cwiseMax(
            Vec3d::Constant(-torqueLimit)).cwiseMin(
            Vec3d::Constant(torqueLimit));
        lastAppliedTorque_ = command.torque;
        hasLastAppliedTorque_ = true;
        if (!hasJointRamp_) {
            jointRamp_ = state.jointPosition;
            hasJointRamp_ = true;
        }
        const double maxStep = config_.grasp.jointVelMax.minCoeff()
            * config_.jointSpeedScale * std::max(dt, 0.0);
        const Vec4d mpcJoint = command.joint;
        const Vec4d rampError = mpcJoint - jointRamp_;
        jointRamp_ += rampError.cwiseMax(Vec4d::Constant(-maxStep)).cwiseMin(
            Vec4d::Constant(maxStep));
        command.joint = jointRamp_;
        if (now - lastJointDebugTime_ > 0.5) {
            lastJointDebugTime_ = now;
            std::fprintf(stderr,
                "JRAMP dt=%.4f maxStep=%.4f ramp=(%.2f,%.2f,%.2f,%.2f) ref=(%.2f,%.2f,%.2f,%.2f) mpc=(%.2f,%.2f,%.2f,%.2f) cmd=(%.2f,%.2f,%.2f,%.2f)\n",
                dt, maxStep,
                jointRamp_[0], jointRamp_[1], jointRamp_[2], jointRamp_[3],
                reference.joint[0], reference.joint[1], reference.joint[2], reference.joint[3],
                mpcJoint[0], mpcJoint[1], mpcJoint[2], mpcJoint[3],
                command.joint[0], command.joint[1], command.joint[2], command.joint[3]);
        }
        command.gripper = gripperCommand;
        updateMs_ = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - updateStart).count();
        return true;
    }

    bool hold(const UamState& state, double gripper, UamCommand& command) {
        if (mpc_ == nullptr || !mpc_->initialized()) {
            return false;
        }
        if (!stateValid(state)) {
            return false;
        }
        if (!holdActive_) {
            holdEe_ = kinematics_.forwardKinematics(state, false);
            holdJoint_ = state.jointPosition;
            holdBase_ = state.position;
            holdYaw_ = rpyFromQuaternion(state.orientation)[2];
            holdActive_ = true;
        }
        MpcReference reference;
        reference.eePosition = holdEe_.position;
        reference.eeOrientation = holdEe_.orientation;
        reference.joint = holdJoint_;
        reference.baseYaw = holdYaw_;
        reference.gripper = gripper;
        double modelMass = config_.mass;
        Vec3d modelTauExt = config_.torqueBias;
        modelParameters_(state, modelMass, modelTauExt);
        mpc_->setModelParameters(modelMass, modelTauExt, config_.jointBias);
        const bool solved = mpc_->solve(state, reference, holdBase_, command);
        if (solved) {
            lastGoodPosition_ = state.position;
            hasLastGood_ = true;
            hasHoverReference_ = false;
            lastAppliedTorque_ = command.torque;
            hasLastAppliedTorque_ = true;
        }
        return solved;
    }

    bool converged(const UamState& state, const GraspTarget& target, bool preGrasp = false) const {
        const EeState ee = kinematics_.forwardKinematics(state, false);
        const GraspTarget& activeTarget =
            (!preGrasp && hasCommittedTarget_) ? committedTarget_ : target;
        Eigen::Isometry3d desired = desiredEePose_(activeTarget, preGrasp);
        const double baseYawNow = hasCommittedYaw_
            ? committedYaw_ : rpyFromQuaternion(state.orientation)[2];
        const double targetYaw = rpyFromQuaternion(
            Eigen::Quaterniond(activeTarget.pose.linear()))[2];
        desired.linear() = rotationFromRpy(
            0.0, 0.0, baseYawNow - targetYaw) * desired.linear();
        const double positionTolerance = preGrasp
            ? config_.approachPositionTolerance : config_.pbvs.positionTolerance;
        const double rotationTolerance = preGrasp
            ? config_.approachRotationTolerance : config_.pbvs.rotationTolerance;
        Vec3d tipNow = ee.position
            + ee.orientation.toRotationMatrix() * config_.grasp.toolOffset;
        if (tipMeasurementValid_(lastUpdateNow_)) {
            tipNow.x() = measuredTip_.x();
            tipNow.y() = measuredTip_.y();
        }
        const Vec3d desiredTip = desired.translation()
            + desired.linear() * config_.grasp.toolOffset;
        const double horizontalError = std::hypot(
            tipNow.x() - desiredTip.x(), tipNow.y() - desiredTip.y());
        const double verticalError = std::abs(tipNow.z() - desiredTip.z());
        const double positionError = preGrasp ? (tipNow - desiredTip).norm() : horizontalError;
        const double rotationErrorValue = rotationError(
            desired.linear(), ee.orientation.toRotationMatrix()).norm();
        if (lastUpdateNow_ - lastConvergedDebug_ > 0.5) {
            lastConvergedDebug_ = lastUpdateNow_;
            std::fprintf(stderr,
                "CONVERGED pos=%.3f vert=%.3f rot=%.3f tol=(%.3f,%.3f,%.3f) ok=%d\n",
                positionError, verticalError, rotationErrorValue,
                positionTolerance, preGrasp ? 1.0 : 0.02, rotationTolerance,
                (positionError <= positionTolerance
                    && verticalError <= (preGrasp ? 1.0 : 0.02)
                    && rotationErrorValue <= rotationTolerance) ? 1 : 0);
        }
        return positionError <= positionTolerance
            && verticalError <= (preGrasp ? 1.0 : 0.02)
            && rotationErrorValue <= rotationTolerance;
    }

    UamCommand hoverCommand(const UamState& state) {
        UamCommand command;
        command.torque.setZero();
        command.joint = state.jointPosition.allFinite()
            ? state.jointPosition : Vec4d::Zero();
        command.gripper = std::isfinite(state.gripper) ? state.gripper : 1.0;
        command.mode = 0;
        command.backend = MpcBackendKind::FullyAct;

        if (!state.position.allFinite() || !state.velocity.allFinite()) {
            command.force = -config_.mass * config_.gravity;
            if (config_.hoverThrustScale > 0.0) {
                command.force *= config_.hoverThrustScale;
            }
            return command;
        }

        if (!hasHoverReference_) {
            hoverPosition_ = config_.hoverHomeEnabled
                ? config_.hoverHome
                : (hasLastGood_ ? lastGoodPosition_ : state.position);
            hasHoverReference_ = true;
        }

        Vec3d acceleration = config_.hoverPositionGain * (hoverPosition_ - state.position)
            - config_.hoverVelocityGain * state.velocity;
        const double maxAcceleration = std::max(0.0, config_.hoverMaxAcceleration);
        if (acceleration.norm() > maxAcceleration) {
            acceleration = acceleration.normalized() * maxAcceleration;
        }

        command.force = (config_.mass + (payloadAttached_ ? payloadMass_ : 0.0))
            * (acceleration - config_.gravity);
        if (config_.hoverThrustScale > 0.0) {
            command.force *= config_.hoverThrustScale;
        }
        return command;
    }

    bool initialized() const {
        return mpc_ != nullptr && mpc_->initialized();
    }

    bool tracking() const {
        return tracker_.tracking();
    }

    double solveTimeMs() const {
        return mpc_ != nullptr ? mpc_->solveTimeMs() : 0.0;
    }

    double preSolveMs() const {
        return preSolveMs_;
    }

    double updateMs() const {
        return updateMs_;
    }

    int solverStatus() const {
        return mpc_ != nullptr ? mpc_->lastStatus() : -1;
    }

    const UamKinematics& kinematics() const {
        return kinematics_;
    }

    const GraspControllerConfig& config() const {
        return config_;
    }

private:
    bool tipMeasurementValid_(double now) const {
        return measuredTipStamp_ >= 0.0
            && now - measuredTipStamp_ < config_.tipMeasurementTimeout;
    }

    bool stateValid(const UamState& state) const {
        return state.position.allFinite()
            && state.velocity.allFinite()
            && state.angularVelocity.allFinite()
            && state.jointPosition.allFinite()
            && state.jointVelocity.allFinite()
            && std::isfinite(state.gripper)
            && state.orientation.coeffs().allFinite()
            && state.orientation.squaredNorm() > 0.5
            && state.velocity.norm() < 20.0
            && state.angularVelocity.norm() < 20.0
            && state.jointPosition.cwiseAbs().maxCoeff() < 2.0 * GRASP_PI;
    }

    void modelParameters_(
        const UamState& state,
        double& mass,
        Vec3d& tauExt
    ) const {
        mass = config_.mass + (payloadAttached_ ? payloadMass_ : 0.0);
        const bool modelBias =
            config_.mpcBackend == MpcBackendKind::Underact;
        tauExt = modelBias ? Vec3d(-config_.torqueBias) : Vec3d::Zero();
        if (payloadAttached_ && payloadMass_ > 0.0) {
            const Vec3d gravityBody =
                state.orientation.conjugate() * config_.gravity;
            tauExt += payloadComBody_.cross(payloadMass_ * gravityBody);
        }
    }

    Eigen::Isometry3d desiredEePose_(const GraspTarget& target, bool preGrasp) const {
        Eigen::Isometry3d desired = pbvs_.desiredEePose(
            target, config_.graspOffset, preGrasp);
        desired.translation() -= desired.linear() * config_.grasp.toolOffset;
        return desired;
    }

    GraspControllerConfig config_;
    UamKinematics kinematics_;
    PbvsController pbvs_;
    TargetTracker tracker_;
    std::unique_ptr<MpcBackend> mpc_;
    bool holdActive_{false};
    EeState holdEe_;
    Vec4d holdJoint_{Vec4d::Zero()};
    Vec3d holdBase_{Vec3d::Zero()};
    double holdYaw_{0.0};
    bool hasHoverReference_{false};
    GraspTarget committedTarget_;
    bool hasCommittedTarget_{false};
    bool hasCommittedYaw_{false};
    double committedYaw_{0.0};
    bool holdTip_{false};
    Vec3d measuredTip_{Vec3d::Zero()};
    double measuredTipStamp_{-1.0};
    double lastUpdateNow_{-1.0};
    Vec3d baseCorrection_{Vec3d::Zero()};
    Vec3d tipCorrection_{Vec3d::Zero()};
    Vec3d tipIntegral_{Vec3d::Zero()};
    bool hasLastGood_{false};
    double lastDebugTime_{-1.0};
    double preSolveMs_{0.0};
    double updateMs_{0.0};
    Vec4d jointRamp_{Vec4d::Zero()};
    bool hasJointRamp_{false};
    double lastJointDebugTime_{-1.0};
    mutable double lastConvergedDebug_{-1000.0};
    std::unique_ptr<DroneTorqueObserver> torqueObserver_;
    Vec3d lastAppliedTorque_{Vec3d::Zero()};
    bool hasLastAppliedTorque_{false};
    Vec3d hoverPosition_{Vec3d::Zero()};
    Vec3d lastGoodPosition_{Vec3d::Zero()};
    double payloadMass_{0.0};
    Vec3d payloadComBody_{Vec3d::Zero()};
    bool payloadAttached_{false};
};

} // arc
